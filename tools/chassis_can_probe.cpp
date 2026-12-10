// 核对底盘 CAN 反馈、格式和外来控制帧；显式使能模式会发送状态指令。
#include "dm_can_receiver.hpp"
#include "motor_feedback.hpp"
#include "robot_calibration.hpp"
#include "io/file_identity.hpp"
#include <dmcan.h>
#include <dlfcn.h>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
std::atomic<bool> stopped{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void stop_signal(int) {
    stopped.store(true, std::memory_order_relaxed);
}

int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

int number(const std::string& value, int min, int max) {
    std::size_t end = 0;
    int n = std::stoi(value, &end);
    if (end != value.size() || n < min || n > max)
        throw std::invalid_argument("Invalid numeric argument");
    return n;
}

struct Test {
    direct::DmCanReceiver& can;
    FILE* log;
    int index, hip_channel, wheel_channel;
    direct::MotorFeedbackDecoder decoder{direct::old_car_h7_profile(), 0, 1};
    std::array<unsigned, 4> hip_count{}, enabled_count{}, disabled_count{};
    std::array<unsigned, 2> wheel_count{};
    std::array<int64_t, 4> enable_time{}, disable_time{};
    std::map<std::pair<unsigned, uint32_t>, unsigned> ids;
    unsigned failures = 0, enable_submitted = 0, disable_submitted = 0;
    bool active = false;
    bool foreign_control = false;
    unsigned phase = 0;

    Test(direct::DmCanReceiver& receiver, FILE* file, int device, int hips, int wheels)
        : can(receiver), log(file), index(device), hip_channel(hips), wheel_channel(wheels) {
    }

    bool good() const {
        return std::ferror(log) == 0;
    }

    void row(char kind,
             unsigned channel,
             uint32_t id,
             const uint8_t* bytes,
             int64_t begin,
             int64_t end,
             bool accepted,
             uint64_t sdk = 0,
             unsigned direction = 0,
             unsigned ack = 0,
             unsigned fd = 0,
             unsigned brs = 0) {
        std::fprintf(log,
                     "%c,%u,%u,%u,%lld,%lld,%llu,%u",
                     kind,
                     phase,
                     channel,
                     id,
                     static_cast<long long>(begin),
                     static_cast<long long>(end),
                     static_cast<unsigned long long>(sdk),
                     unsigned(accepted));
        for (unsigned i = 0; i < 8; ++i)
            std::fprintf(log, ",%u", unsigned(bytes[i]));
        std::fprintf(log, ",%u,%u,%u,%u\n", direction, ack, fd, brs);
    }

    bool command(unsigned hip, uint8_t code) {
        std::array<uint8_t, 8> bytes{};
        bytes.fill(0xff);
        bytes[7] = code;
        const auto id = direct::ChassisCalibration::hip_control_id[hip];
        const auto begin = now_ns();
        if (code == 0xfc)
            enable_time[hip] = begin;
        else if (disable_time[hip] == 0)
            disable_time[hip] = begin;
        const bool accepted = can.send_frame(index, id, bytes, true, true, uint8_t(hip_channel));
        row(code == 0xfc ? 'E' : 'D',
            hip_channel,
            id,
            bytes.data(),
            begin,
            now_ns(),
            accepted,
            0,
            1,
            0,
            1,
            1);
        if (!accepted)
            ++failures;
        else if (code == 0xfc)
            ++enable_submitted;
        else
            ++disable_submitted;
        return accepted;
    }

    void disable() {
        if (!active)
            return;
        phase = 2;
        for (unsigned attempt = 0; attempt < 3; ++attempt) {
            for (unsigned hip = 0; hip < 4; ++hip)
                command(hip, 0xfd);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        active = false;
    }

    ~Test() {
        disable();
    }

    void drain() {
        for (auto frame : can.take_frames()) {
            ++ids[{frame.channel, frame.id}];
            if (frame.length != 8 || frame.extended || frame.remote)
                continue;
            row('R',
                frame.channel,
                frame.id,
                frame.data.data(),
                frame.host_monotonic_ns,
                frame.host_monotonic_ns,
                true,
                frame.sdk_timestamp_raw,
                frame.direction_raw,
                frame.ack_raw,
                frame.can_fd,
                frame.brs);
            if (phase == 0) {
                if (frame.channel == wheel_channel && frame.id == 0x200)
                    foreign_control = true;
                for (auto id : direct::ChassisCalibration::hip_control_id)
                    if (frame.channel == hip_channel && frame.id == id)
                        foreign_control = true;
            }
            if (frame.channel == hip_channel && frame.can_fd)
                frame.device_index = 0;
            else if (frame.channel == wheel_channel && !frame.can_fd)
                frame.device_index = 1;
            else
                continue;
            frame.channel = 0;
            if (!decoder.feed(frame))
                continue;
            if (frame.device_index == 0) {
                for (unsigned i = 0; i < 4; ++i)
                    if (frame.id == direct::ChassisCalibration::hip_feedback_id[i] ||
                        frame.id == direct::ChassisCalibration::hip_control_id[i]) {
                        ++hip_count[i];
                        const auto state = decoder.hips()[i].status_raw;
                        if (state == 1 && enable_time[i] > 0 && frame.host_monotonic_ns >= enable_time[i])
                            ++enabled_count[i];
                        if (state == 0 && disable_time[i] > 0 && frame.host_monotonic_ns >= disable_time[i])
                            ++disabled_count[i];
                    }
            } else
                for (unsigned i = 0; i < 2; ++i)
                    if (frame.id == direct::ChassisCalibration::wheel_feedback_id[i])
                        ++wheel_count[i];
        }
        std::fflush(log);
    }

    void wait(unsigned milliseconds) {
        const auto until = Clock::now() + std::chrono::milliseconds(milliseconds);
        auto next_report = Clock::now() + std::chrono::seconds(1);
        while (Clock::now() < until && !stopped.load() && good()) {
            drain();
            if (Clock::now() >= next_report) {
                const auto s = can.stats();
                std::cout << "sample_ns=" << now_ns() << " callbacks=" << s.callbacks
                          << " invalid=" << s.invalid << " sdk_errors=" << s.errors
                          << " drops=" << s.queue_drops << '\n';
                next_report += std::chrono::seconds(1);
            }
            if (can.stats().errors || can.stats().queue_drops || (active && can.stats().invalid))
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        drain();
    }

    void summary() {
        unsigned shown = 0;
        for (const auto& pair : ids) {
            if (shown++ < 24)
                std::cout << "ch=" << pair.first.first << " id=0x" << std::hex << pair.first.second
                          << std::dec << " frames=" << pair.second << '\n';
        }
        if (ids.size() > 24)
            std::cout << "additional_distinct_channel_ids=" << ids.size() - 24 << '\n';
        for (unsigned i = 0; i < 4; ++i) {
            const auto& h = decoder.hips()[i];
            std::cout << "hip=" << i << " feedback=" << hip_count[i]
                      << " enabled_after_request=" << enabled_count[i]
                      << " disabled_after_request=" << disabled_count[i]
                      << " last_status=" << unsigned(h.status_raw) << " q=" << h.zeroed_rad
                      << " dq=" << h.velocity_rad_s << " torque=" << h.torque_nm << '\n';
        }
        for (unsigned i = 0; i < 2; ++i) {
            const auto& w = decoder.wheels()[i];
            std::cout << "wheel=" << i << " feedback=" << wheel_count[i] << " rpm=" << w.speed_rpm
                      << " current_raw=" << w.current_raw << '\n';
        }
        const auto s = can.stats();
        std::cout << "enable_submitted=" << enable_submitted << " disable_submitted=" << disable_submitted
                  << " send_failures=" << failures << " sdk_errors=" << s.errors
                  << " queue_drops=" << s.queue_drops << " invalid=" << s.invalid
                  << " usb_fragmented_blocks=" << s.usb_fragmented_blocks
                  << " usb_pending_bytes=" << s.usb_pending_bytes
                  << " control_frames_before_enable=" << foreign_control << " log_ok=" << good() << '\n';
    }
};
}

int main(int argc, char** argv) {
    try {
        // 1. 解析模式与通道，扫描并核对转换器身份。
        std::map<std::string, std::string> args;
        bool list = false, enable = false;
        for (int i = 1; i < argc; ++i) {
            std::string option = argv[i];
            if (option == "--list")
                list = true;
            else if (option == "--enable-hips")
                enable = true;
            else if ((option == "--serial" || option == "--hip-channel" || option == "--wheel-channel" ||
                      option == "--duration-ms" || option == "--log") &&
                     i + 1 < argc) {
                if (!args.emplace(option, argv[++i]).second)
                    throw std::invalid_argument("Duplicate argument");
            } else
                throw std::invalid_argument("Unknown argument");
        }
        if (!list && (!args.count("--serial") || !args.count("--hip-channel") ||
                      !args.count("--wheel-channel") || !args.count("--log")))
            throw std::invalid_argument(
                "Usage: chassis_can_probe --list | --serial SERIAL --hip-channel 0/1 --wheel-channel 0/1 --log new.csv [--duration-ms 5000] [--enable-hips]");
        std::signal(SIGINT, stop_signal);
        std::signal(SIGTERM, stop_signal);
        direct::DmCanReceiver can;
        std::string error;
        const int count = can.discover(error, direct::DmCanReceiver::DeviceType::Dual);
        std::cout << "dual_device_count=" << count << '\n';
        can.show_devices();
        if (list)
            return count > 0 ? 0 : 1;
        if (count != 1)
            throw std::runtime_error("Expected exactly one dual-channel device");
        const int index = can.index_for_serial(args.at("--serial"), error);
        if (index < 0)
            throw std::runtime_error(error);
        const int hip = number(args.at("--hip-channel"), 0, 1),
                  wheel = number(args.at("--wheel-channel"), 0, 1);
        if (hip == wheel)
            throw std::invalid_argument("Hip and wheel channels must differ");
        const int duration =
            args.count("--duration-ms") ? number(args.at("--duration-ms"), 100, 30000) : 5000;
        if (enable) {
            Dl_info library{};
            if (!dladdr(reinterpret_cast<void*>(&dmcan_context_create), &library) || !library.dli_fname)
                throw std::runtime_error("Cannot identify loaded SDK");
            direct::control::verify_sha256(
                library.dli_fname, "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6");
        }
        // 2. 核对通道配置，创建新日志并先观察反馈。
        using Profile = direct::DmCanReceiver::ChannelProfile;
        if (!can.start_devices(
                {{index, enable ? Profile::Fd1M4M : Profile::DjiClassicCompatible, uint8_t(hip)},
                 {index, Profile::DjiClassicCompatible, uint8_t(wheel)}},
                error))
            throw std::runtime_error(error);
        for (const auto& info : can.device_info())
            std::cout << "channel=" << unsigned(info.channel) << " arbitration=" << info.arbitration_bps
                      << " data=" << info.data_bps << '\n';
        auto close_file = [](FILE* file) {
            if (file)
                std::fclose(file);
        };
        std::unique_ptr<FILE, decltype(close_file)> log(std::fopen(args.at("--log").c_str(), "wx"),
                                                        close_file);
        if (!log)
            throw std::runtime_error("Log must be a new file");
        std::fprintf(
            log.get(),
            "kind,phase,channel,can_id,begin_ns,end_ns,sdk_timestamp_raw,accepted,b0,b1,b2,b3,b4,b5,b6,b7,dir_raw,ack_raw,can_fd,brs\n");
        Test test{can, log.get(), index, hip, wheel};
        test.wait(1000);
        if (enable && !stopped.load() && test.good() && !test.foreign_control && !can.stats().invalid &&
            !can.stats().errors && !can.stats().queue_drops && test.wheel_count[0] && test.wheel_count[1]) {
            test.phase = 1;
            test.active = true;
            for (unsigned i = 0; i < 4 && !stopped.load(); ++i) {
                if (!test.command(i, 0xfc))
                    break;
            }
            if (!test.failures)
                test.wait(unsigned(duration));
            test.disable();
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            test.drain();
        } else if (!enable)
            test.wait(unsigned(duration));
        else
            std::cerr
                << "Enable skipped: require both DJI IDs, no invalid frames and no pre-existing control frames\n";
        // 3. 汇总采集/状态指令结果，核对记录和反馈完整性。
        test.summary();
        bool complete = test.good() && !test.failures && !can.stats().errors && !can.stats().queue_drops &&
                        !can.stats().invalid;
        if (enable) {
            for (auto n : test.enabled_count)
                complete &= n > 0;
            for (auto n : test.disabled_count)
                complete &= n > 0;
            for (auto n : test.wheel_count)
                complete &= n > 0;
        }
        return complete ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
