// 限时双轮开环电流台架，不发送髋指令或运行底盘闭环。
#include "runtime/wheel_pulse.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "dm_can_receiver.hpp"
#include "motor_feedback.hpp"
#include "dji_test_log.hpp"
#include "io/file_identity.hpp"
#include <dmcan.h>
#include <dlfcn.h>
#include <csignal>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <thread>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
using namespace direct;
using namespace direct::control;

namespace {
std::atomic<bool> stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void signal_stop(int) {
    stop_requested.store(true, std::memory_order_relaxed);
}

struct DeviceLock {
    int fd = -1;

    explicit DeviceLock(const std::string& serial) {
        if (serial.empty() ||
            serial.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz") !=
                std::string::npos)
            throw std::invalid_argument("Invalid serial");
        fd = ::open(("/tmp/jetson-direct-" + serial + ".lock").c_str(),
                    O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW,
                    0600);
        if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB)) {
            if (fd >= 0)
                ::close(fd);
            throw std::runtime_error("Converter already owned");
        }
    }

    ~DeviceLock() {
        if (fd >= 0)
            ::close(fd);
    }
};

struct Bench final : WheelPulseIo {
    DmCanReceiver& can;
    int index;
    dji_test::Csv& log;
    MotorFeedbackDecoder decoder{old_car_h7_profile(), -1, 0};
    WheelPulseSample sample;
    unsigned stage = 0, failures = 0;
    std::array<unsigned, 2> received{};

    Bench(DmCanReceiver& c, int i, dji_test::Csv& l) : can(c), index(i), log(l) {
    }

    int64_t now() const noexcept override {
        return dji_test::ns();
    }

    void phase(unsigned p) noexcept override {
        stage = p;
    }

    void wait_until(int64_t time) noexcept override {
        try {
            std::this_thread::sleep_until(
                std::chrono::steady_clock::time_point(std::chrono::nanoseconds(time)));
        } catch (...) {
        }
    }

    WheelPulseSample poll() override {
        for (auto frame : can.take_frames()) {
            if (frame.device_index != index || frame.channel > 1 || frame.can_fd != (frame.channel == 0)) {
                sample.fault = true;
                continue;
            }
            if (frame.direction_raw)
                continue;
            if (frame.channel == 0) {
                if (frame.id >= 1 && frame.id <= 4)
                    sample.foreign_control = true;
                if (frame.id >= 0x11 && frame.id <= 0x14 && frame.length == 8 && (frame.data[0] >> 4) != 0)
                    sample.fault = true;
                continue;
            }
            if (frame.id == 0x200)
                sample.foreign_control = true;
            frame.device_index = 0;
            frame.channel = 0;
            if (!decoder.feed(frame))
                continue;
            for (unsigned i = 0; i < 2; ++i)
                if (frame.id == ChassisCalibration::wheel_feedback_id[i]) {
                    sample.received_ns[i] = frame.host_monotonic_ns;
                    ++received[i];
                    dji_test::Record r{};
                    r.phase = stage;
                    r.id = frame.id;
                    r.begin = r.end = frame.host_monotonic_ns;
                    r.sdk = frame.sdk_timestamp_raw;
                    r.accepted = true;
                    std::copy_n(frame.data.begin(), 8, r.bytes.begin());
                    log.write(r);
                }
        }
        log.flush();
        sample.log_ok = log.good();
        const auto stats = can.stats();
        sample.fault |= stats.errors || stats.invalid || stats.queue_drops;
        return sample;
    }

    Status submit(const std::array<uint8_t, 8>& data, int64_t deadline) noexcept override {
        const bool zero = std::all_of(data.begin(), data.end(), [](uint8_t b) {
            return b == 0;
        });
        if (!zero) {
            if (stop_requested.load())
                return Status::Stopped;
            if (now() >= deadline)
                return Status::Idle;
            if (sample.fault || sample.foreign_control || !log.good())
                return Status::TransportFault;
            for (auto time : sample.received_ns)
                if (!source_fresh(now(), time, ChassisConfig{}.dji_timeout_ns))
                    return Status::DjiTimeout;
        }
        dji_test::Record r{};
        r.kind = zero ? 'Z' : 'T';
        r.phase = stage;
        r.id = 0x200;
        r.bytes = data;
        r.begin = now();
        r.accepted = can.send_frame(index, 0x200, data, false, false, 1);
        r.end = now();
        log.write(r);
        log.flush();
        if (!r.accepted) {
            ++failures;
            sample.fault = true;
            return Status::TransportFault;
        }
        return Status::Running;
    }
};
}

int main(int argc, char** argv) {
    // 核对点动目标和设备，准备日志与 I/O，再执行限时流程和归零收尾。
    try {
        std::map<std::string, std::string> args;
        bool run = false, check_only = false;
        for (int i = 1; i < argc; ++i) {
            std::string key = argv[i];
            if (key == "--run")
                run = true;
            else if (key == "--check")
                check_only = true;
            else if ((key == "--serial" || key == "--wheels" || key == "--torque-nm" ||
                      key == "--duration-ms" || key == "--log") &&
                     i + 1 < argc) {
                if (!args.emplace(key, argv[++i]).second)
                    throw std::invalid_argument("Duplicate argument");
            } else
                throw std::invalid_argument("Unknown argument");
        }
        if (run == check_only || args.size() != 5)
            throw std::invalid_argument(
                "Usage: dji_dual_pulse --run|--check --serial SERIAL --wheels left|right|both --torque-nm VALUE --duration-ms N --log NEW.csv");
        std::size_t used = 0;
        const float torque = std::stof(args.at("--torque-nm"), &used);
        if (used != args.at("--torque-nm").size() || !std::isfinite(torque) ||
            std::abs(torque) > ChassisCalibration::wheel_torque_max || torque == 0)
            throw std::invalid_argument("Invalid torque");
        used = 0;
        const auto duration = std::stoll(args.at("--duration-ms"), &used);
        if (used != args.at("--duration-ms").size() || duration < 1 || duration > 30000)
            throw std::invalid_argument("Invalid duration");
        const auto wheels = args.at("--wheels");
        if (wheels != "left" && wheels != "right" && wheels != "both")
            throw std::invalid_argument("Invalid wheels");
        std::array<float, 2> command{wheels == "right" ? 0 : torque, wheels == "left" ? 0 : torque};
        std::signal(SIGINT, signal_stop);
        std::signal(SIGTERM, signal_stop);
        std::signal(SIGHUP, signal_stop);
        std::signal(SIGPIPE, SIG_IGN);
        dji_test::Csv log(args.at("--log").c_str());
        if (!log.good())
            throw std::runtime_error("Log must be a new writable file");
        Dl_info library{};
        if (!dladdr(reinterpret_cast<void*>(&dmcan_context_create), &library) || !library.dli_fname)
            throw std::runtime_error("SDK identity unavailable");
        verify_sha256(library.dli_fname, "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6");
        DeviceLock lock(args.at("--serial"));
        DmCanReceiver can;
        std::string error;
        if (can.discover(error, DmCanReceiver::DeviceType::Dual) != 1)
            throw std::runtime_error("Expected one dual converter: " + error);
        const auto index = can.index_for_serial(args.at("--serial"), error);
        if (index < 0)
            throw std::runtime_error(error);
        using Profile = DmCanReceiver::ChannelProfile;
        if (!can.start_devices({{index, Profile::Fd1M4M, 0}, {index, Profile::DjiClassicCompatible, 1}},
                               error))
            throw std::runtime_error(error);
        Bench bench(can, index, log);
        std::cout << std::unitbuf << "wheels=" << wheels << " torque_nm=" << torque
                  << " duration_ms=" << duration << " classic_channel=1\n";
        const auto result = run_wheel_pulse(bench, command, duration * 1000000, stop_requested, check_only);
        bench.phase(3);
        const auto end = bench.now() + 2000000000;
        while (bench.now() < end) {
            bench.poll();
            bench.wait_until(bench.now() + 2000000);
        }
        const auto stats = can.stats();
        bool final_fresh = true;
        for (auto time : bench.sample.received_ns)
            final_fresh &= source_fresh(bench.now(), time, ChassisConfig{}.dji_timeout_ns);
        for (unsigned i = 0; i < 2; ++i) {
            const auto& w = bench.decoder.wheels()[i];
            std::cout << "wheel=" << i << " feedback=" << bench.received[i] << " rpm=" << w.speed_rpm
                      << " current_raw=" << w.current_raw << '\n';
        }
        std::cout << "ready=" << result.ready << " reason=" << int(result.reason)
                  << " nonzero_submitted=" << result.accepted << " zero_submitted=" << result.zero_accepted
                  << " failures=" << bench.failures << " sdk_errors=" << stats.errors
                  << " invalid=" << stats.invalid << " queue_drops=" << stats.queue_drops
                  << " final_feedback_fresh=" << final_fresh << " log_ok=" << log.good() << '\n';
        return result.ready && (result.reason == Status::Idle || result.reason == Status::Stopped) &&
                       !bench.failures && !bench.sample.fault && final_fresh && log.good() &&
                       (check_only || (result.accepted && result.zero_accepted == 3))
                   ? 0
                   : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
