// 腿部悬空条件核验后的几何台架；正式入口保留 IMU/遥控门控。
#include "runtime/geometry_bench.hpp"
#include "runtime/live_input.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "dm_can_receiver.hpp"
#include "io/file_identity.hpp"
#include <dmcan.h>
#include <dlfcn.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <map>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
using namespace direct;
using namespace direct::control;

namespace {
std::atomic<bool> stopped{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void stop_signal(int) {
    stopped.store(true);
}

struct Owner {
    int fd = -1;

    explicit Owner(const std::string& s) {
        if (s.empty() ||
            s.find_first_not_of("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz") !=
                std::string::npos)
            throw std::invalid_argument("Invalid serial");
        fd = ::open(
            ("/tmp/jetson-direct-" + s + ".lock").c_str(), O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
        if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB)) {
            if (fd >= 0)
                ::close(fd);
            throw std::runtime_error("Converter already owned");
        }
    }

    ~Owner() {
        if (fd >= 0)
            ::close(fd);
    }
};

struct Csv {
    FILE* file = nullptr;

    explicit Csv(const std::string& path) {
        file = std::fopen(path.c_str(), "wx");
        if (!file)
            throw std::runtime_error("Log must be a new writable file");
        std::fputs(
            "now_ns,status,left_length,right_length,left_angle,right_angle,left_reference,right_reference,left_angle_ref,right_angle_ref,F_left,F_right,T_left,T_right,tau0,tau1,tau2,tau3,h0_rx,h1_rx,h2_rx,h3_rx\n",
            file);
        std::fflush(file);
    }

    ~Csv() {
        if (file)
            std::fclose(file);
    }
};

struct Io : GeometryBenchIo {
    DmCanReceiver& can;
    int index;
    Csv& log;
    ChassisConfig cfg;
    LiveInput input;
    FeedbackFrame latest;
    std::array<int64_t, 4> disable_since{};
    int64_t end = 0;
    bool fault = false, enabling = false;
    Status rejected = Status::TransportFault;
    unsigned tx = 0;

    explicit Io(DmCanReceiver& c, int i, Csv& l) : can(c), index(i), log(l), input(cfg) {
    }

    int64_t now() const noexcept override {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void wait_until(int64_t n) noexcept override {
        try {
            std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(n)));
        } catch (...) {
        }
    }

    void deadline(int64_t n) noexcept override {
        end = n;
    }

    FeedbackFrame poll() override {
        for (auto frame : can.take_frames()) {
            if (frame.device_index != index || frame.channel > 1 || frame.can_fd != (frame.channel == 0)) {
                fault = true;
                continue;
            }
            if (frame.direction_raw)
                continue;
            if ((frame.channel == 1 && frame.id == 0x200) ||
                (frame.channel == 0 && frame.id >= 1 && frame.id <= 4)) {
                fault = true;
                continue;
            }
            frame.device_index = frame.channel == 0 ? 0 : 1;
            frame.channel = 0;
            input.motor(frame);
        }
        const auto stats = can.stats();
        fault |= stats.errors || stats.invalid || stats.queue_drops || std::ferror(log.file);
        if (fault)
            input.invalidate_transport();
        latest = input.snapshot(now());
        return latest;
    }

    bool send(const MotorFrame& f) noexcept override {
        const bool enable = dm_state_frame(f, 0xfc), withdraw = withdrawal_frame(f);
        if (!withdraw) {
            rejected = Status::Stopped;
            if (stopped.load() || now() >= end)
                return false;
            rejected = Status::TransportFault;
            if (fault || latest.transport_fault || std::ferror(log.file))
                return false;
            rejected = Status::MotorFault;
            if (latest.hip_fault_confirmed)
                return false;
            rejected = Status::DjiTimeout;
            for (unsigned i = 4; i < 6; ++i)
                if (!source_fresh(now(), latest.motor_received_ns[i], cfg.dji_timeout_ns))
                    return false;
            if (!enable) {
                rejected = Status::DmTimeout;
                for (unsigned i = 0; i < 4; ++i)
                    if (!source_fresh(now(), latest.motor_received_ns[i], cfg.active_dm_timeout_ns))
                        return false;
                rejected = Status::EnableLost;
                if (!latest.hips_enabled)
                    return false;
                rejected = Status::InvalidFeedback;
                if (!latest.motors_valid)
                    return false;
            }
        }
        const auto begin = now();
        if (f.bus == BusRole::Hips) {
            if (enable && !enabling) {
                input.begin_enable(begin);
                enabling = true;
            }
            if (enable)
                input.hip_enable_requested(f.id, begin);
            else
                enabling = false;
            if (dm_state_frame(f, 0xfd))
                for (unsigned i = 0; i < 4; ++i)
                    if (f.id == ChassisCalibration::hip_control_id[i])
                        disable_since[i] = begin;
        }
        if (!withdraw && (stopped.load() || now() >= end)) {
            rejected = Status::Stopped;
            return false;
        }
        const bool accepted = can.send_frame(index,
                                             f.id,
                                             f.data,
                                             f.bus == BusRole::Hips,
                                             f.bus == BusRole::Hips,
                                             f.bus == BusRole::Hips ? 0 : 1);
        ++tx;
        if (!accepted) {
            fault = true;
            rejected = Status::TransportFault;
        }
        return accepted;
    }

    Status failure_status() const noexcept override {
        return rejected;
    }

    bool record(const GeometryLegResult& r, Status status) noexcept override {
        int n = std::fprintf(log.file,
                             "%lld,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
                             static_cast<long long>(now()),
                             int(status),
                             r.measured[0].length,
                             r.measured[1].length,
                             r.measured[0].angle,
                             r.measured[1].angle,
                             r.length_reference[0],
                             r.length_reference[1],
                             r.angle_reference[0],
                             r.angle_reference[1],
                             r.force[0],
                             r.force[1],
                             r.swing[0],
                             r.swing[1]);
        for (auto v : r.torque.hips)
            n = std::fprintf(log.file, ",%.9g", v) < 0 ? -1 : n;
        for (unsigned i = 0; i < 4; ++i)
            n = std::fprintf(log.file, ",%lld", static_cast<long long>(latest.motor_received_ns[i])) < 0 ? -1
                                                                                                         : n;
        return std::fprintf(log.file, "\n") >= 0 && std::fflush(log.file) == 0 && n >= 0;
    }

    bool disabled_confirmed() const noexcept override {
        for (unsigned i = 0; i < 4; ++i)
            if (disable_since[i] <= 0 || latest.motor_received_ns[i] < disable_since[i] ||
                latest.hip_status[i] != 0)
                return false;
        return true;
    }
};

int64_t millis(const std::string& s) {
    std::size_t n = 0;
    auto v = std::stoll(s, &n);
    if (n != s.size() || v <= 0 || v > 30000)
        throw std::invalid_argument("Duration must be 1..30000ms");
    return v * 1000000;
}

float number(const std::string& s) {
    std::size_t n = 0;
    float value = std::stof(s, &n);
    if (n != s.size() || !std::isfinite(value))
        throw std::invalid_argument("Invalid target");
    return value;
}
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout
                << "leg_geometry_bench --run --serial SERIAL --pattern hold|length-scan|angle-scan --length M --angle-deg DEG [--angle-center-deg DEG] --ramp-ms N --hold-ms N --log NEW.csv\nVerified leg clearance required; no IMU/RC/LQR/RL, all four hips, wheels zero.\n";
            return 0;
        }
        bool run = false;
        std::map<std::string, std::string> a;
        for (int i = 1; i < argc; ++i) {
            std::string key = argv[i];
            if (key == "--run")
                run = true;
            else if ((key == "--serial" || key == "--pattern" || key == "--length" || key == "--angle-deg" ||
                      key == "--angle-center-deg" || key == "--ramp-ms" || key == "--hold-ms" ||
                      key == "--log") &&
                     i + 1 < argc) {
                if (!a.emplace(key, argv[++i]).second)
                    throw std::invalid_argument("Duplicate option");
            } else
                throw std::invalid_argument("Unknown/missing option");
        }
        if (!run || (a.size() != 7 && !(a.size() == 8 && a.count("--angle-center-deg"))))
            throw std::invalid_argument("Explicit --run and all geometry parameters required; see --help");
        const float length = number(a.at("--length")), angle = number(a.at("--angle-deg")) * pi / 180;
        const auto ramp = millis(a.at("--ramp-ms")), hold = millis(a.at("--hold-ms"));
        ChassisConfig cfg;
        std::vector<GeometryTarget> targets{{length, angle}};
        const auto pattern = a.at("--pattern");
        if (a.count("--angle-center-deg"))
            cfg.geometry_pd.target_angle_center = number(a.at("--angle-center-deg")) * pi / 180;
        if (pattern == "length-scan") {
            targets = {{length, angle},
                       {cfg.geometry_pd.target_length_min, angle},
                       {cfg.geometry_pd.target_length_max, angle},
                       {length, angle}};
        } else if (pattern == "angle-scan") {
            targets = {{length, angle},
                       {length, cfg.geometry_pd.target_angle_center - cfg.geometry_pd.target_angle_max},
                       {length, cfg.geometry_pd.target_angle_center + cfg.geometry_pd.target_angle_max},
                       {length, angle}};
        } else if (pattern != "hold")
            throw std::invalid_argument("Unknown pattern");
        for (auto t : targets)
            if (t.length < cfg.geometry_pd.target_length_min ||
                t.length > cfg.geometry_pd.target_length_max || !cfg.geometry_pd.contains_angle(t.angle))
                throw std::invalid_argument("Target outside configured bench interval");
        std::signal(SIGINT, stop_signal);
        std::signal(SIGTERM, stop_signal);
        std::signal(SIGHUP, stop_signal);
        std::signal(SIGPIPE, SIG_IGN);
        // 准备日志、设备身份锁和接收器；几何流程统一管理使能、运行与撤出。
        Csv log(a.at("--log"));
        Owner owner(a.at("--serial"));
        Dl_info lib{};
        if (!dladdr(reinterpret_cast<void*>(&dmcan_context_create), &lib) || !lib.dli_fname)
            throw std::runtime_error("SDK identity unavailable");
        verify_sha256(lib.dli_fname, "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6");
        DmCanReceiver can;
        std::string error;
        if (can.discover(error, DmCanReceiver::DeviceType::Dual) != 1)
            throw std::runtime_error("Expected one dual converter: " + error);
        const auto index = can.index_for_serial(a.at("--serial"), error);
        if (index < 0)
            throw std::runtime_error(error);
        using P = DmCanReceiver::ChannelProfile;
        if (!can.start_devices({{index, P::Fd1M4M, 0}, {index, P::DjiClassicCompatible, 1}}, error))
            throw std::runtime_error(error);
        Io io(can, index, log);
        // 按已核对的目标序列运行，结束后报告提交与失能确认结果。
        const auto result = run_geometry_sequence(io, cfg, targets, ramp, hold, stopped);
        std::cout << "reason=" << int(result.reason) << " enable_submitted=" << result.enables
                  << " enabled_confirmed=" << result.confirmed << " control_updates=" << result.updates
                  << " zero_submitted=" << result.zeros << " disable_submitted=" << result.disables
                  << " all_disabled_confirmed=" << result.disabled << " SDK_frames=" << io.tx << '\n';
        return (result.reason == Status::Idle || result.reason == Status::Stopped) && result.confirmed &&
                       result.disabled
                   ? 0
                   : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
