// 逐轮明确授权的限时 LQR 台架，使用真实 CAN/IMU，不模拟遥控。
#include "runtime/lqr_bench.hpp"
#include "runtime/live_input.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "diagnostics/async_recorder.hpp"
#include "diagnostics/log_session.hpp"
#include "diagnostics/record_audit.hpp"
#include "dm_can_receiver.hpp"
#include "serial.hpp"
#include "io/file_identity.hpp"
#include <dmcan.h>
#include <dlfcn.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <map>
#include <stdexcept>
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
            throw std::invalid_argument("Invalid converter serial");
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
    std::atomic<int64_t> permit_end{0};
    int64_t span_ns;
    LogSession& session;

    explicit Csv(const std::string& path, int64_t duration, LogSession& owner)
        : span_ns(duration), session(owner) {
        file = std::fopen(path.c_str(), "wx");
        if (!file)
            throw std::runtime_error("Log must be new and writable");
        if (std::fprintf(
                file,
                "now_ns,operator_source,permit_end_ns,status,route,recovery_phase,recovery_fault,recovery_retry,air_valid,flight,landed,candidate_valid,applied_valid,withdrawn,rc_valid,imu_rx,h0_rx,h1_rx,h2_rx,h3_rx,w0_rx,w1_rx,q0,q1,q2,q3,dq0,dq1,dq2,dq3,feedback_tau0,feedback_tau1,feedback_tau2,feedback_tau3,w0,w1,qw,qx,qy,qz,raw_roll_deg,raw_pitch_deg,raw_yaw_deg,raw_gx,raw_gy,raw_gz,raw_ax,raw_ay,raw_az,request_tau0,request_tau1,request_tau2,request_tau3,request_w0,request_w1,applied_tau0,applied_tau1,applied_tau2,applied_tau3,applied_w0,applied_w1,FN0,FN1,length_ref0,length_ref1,angle_ref0,angle_ref1,attempted_mask,accepted_mask,enable_ok,zero_ok,disable_ok,output_fault,comp_mask,spring_model_valid,gravity_model_valid,height_valid,comp_saturated,left_length,right_length,left_angle,right_angle,spring_tau0,spring_tau1,spring_tau2,spring_tau3,gravity_tau0,gravity_tau1,gravity_tau2,gravity_tau3,axial0,axial1,swing0,swing1,height,height_reference,height_trim,body_pitch,body_roll,permit_begin_ns,cmd_vx,cmd_yaw_rate,cmd_leg_length,scenario_phase,imu_valid,motors_valid,hips_enabled,hip_fault,transport_fault,counters_valid,can_callbacks,can_invalid,can_errors,can_queue_drops,imu_frames,imu_crc_errors,imu_invalid,foreign_control_frames,format_rejected,serial_errors%s\n",
                record_audit_columns) < 0 ||
            std::fflush(file))
            throw std::runtime_error("Cannot initialize log");
    }

    ~Csv() {
        if (file)
            std::fclose(file);
    }

    void finish() {
        session.sync(file, true);
        const int result = std::fclose(file);
        file = nullptr;
        if (result)
            throw std::runtime_error("bench CSV close failed");
    }

    void write(const ControlRecord& r) {
        const auto& f = r.feedback;
        const auto& t = r.control;
        const auto& o = r.output;
        const auto& p = t.process;
        if (std::fprintf(file,
                         "%lld,manual_bench,%lld,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%lld",
                         static_cast<long long>(t.now_ns),
                         static_cast<long long>(permit_end.load()),
                         int(t.status),
                         int(p.route),
                         unsigned(p.recovery_phase),
                         unsigned(p.recovery_fault),
                         unsigned(p.recovery_retry),
                         unsigned(p.air_valid),
                         unsigned(p.flight),
                         unsigned(p.landed),
                         unsigned(t.candidate.valid),
                         unsigned(o.applied.valid),
                         unsigned(o.withdrawn),
                         unsigned(f.remote_valid),
                         static_cast<long long>(f.imu_received_ns)) < 0)
            throw std::runtime_error("Log write failed");
        for (auto time : f.motor_received_ns)
            if (std::fprintf(file, ",%lld", static_cast<long long>(time)) < 0)
                throw std::runtime_error("Log write failed");
        const auto vector = [&](const auto& v) {
            for (auto x : v)
                if (std::fprintf(file, ",%.9g", double(x)) < 0)
                    throw std::runtime_error("Log write failed");
        };
        vector(f.hip_position);
        vector(f.hip_velocity);
        vector(f.hip_torque);
        vector(f.wheel_velocity);
        vector(f.imu.quaternion);
        vector(f.imu.euler_deg);
        vector(f.imu.gyro_deg_s);
        vector(f.imu.acc_g);
        vector(t.candidate.hips);
        vector(t.candidate.wheels);
        vector(o.applied.hips);
        vector(o.applied.wheels);
        vector(p.support_force);
        vector(p.length_target);
        vector(p.angle_target);
        unsigned attempted = 0, accepted = 0;
        for (unsigned i = 0; i < 5; ++i) {
            attempted |= unsigned(o.attempted[i]) << i;
            accepted |= unsigned(o.accepted[i]) << i;
        }
        if (std::fprintf(file,
                         ",%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
                         attempted,
                         accepted,
                         o.enable_accepted,
                         o.zero_accepted,
                         o.disable_accepted,
                         unsigned(o.fault_latched),
                         unsigned(p.compensation_requested),
                         unsigned(p.spring_model_valid),
                         unsigned(p.gravity_model_valid),
                         unsigned(p.height_control_valid),
                         unsigned(p.compensation_saturated)) < 0)
            throw std::runtime_error("Log write failed");
        vector(p.measured_length);
        vector(p.measured_angle);
        vector(p.spring_delta);
        vector(p.gravity_delta);
        vector(p.axial_force);
        vector(p.swing_torque);
        const auto& c = r.transport;
        if (std::fprintf(file,
                         ",%.9g,%.9g,%.9g,%.9g,%.9g,%lld,%.9g,%.9g,%.9g,%u,%u,%u,%u,%u,%u,%u",
                         p.height_estimate,
                         p.height_reference,
                         p.height_trim,
                         p.body_pitch,
                         p.body_roll,
                         static_cast<long long>(permit_end.load() - span_ns),
                         t.command.velocity,
                         t.command.yaw_rate,
                         t.command.leg_length,
                         t.scenario_phase,
                         unsigned(f.imu_valid),
                         unsigned(f.motors_valid),
                         unsigned(f.hips_enabled),
                         unsigned(f.hip_fault_confirmed),
                         unsigned(f.transport_fault),
                         unsigned(c.valid)) < 0)
            throw std::runtime_error("Log write failed");
        for (auto count : {c.can_callbacks,
                           c.can_invalid,
                           c.can_errors,
                           c.can_queue_drops,
                           c.imu_frames,
                           c.imu_crc_errors,
                           c.imu_invalid,
                           c.foreign_control_frames,
                           c.format_rejected,
                           c.serial_errors})
            if (std::fprintf(file, ",%llu", static_cast<unsigned long long>(count)) < 0)
                throw std::runtime_error("Log write failed");
        write_record_audit(file, r);
        if (std::fprintf(file, "\n") < 0 || std::fflush(file))
            throw std::runtime_error("Log flush failed");
        session.sync(file);
    }
};

struct Io : LqrBenchIo {
    DmCanReceiver& can;
    int index;
    Csv& csv;
    AsyncRecorder& recorder;
    ChassisConfig cfg;
    LiveInput input;
    Serial imu_port;
    Hi229 decoder;
    FeedbackFrame latest;
    std::array<int64_t, 4> disable_since{};
    int64_t end = 0;
    bool fault = false, enabling = false;
    Status rejected = Status::TransportFault;
    unsigned tx = 0;
    TransportCounters counters;
    SendDetail last_detail{};

    Io(DmCanReceiver& c, int i, Csv& f, AsyncRecorder& r, const std::string& imu, const ChassisConfig& config)
        : can(c), index(i), csv(f), recorder(r), cfg(config), input(config) {
        std::string error;
        if (!imu_port.open(imu, 921600, false, error))
            throw std::runtime_error("IMU: " + error);
    }

    int64_t now() const noexcept override {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void wait_until(int64_t value) noexcept override {
        try {
            std::this_thread::sleep_until(
                std::chrono::steady_clock::time_point(std::chrono::nanoseconds(value)));
        } catch (...) {
        }
    }

    void deadline(int64_t value) noexcept override {
        end = value;
        csv.permit_end = value;
    }

    FeedbackFrame poll() override {
        for (unsigned n = 0; n < 8; ++n) {
            uint8_t bytes[2048];
            std::string error;
            const auto size = imu_port.read(bytes, sizeof(bytes), 0, error);
            if (size < 0) {
                fault = true;
                ++counters.serial_errors;
                input.invalidate_imu();
                break;
            }
            if (!size)
                break;
            const auto received = now();
            decoder.feed(bytes, std::size_t(size), [&](const ImuSample& s) {
                input.imu(s, received);
            });
        }
        for (auto frame : can.take_frames()) {
            if (frame.device_index != index || frame.channel > 1 || frame.can_fd != (frame.channel == 0)) {
                fault = true;
                ++counters.format_rejected;
                continue;
            }
            if (frame.direction_raw)
                continue;
            if ((frame.channel == 1 && frame.id == 0x200) ||
                (frame.channel == 0 && frame.id >= 1 && frame.id <= 4)) {
                fault = true;
                ++counters.foreign_control_frames;
                continue;
            }
            frame.device_index = frame.channel == 0 ? 0 : 1;
            frame.channel = 0;
            input.motor(frame);
        }
        const auto stats = can.stats();
        fault |= stats.errors || stats.invalid || stats.queue_drops || recorder.write_errors() ||
                 recorder.dropped();
        const auto im = decoder.stats();
        counters.valid = true;
        counters.can_callbacks = stats.callbacks;
        counters.can_invalid = stats.invalid;
        counters.can_errors = stats.errors;
        counters.can_queue_drops = stats.queue_drops;
        counters.imu_frames = im.frames;
        counters.imu_crc_errors = im.crc_errors;
        counters.imu_invalid = im.invalid;
        if (fault)
            input.invalidate_transport();
        latest = input.snapshot(now());
        return latest;
    }

    bool send(const MotorFrame& f) noexcept override {
        last_detail = {true, false, SendReason::InputRejected};
        const bool enable = dm_state_frame(f, 0xfc), withdraw = withdrawal_frame(f);
        if (!withdraw) {
            rejected = Status::Stopped;
            if (stopped.load() || now() >= end) {
                last_detail.reason = SendReason::Stopped;
                return false;
            }
            rejected = fault ? Status::TransportFault : lqr_bench_health(latest, cfg, now(), !enable);
            if (rejected != Status::Running) {
                if (fault)
                    last_detail.reason = SendReason::LatchedFault;
                return false;
            }
            if (recorder.write_errors() || recorder.dropped()) {
                rejected = Status::TransportFault;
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
            last_detail.reason = SendReason::Stopped;
            return false;
        }
        last_detail.driver_attempted = true;
        const bool accepted = can.send_frame(index,
                                             f.id,
                                             f.data,
                                             f.bus == BusRole::Hips,
                                             f.bus == BusRole::Hips,
                                             f.bus == BusRole::Hips ? 0 : 1);
        last_detail.reason = accepted ? SendReason::Accepted : SendReason::DriverRejected;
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

    SendDetail last_send_detail() const noexcept override {
        return last_detail;
    }

    bool record(const FeedbackFrame& f, const TickResult& t, const OutputRecord& o) noexcept override {
        try {
            recorder.enqueue({f, t, o, counters});
            return !recorder.write_errors() && !recorder.dropped();
        } catch (...) {
            return false;
        }
    }

    bool record_timed(const FeedbackFrame& f,
                      const TickResult& t,
                      const OutputRecord& o,
                      const ControlRecord::Timing& timing) noexcept override {
        ControlRecord audit{f, t, o, counters};
        audit.timing = timing;
        recorder.enqueue(audit);
        return !recorder.write_errors() && !recorder.dropped();
    }

    bool disabled_confirmed() const noexcept override {
        for (unsigned i = 0; i < 4; ++i)
            if (disable_since[i] <= 0 || latest.motor_received_ns[i] < disable_since[i] ||
                latest.hip_status[i] != 0)
                return false;
        return true;
    }
};

int64_t duration(const std::string& s) {
    std::size_t used = 0;
    const auto n = std::stoll(s, &used);
    if (used != s.size() || n < 1 || n > 300000)
        throw std::invalid_argument("Duration must be 1..300000ms");
    return n * 1000000;
}

float number(const std::string& s) {
    std::size_t used = 0;
    const auto n = std::stof(s, &used);
    if (used != s.size() || !std::isfinite(n))
        throw std::invalid_argument("Invalid leg length");
    return n;
}
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout
                << "lqr_bench --run --manual-bench [--small-motion-plan] --serial SERIAL --imu DEVICE --leg-length M --duration-ms N --log NEW.csv\nFinite explicit operator authorization; real CAN/IMU, no fabricated RC, no RL/model.\nSmall-motion plan: 300 seconds, bounded height and <=3-second speed/yaw pulses.\n";
            return 0;
        }
        // 1. 核对显式台架参数、目标与固定授权时长。
        bool run = false, manual = false, motion = false;
        std::map<std::string, std::string> a;
        for (int i = 1; i < argc; ++i) {
            const std::string key = argv[i];
            if (key == "--run")
                run = true;
            else if (key == "--manual-bench")
                manual = true;
            else if (key == "--small-motion-plan")
                motion = true;
            else if ((key == "--serial" || key == "--imu" || key == "--leg-length" ||
                      key == "--duration-ms" || key == "--log") &&
                     i + 1 < argc) {
                if (!a.emplace(key, argv[++i]).second)
                    throw std::invalid_argument("Duplicate option");
            } else
                throw std::invalid_argument("Unknown/missing option");
        }
        if (!run || !manual || a.size() != 5)
            throw std::invalid_argument("Explicit --run --manual-bench and all parameters required");
        const auto length = number(a.at("--leg-length"));
        const auto span = duration(a.at("--duration-ms"));
        ChassisConfig cfg;
        if (length < cfg.min_leg_length || length > cfg.max_leg_length)
            throw std::invalid_argument("Length outside configured target range");
        LqrBenchProgramConfig program;
        if (motion) {
            validate_lqr_bench_program(program, cfg, length);
            if (span != 300000000000LL)
                throw std::invalid_argument("Small-motion plan must last 300000ms");
        }
        std::signal(SIGINT, stop_signal);
        std::signal(SIGTERM, stop_signal);
        std::signal(SIGHUP, stop_signal);
        std::signal(SIGPIPE, SIG_IGN);
        // 2. 创建身份锁和日志，核对 SDK/设备后建立接收。
        Owner owner(a.at("--serial"));
        LogSession session(a.at("--log"), "lqr_bench", std::vector<std::string>(argv, argv + argc));
        Csv csv(a.at("--log"), span, session);
        AsyncRecorder recorder([&](const ControlRecord& r) {
            csv.write(r);
        });
        Dl_info library{};
        if (!dladdr(reinterpret_cast<void*>(&dmcan_context_create), &library) || !library.dli_fname)
            throw std::runtime_error("Unknown SDK identity");
        verify_sha256(library.dli_fname, "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6");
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
        Io io(can, index, csv, recorder, a.at("--imu"), cfg);
        // 3. 执行限时控制与撤出，排空日志后记录完整性结果。
        const auto result = run_lqr_bench(io, cfg, length, span, stopped, motion ? &program : nullptr);
        recorder.stop();
        const auto stats = can.stats();
        const auto imu_stats = io.decoder.stats();
        std::cout << "reason=" << int(result.reason) << " enable_submitted=" << result.enables
                  << " enabled_confirmed=" << result.confirmed << " control_updates=" << result.updates
                  << " adopted_updates=" << result.valid_updates
                  << " normal_updates=" << result.normal_updates << " zero_submitted=" << result.zeros
                  << " disable_submitted=" << result.disables << " all_disabled_confirmed=" << result.disabled
                  << " SDK_frames=" << io.tx << " log_dropped=" << recorder.dropped()
                  << " log_errors=" << recorder.write_errors() << " sdk_errors=" << stats.errors
                  << " sdk_invalid=" << stats.invalid << " sdk_queue_drops=" << stats.queue_drops
                  << " imu_frames=" << imu_stats.frames << " imu_crc_errors=" << imu_stats.crc_errors
                  << " imu_invalid=" << imu_stats.invalid << " late_cycles=" << result.late_cycles
                  << " max_cycle_ns=" << result.maximum_cycle_ns
                  << " max_lateness_ns=" << result.maximum_lateness_ns << '\n';
        std::cout << "deadline_guard_triggered=" << result.deadline_guard_triggered << '\n';
        const bool control_ok = result.reason == Status::Idle && result.confirmed && result.disabled &&
                                result.valid_updates && !recorder.write_errors();
        csv.finish();
        const bool complete = session.finish(
            recorder.stats(), control_ok, "bench_status_" + std::to_string(int(result.reason)));
        return control_ok && complete ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
