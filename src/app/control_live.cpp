// 正式设备入口：解析参数、建立日志与设备，再启动控制循环。
#include "io/live_devices.hpp"
#include "io/recovery_timing.hpp"
#include "io/idle_usb_recovery.hpp"
#include "io/usb_roles.hpp"
#include "io/usb_discovery_wait.hpp"
#include "io/file_identity.hpp"
#include "control/rl/tensorrt_policy.hpp"
#include "control/rl/policy_router.hpp"
#ifdef DIRECT_EXP02_CANDIDATE
#include "control/rl/exp02_trt.hpp"
#include "control/rl/exp02_live.hpp"
#endif
#include "diagnostics/async_recorder.hpp"
#include "diagnostics/lqr14_recorder.hpp"
#include "diagnostics/log_session.hpp"
#include "diagnostics/record_audit.hpp"
#include "diagnostics/serial_audit.hpp"
#include "diagnostics/rl_capture.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "diagnostics/power_recorder.hpp"
#include "diagnostics/can_reject_log.hpp"
#include "io/can/socketcan_identity.hpp"
#include <fcntl.h>
#include <unistd.h>
#else
#include <dmcan.h>
#include <dlfcn.h>
#endif
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <csignal>
#include <cstring>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <algorithm>
#include <limits>
#include <thread>
#include <vector>

using namespace direct::control;

namespace {
static_assert(std::atomic<bool>::is_always_lock_free, "Signal stop requires lock-free atomics");
std::atomic<bool> stop_requested{false};

void signal_stop(int) {
    stop_requested.store(true, std::memory_order_relaxed);
}

#ifdef DIRECT_NATIVE_SOCKETCAN
constexpr const char* entry_name = "jetson_control_socketcan";
#else
constexpr const char* entry_name = "jetson_control_live";
constexpr const char* fast_sdk_sha = "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6";
#endif

void usage() {
    std::cout
        << entry_name << " --run --can-serial DUAL_SERIAL --imu /dev/serial/by-id/...\n"
        << "  --rc /dev/serial/by-id/... --rc-verified --engine model.engine --engine-sha256 SHA256\n"
        << "  --log new.csv [--normal-pose-confirmed] [--cpu N] [--fifo-priority N] [--duration-ms N]\n"
        << "  [--lqr14-normal] NORMAL C22 4E4C78F6, AIR J1 DB35614C\n"
        << "  [--lqr14-shadow-bank joint14.bin --lqr14-shadow-log new.csv] explicit table and trace\n"
#ifdef DIRECT_ORT_CPU
        << "  [--walk-roll-notch] manual SuperMimic Walk only, gyro X 9.5 Hz Q5 full depth\n"
        << "  [--walk-roll-hip-notch] same, plus four hip velocities (exclusive with --walk-roll-notch)\n"
        << "  [--sm4500-jump] right-down standby, SuperMimic 4500 internal jump\n"
#endif
        << "  [--jump-engine Jump.engine --jump-engine-sha256 SHA256] for existing RL jump selector\n"
        << "  [--alt-walk-engine Walk2.engine --alt-walk-engine-sha256 SHA256] right-down Walk instead of Jump\n"
        << "  [--down-engine Down.engine --down-engine-sha256 SHA256] left-up/right-up: Walk to Down\n"
        << "  [--step-engine Step.engine --step-engine-sha256 SHA256] Step up, Walk middle, Jump or Walk2 down\n"
#ifdef DIRECT_EXP02_CANDIDATE
        << "  [--exp02-depth /dev/shm/... --exp02-age-ms MS] use exp02 for the Step engine\n"
        << "  [--aa-v20-depth /dev/shm/... --exp02-age-ms MS] high Walk, visual A-A v20 Step, Walk\n"
        << "  [--exp02-step-rule FILE] override the visual Step trigger window\n"
#endif
        << "  [--down-observe] legacy Walk-only descent mode, mutually exclusive with --down-engine\n"
        << entry_name << " --check-communications --can-serial DUAL_SERIAL --imu PATH --rc PATH\n"
        << "  [--duration-ms N] observes feedback only; no model, motor enable, or motor commands.\n"
        << "  [--recover-idle-usb] startup only, requires a physically disarmed chassis.\n"
        << "  Use --auto-usb in place of --imu PATH --rc PATH to match the adapters on the CAN hub.\n"
#ifdef DIRECT_NATIVE_SOCKETCAN
        << "Both modes require --hip-dev-id 0|1 on the specified gs_usb serial. Other port = wheels.\n"
        << "Optional --configure-can brings down-state ports up: hips FD 1M/4M, wheels classic 1M.\n"
#else
        << "Dual converter: channel 0 = hips FD 1M/4M; channel 1 = wheels classic CAN 1M.\n"
#endif
        << "Real actuator control. Startup and communication recovery follow the fresh RC switch position.\n";
}

int integer(const std::string& text, int minimum, int maximum) {
    std::size_t used = 0;
    const auto value = std::stol(text, &used);
    if (used != text.size() || value < minimum || value > maximum)
        throw std::invalid_argument("Invalid numeric argument");
    return int(value);
}

struct LogFile {
    FILE* file = nullptr;
    LogSession& session;
    std::array<char, 65536> csv_buffer{};
    unsigned pending_rows = 0;
    bool previous_fault = false;
    RlCaptureLog capture;

    LogFile(const std::string& path, LogSession& owner, bool observe_down)
        : session(owner), capture(path, observe_down) {
        file = std::fopen(path.c_str(), "wx");
        if (!file)
            throw std::runtime_error("Cannot exclusively create control log");
        if (std::setvbuf(file, csv_buffer.data(), _IOFBF, csv_buffer.size()) != 0) {
            std::fclose(file);
            file = nullptr;
            throw std::runtime_error("Cannot buffer control log");
        }
        if (std::fprintf(
                file,
                "now_ns,mode,status,permit,candidate_valid,dispatch,enable,disable,fault,imu_rx_ns,rc_rx_ns,h0_rx,h1_rx,h2_rx,h3_rx,w0_rx,w1_rx,h0,h1,h2,h3,w0,w1,attempted,accepted,enable_ok,zero_ok,disable_ok,withdrawn,output_fault,output_fault_status,policy_requested_profile,policy_applied_profile,process_route,recovery_phase,recovery_fault,jump_phase,jump_reason,stair_phase,stair_reason,air_valid,flight,landed,FN_left,FN_right,L_ref_left,L_ref_right,angle_ref_left,angle_ref_right,leg_length_reset,recovery_retry,post_phase,recovery_exhausted,q0,q1,q2,q3,dq0,dq1,dq2,dq3,feedback_torque0,feedback_torque1,feedback_torque2,feedback_torque3,wheel_velocity0,wheel_velocity1,qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,gx_deg_s,gy_deg_s,gz_deg_s,ax_g,ay_g,az_g,motors_valid,hips_enabled,imu_valid,rc_valid,hip_fault,transport_fault,receiver_diag_valid,receiver_first_fault,imu_link_state,rc_link_state,imu_generation,rc_generation,imu_reopen_attempts,rc_reopen_attempts,imu_serial_errors,rc_serial_errors%s,compensation_requested,spring_model_valid,gravity_model_valid,compensation_saturated,spring_h0,spring_h1,spring_h2,spring_h3,gravity_h0,gravity_h1,gravity_h2,gravity_h3,imu_recovery_pending,imu_recovery_ready_ns%s,receiver_last_fault,transport_fault_epoch,can_invalid_format,can_timestamp_missing,can_timestamp_invalid,can_last_invalid_role,can_clock_steps,can_clock_discards,can_errors,can_queue_drops,can_invalid,step_standby%s\n",
                record_audit_columns, serial_audit_columns, process_audit_columns) < 0 ||
            std::fflush(file) != 0) {
            std::fclose(file);
            file = nullptr;
            throw std::runtime_error("Cannot initialize control log");
        }
    }

    ~LogFile() {
        if (file)
            std::fclose(file);
    }

    void finish() {
        capture.finish();
        session.sync(file, true);
        const int result = std::fclose(file);
        file = nullptr;
        if (result)
            throw std::runtime_error("control CSV close failed");
    }

    void write(const ControlRecord& record) {
        const auto& f = record.feedback;
        const auto& t = record.control;
        const auto& o = record.output;
        unsigned attempts = 0, accepted = 0;
        for (unsigned i = 0; i < 5; ++i) {
            attempts |= unsigned(o.attempted[i]) << i;
            accepted |= unsigned(o.accepted[i]) << i;
        }
        if (std::fprintf(file,
                         "%lld,%d,%d,%u,%u,%u,%u,%u,%u,%lld,%lld",
                         static_cast<long long>(t.now_ns),
                         int(t.mode),
                         int(t.status),
                         unsigned(t.permit),
                         unsigned(t.candidate.valid),
                         unsigned(t.dispatch),
                         unsigned(t.enable_requested),
                         unsigned(t.disable_requested),
                         unsigned(t.fault_latched),
                         static_cast<long long>(f.imu_received_ns),
                         static_cast<long long>(f.remote_received_ns)) < 0)
            throw std::runtime_error("Log write failed");
        for (auto time : f.motor_received_ns)
            if (std::fprintf(file, ",%lld", static_cast<long long>(time)) < 0)
                throw std::runtime_error("Log write failed");
        for (float v : t.candidate.hips)
            if (std::fprintf(file, ",%.9g", v) < 0)
                throw std::runtime_error("Log write failed");
        for (float v : t.candidate.wheels)
            if (std::fprintf(file, ",%.9g", v) < 0)
                throw std::runtime_error("Log write failed");
        if (std::fprintf(file,
                         ",%u,%u,%u,%u,%u,%u,%u,%d",
                         attempts,
                         accepted,
                         o.enable_accepted,
                         o.zero_accepted,
                         o.disable_accepted,
                         unsigned(o.withdrawn),
                         unsigned(o.fault_latched),
                         int(o.fault_status)) < 0)
            throw std::runtime_error("Log output write failed");
        const auto& p = t.process;
        if (std::fprintf(file,
                         ",%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%u,%u",
                         t.policy_requested ? int(t.policy.profile) : -1,
                         int(t.policy_profile),
                         int(p.route),
                         p.recovery_phase,
                         p.recovery_fault,
                         p.jump_phase,
                         p.jump_reason,
                         p.stair_phase,
                         p.stair_reason,
                         unsigned(p.air_valid),
                         unsigned(p.flight),
                         unsigned(p.landed),
                         p.support_force[0],
                         p.support_force[1],
                         p.length_target[0],
                         p.length_target[1],
                         p.angle_target[0],
                         p.angle_target[1],
                         t.leg_length_reset.value_or(std::numeric_limits<float>::quiet_NaN()),
                         p.recovery_retry,
                         p.post_phase,
                         unsigned(p.recovery_exhausted)) < 0)
            throw std::runtime_error("Log process write failed");
        const auto vector = [&](const auto& values) {
            for (float value : values)
                if (std::fprintf(file, ",%.9g", value) < 0)
                    throw std::runtime_error("Log feedback write failed");
        };
        vector(f.hip_position);
        vector(f.hip_velocity);
        vector(f.hip_torque);
        vector(f.wheel_velocity);
        vector(f.imu.quaternion);
        vector(f.imu.euler_deg);
        vector(f.imu.gyro_deg_s);
        vector(f.imu.acc_g);
        if (std::fprintf(file,
                         ",%u,%u,%u,%u,%u,%u",
                         unsigned(f.motors_valid),
                         unsigned(f.hips_enabled),
                         unsigned(f.imu_valid),
                         unsigned(f.remote_valid),
                         unsigned(f.hip_fault_confirmed),
                         unsigned(f.transport_fault)) < 0)
            throw std::runtime_error("Log feedback write failed");
        const auto& receiver = record.receiver;
        if (std::fprintf(file,
                         ",%u,%u,%u,%u",
                         unsigned(receiver.valid),
                         unsigned(receiver.first_fault),
                         unsigned(receiver.imu_state),
                         unsigned(receiver.remote_state)) < 0)
            throw std::runtime_error("Log receiver state write failed");
        for (uint64_t count : {receiver.imu_generation,
                               receiver.remote_generation,
                               receiver.imu_reopen_attempts,
                               receiver.remote_reopen_attempts,
                               receiver.imu_serial_errors,
                               receiver.remote_serial_errors})
            if (std::fprintf(file, ",%llu", static_cast<unsigned long long>(count)) < 0)
                throw std::runtime_error("Log receiver counters write failed");
        write_record_audit(file, record);
        if (std::fprintf(file,
                         ",%u,%u,%u,%u",
                         unsigned(p.compensation_requested),
                         unsigned(p.spring_model_valid),
                         unsigned(p.gravity_model_valid),
                         unsigned(p.compensation_saturated)) < 0)
            throw std::runtime_error("Log compensation write failed");
        vector(p.spring_delta);
        vector(p.gravity_delta);
        if (std::fprintf(file,
                         ",%u,%lld",
                         unsigned(f.imu_recovery_pending),
                         static_cast<long long>(f.imu_recovery_ready_ns)) < 0)
            throw std::runtime_error("Log IMU recovery write failed");
        write_serial_audit(file, receiver);
        if (std::fprintf(file,
                         ",%u,%llu,%llu,%llu,%llu,%d,%llu,%llu,%llu,%llu,%llu,%u",
                         unsigned(receiver.last_fault),
                         static_cast<unsigned long long>(receiver.transport_fault_epoch),
                         static_cast<unsigned long long>(receiver.can_invalid_format),
                         static_cast<unsigned long long>(receiver.can_timestamp_missing),
                         static_cast<unsigned long long>(receiver.can_timestamp_invalid),
                         receiver.can_last_invalid_role,
                         static_cast<unsigned long long>(receiver.can_clock_steps),
                         static_cast<unsigned long long>(receiver.can_clock_discards),
                         static_cast<unsigned long long>(receiver.can_errors),
                         static_cast<unsigned long long>(receiver.can_drops),
                         static_cast<unsigned long long>(receiver.can_invalid), unsigned(t.command.step_standby)) < 0)
            throw std::runtime_error("Log CAN diagnostics write failed");
        write_process_audit(file, record);
        if (std::fputc('\n', file) == EOF)
            throw std::runtime_error("Log row end failed");
        // 仅后台线程批量刷新。故障首拍和撤出立即刷新，磁盘同步仍由 session 负责。
        const bool fault = t.fault_latched || f.transport_fault || o.fault_latched;
        if (++pending_rows >= 32 || (fault && !previous_fault) || o.withdrawn) {
            if (std::fflush(file) != 0)
                throw std::runtime_error("Log flush failed");
            pending_rows = 0;
        }
        previous_fault = fault;
        capture.write(record);
        session.sync(file);
    }
};

class RunSource : public FeedbackProvider {
public:
    RunSource(LiveDevices& devices, std::atomic<bool>& stop, AsyncRecorder& recorder)
        : devices_(devices), stop_(stop), recorder_(recorder) {
    }

    bool read(int64_t now, ControlInput& input) override {
        if (stop_.load(std::memory_order_acquire) || recorder_.write_errors()) {
            stop_ = true;
            return false;
        }
        return devices_.read(now, input);
    }

    void reset_leg_length(float value) override {
        devices_.reset_leg_length(value);
    }

private:
    LiveDevices& devices_;
    std::atomic<bool>& stop_;
    AsyncRecorder& recorder_;
};

int check_communications(const LiveDeviceConfig& devices_config,
                         const ChassisConfig& config,
                         int duration_ms) {
    const auto start = std::chrono::steady_clock::now();
    LiveDevices devices(devices_config, config, &stop_requested);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration_ms);
    std::array<int64_t, 4> last{-1, -1, -1, -1};
    std::array<unsigned, 4> samples{};
    auto consecutive_begin = deadline;
    double longest_ready_ms = 0;
    bool ready = false, lost_after_ready = false;
    while (!stop_requested.load() && std::chrono::steady_clock::now() < deadline && !devices.failed()) {
        const auto now = std::chrono::steady_clock::now();
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        ControlInput input{};
        devices.read(ns, input);
        const auto& f = input.feedback;
        const std::array<int64_t, 4> stamp{
            f.imu_received_ns, f.remote_received_ns, f.motor_received_ns[4], f.motor_received_ns[5]};
        for (unsigned i = 0; i < stamp.size(); ++i) {
            if (stamp[i] > last[i]) {
                last[i] = stamp[i];
                ++samples[i];
            }
        }
        const auto fresh = [&](int64_t timestamp, int64_t timeout) {
            return timestamp >= 0 && f.now_ns >= timestamp && f.now_ns - timestamp <= timeout;
        };
        const bool current = !f.transport_fault && f.imu_valid && f.remote_valid &&
                             fresh(stamp[0], config.serial_timeout_ns) &&
                             fresh(stamp[1], config.serial_timeout_ns) &&
                             fresh(stamp[2], config.dji_timeout_ns) && fresh(stamp[3], config.dji_timeout_ns);
        if (current) {
            if (!ready) {
                consecutive_begin = now;
                std::cout << "communications_ready_ms="
                          << std::chrono::duration<double, std::milli>(now - start).count() << std::endl;
            }
            longest_ready_ms = std::max(
                longest_ready_ms, std::chrono::duration<double, std::milli>(now - consecutive_begin).count());
        } else if (ready) {
            lost_after_ready = true;
        }
        ready = current;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto diagnostics = devices.diagnostics();
    std::cout << "communications_check imu_updates=" << samples[0] << " rc_updates=" << samples[1]
              << " left_wheel_updates=" << samples[2] << " right_wheel_updates=" << samples[3]
              << " longest_ready_ms=" << longest_ready_ms << " io_fault=" << devices.failed()
              << " lost_after_ready=" << lost_after_ready
              << " first_fault=" << static_cast<unsigned>(diagnostics.first_fault) << " motor_commands=0\n";
    return ready && !lost_after_ready && longest_ready_ms >= 1000 && !devices.failed() &&
                   !stop_requested.load()
               ? 0
               : 1;
}
}

static int run_entry(int argc, char** argv) {
    bool managed_startup_recovery = false;
#ifdef DIRECT_NATIVE_SOCKETCAN
    // 只在启动阶段同步写入，避免直接断电后仅剩空的 NORMAL CSV。控制拍不做文件 I/O。
    std::string startup_log;
    const auto startup_note = [&](const std::string& message) {
        std::cerr << "D16 startup " << message << '\n';
        if (startup_log.empty())
            return;
        const int fd = ::open(startup_log.c_str(), O_WRONLY | O_APPEND | O_CLOEXEC | O_NOFOLLOW);
        if (fd < 0) {
            std::cerr << "D16 startup log open failed errno=" << errno << '\n';
            return;
        }
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        if (::dprintf(fd, "%lld %s\n", static_cast<long long>(ms), message.c_str()) < 0 || ::fsync(fd))
            std::cerr << "D16 startup log write failed errno=" << errno << '\n';
        ::close(fd);
    };
#endif
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            usage();
            return 0;
        }
        // 1. 解析运行参数，核对设备身份、遥控确认和调度要求。
        std::map<std::string, std::string> args;
        bool run = false, check = false, recover_usb = false, rc_verified = false, normal = false;
        bool auto_usb = false, static_capture = false, down_observe = false;
        bool normal14 = false, sm_jump = false;
#ifdef DIRECT_ORT_CPU
        WalkNotch roll_notch = WalkNotch::Off;
#endif
        LiveDeviceConfig devices_config;
        for (int i = 1; i < argc; ++i) {
            const std::string option = argv[i];
            if (option == "--run") {
                if (run)
                    throw std::invalid_argument("Duplicate --run");
                run = true;
#ifdef DIRECT_ORT_CPU
            } else if (option == "--sm4500-jump") {
                if (sm_jump)
                    throw std::invalid_argument("Duplicate --sm4500-jump");
                sm_jump = true;
            } else if (option == "--walk-roll-notch" || option == "--walk-roll-hip-notch") {
                if (roll_notch != WalkNotch::Off)
                    throw std::invalid_argument("Duplicate or conflicting Walk notch options");
                roll_notch = option == "--walk-roll-notch" ? WalkNotch::Gyro : WalkNotch::GyroAndHips;
#endif
            } else if (option == "--lqr14-normal") {
                if (normal14)
                    throw std::invalid_argument("Duplicate --lqr14-normal");
                normal14 = true;
            } else if (option == "--check-communications") {
                if (check)
                    throw std::invalid_argument("Duplicate --check-communications");
                check = true;
            } else if (option == "--recover-idle-usb") {
                if (recover_usb)
                    throw std::invalid_argument("Duplicate --recover-idle-usb");
                recover_usb = true;
            } else if (option == "--auto-usb") {
                if (auto_usb)
                    throw std::invalid_argument("Duplicate --auto-usb");
                auto_usb = true;
#ifdef DIRECT_NATIVE_SOCKETCAN
            } else if (option == "--hip-dev-id") {
                if (devices_config.hip_dev_id != -1 || i + 1 >= argc)
                    throw std::invalid_argument("Duplicate or missing --hip-dev-id");
                devices_config.hip_dev_id = integer(argv[++i], 0, 1);
            } else if (option == "--configure-can") {
                if (devices_config.configure_can)
                    throw std::invalid_argument("Duplicate --configure-can");
                devices_config.configure_can = true;
#endif
            } else if (option == "--rc-verified") {
                rc_verified = true;
            } else if (option == "--down-observe") {
                if (down_observe)
                    throw std::invalid_argument("Duplicate --down-observe");
                down_observe = true;
            } else if (option == "--static-height-capture") {
                if (static_capture)
                    throw std::invalid_argument("Duplicate --static-height-capture");
                static_capture = true;
            } else if (option == "--normal-pose-confirmed") {
                normal = true;
            } else {
                const std::vector<std::string> names{"--can-serial",
#ifdef DIRECT_EXP02_CANDIDATE
                                                        "--aa-v20-depth",
                                                        "--exp02-depth", "--exp02-age-ms", "--exp02-step-rule",
#endif
                                                        "--imu",
                                                        "--rc",
                                                        "--engine",
                                                        "--engine-sha256",
                                                        "--alt-walk-engine",
                                                        "--alt-walk-engine-sha256",
                                                        "--jump-engine",
                                                        "--jump-engine-sha256",
                                                        "--down-engine",
                                                        "--down-engine-sha256",
                                                        "--step-engine",
                                                        "--step-engine-sha256",
                                                        "--log",
                                                        "--lqr14-shadow-bank",
                                                        "--lqr14-shadow-log",
                                                        "--cpu",
                                                        "--fifo-priority",
                                                        "--duration-ms"};
                if (std::find(names.begin(), names.end(), option) == names.end() || i + 1 >= argc ||
                    !args.emplace(option, argv[++i]).second)
                    throw std::invalid_argument("Unknown, missing or duplicate argument: " + option);
            }
        }
        if (args.count("--down-engine") != args.count("--down-engine-sha256") ||
            (args.count("--down-engine") && (!run || down_observe || static_capture)))
            throw std::invalid_argument("Down needs an engine pair in --run, without capture or observe mode");
        if (down_observe && (!run || static_capture))
            throw std::invalid_argument("--down-observe requires --run without --static-height-capture");
        down_observe = down_observe || args.count("--down-engine");
        if (args.count("--step-engine") != args.count("--step-engine-sha256") ||
            (args.count("--step-engine") && (!run || static_capture || down_observe)))
            throw std::invalid_argument("Step requires a dedicated paired engine without Down or height capture");
        const bool alt_walk = args.count("--alt-walk-engine");
        if (sm_jump && (!run || !args.count("--step-engine") || alt_walk || down_observe || static_capture))
            throw std::invalid_argument("SuperMimic jump requires Step without alternate Walk");
#ifdef DIRECT_ORT_CPU
        if (roll_notch != WalkNotch::Off && (!run || !args.count("--step-engine") || static_capture || alt_walk))
            throw std::invalid_argument("Walk roll notch requires standard manual Walk mapping");
#endif
        if (alt_walk != bool(args.count("--alt-walk-engine-sha256")) ||
            (alt_walk && (!args.count("--step-engine") || args.count("--jump-engine"))))
            throw std::invalid_argument("Alternate Walk requires a paired engine and Step, without Jump");
#ifdef DIRECT_EXP02_CANDIDATE
        const bool aa_v20 = args.count("--aa-v20-depth");
        if (aa_v20) {
            if (args.count("--exp02-depth"))
                throw std::invalid_argument("Choose one depth source");
            args.emplace("--exp02-depth", args.at("--aa-v20-depth"));
        }
        const bool visual = args.count("--exp02-depth");
        if (visual != bool(args.count("--exp02-age-ms")) ||
            (visual && (!args.count("--step-engine") || (!args.count("--jump-engine") && !alt_walk && !sm_jump) ||
                        args.at("--exp02-depth").rfind("/dev/shm/", 0) != 0)))
            throw std::invalid_argument("exp02 requires Step, Jump or alternate Walk, tmpfs frame and age limit");
        const int64_t age_ns = visual ? int64_t(integer(args.at("--exp02-age-ms"), 1, 100)) * 1000000 : 0;
        StepDepthRule step_rule = aa_v20 ? aa_step_rule : StepDepthRule{};
        if (args.count("--exp02-step-rule")) {
            if (!visual)
                throw std::invalid_argument("Step depth rule requires exp02");
            std::ifstream file(args.at("--exp02-step-rule"));
            step_rule = StepDepthRule::read(file);
        }
#endif
        if (run == check || (run && !rc_verified))
            throw std::invalid_argument("Select --check-communications or --run with verified RC hardware");
        const auto required = [&](const std::string& key) -> std::string {
            const auto found = args.find(key);
            if (found == args.end() || found->second.empty())
                throw std::invalid_argument("Missing " + key);
            return found->second;
        };
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (devices_config.hip_dev_id < 0)
            throw std::invalid_argument("Specify the verified --hip-dev-id 0 or 1");
#endif
        devices_config.can_serial = required("--can-serial");
        devices_config.auto_usb = auto_usb;
        if (auto_usb) {
            if (args.count("--imu") || args.count("--rc"))
                throw std::invalid_argument("Choose either --auto-usb or explicit serial paths");
        } else {
            devices_config.imu_device = required("--imu");
            devices_config.rc_device = required("--rc");
        }
        devices_config.rc_verified = rc_verified;
        devices_config.recovering_usb =
            run && auto_usb && std::getenv("JETSON_DIRECT_USB_RECOVERY") != nullptr;
        if (devices_config.recovering_usb)
            std::cerr
                << "USB recovery: require fresh withdrawal, stable feedback and new hip confirmations\n";
        devices_config.normal_pose_confirmed = normal;
        LoopScheduling scheduling;
        if (args.count("--cpu"))
            scheduling.cpu = integer(args.at("--cpu"), 0, 1023);
        if (args.count("--fifo-priority"))
            scheduling.fifo_priority = integer(args.at("--fifo-priority"), 1, 99);
        const int duration = args.count("--duration-ms") ? integer(args.at("--duration-ms"), 1, 86400000) : 0;
#ifdef DIRECT_NATIVE_SOCKETCAN
        const auto* runtime_directory = std::getenv("RUNTIME_DIRECTORY");
        managed_startup_recovery = run && auto_usb && recover_usb && !duration &&
                                   runtime_directory && *runtime_directory;
        if (managed_startup_recovery) {
            devices_config.idle_usb_reset_marker = std::string(runtime_directory) + "/startup-usb-reset";
            devices_config.serial_timeout_probe = serial_usb_timed_out;
        }
#endif
        const auto engine = run ? required("--engine") : std::string{};
        const auto sha = run ? required("--engine-sha256") : std::string{};
        const auto log = run ? required("--log") : std::string{};
#ifdef DIRECT_NATIVE_SOCKETCAN
        const char* startup_path = std::getenv("RL2027_STARTUP_LOG");
        const bool service_start = run && auto_usb && devices_config.configure_can && !duration &&
                                   !recover_usb && !managed_startup_recovery && startup_path && *startup_path;
        if (service_start) {
            if (std::filesystem::path(log).parent_path() / "startup.log" != startup_path)
                throw std::invalid_argument("Startup log must belong to this control session");
            startup_log = startup_path;
            startup_note("controller started; discovering USB roles");
        }
#else
        constexpr bool service_start = false;
#endif
        const bool shadow_requested = args.count("--lqr14-shadow-bank") != 0;
        if (shadow_requested != (args.count("--lqr14-shadow-log") != 0) || (shadow_requested && !run))
            throw std::invalid_argument("LQR14 shadow requires --run and paired bank/log options");
        if (normal14 && !run)
            throw std::invalid_argument("--lqr14-normal requires --run");
        if (shadow_requested) {
            const auto canonical = [](const std::string& value) {
                return std::filesystem::weakly_canonical(std::filesystem::absolute(value));
            };
            if (canonical(required("--lqr14-shadow-log")) == canonical(log))
                throw std::invalid_argument("LQR14 shadow cannot use the control log");
        }
        if (args.count("--jump-engine") != args.count("--jump-engine-sha256"))
            throw std::invalid_argument("Jump engine path and SHA-256 must be provided together");
        if (alt_walk && (required("--alt-walk-engine-sha256") == sha ||
                         required("--alt-walk-engine-sha256") == required("--step-engine-sha256")))
            throw std::invalid_argument("Alternate Walk must differ from Walk and Step");
        if (args.count("--step-engine") && args.count("--jump-engine") &&
            (required("--jump-engine-sha256") == sha ||
             required("--jump-engine-sha256") == required("--step-engine-sha256")))
            throw std::invalid_argument("Jump engine must differ from Walk and Step");
        std::signal(SIGINT, signal_stop);
        std::signal(SIGTERM, signal_stop);
#ifndef DIRECT_NATIVE_SOCKETCAN
        Dl_info loaded{};
        if (!dladdr(reinterpret_cast<void*>(&dmcan_context_create), &loaded) || !loaded.dli_fname)
            throw std::runtime_error("Cannot identify loaded SDK");
        verify_sha256(loaded.dli_fname, fast_sdk_sha);
#endif
        if (auto_usb) {
            UsbRoles roles;
            try {
                const bool found = wait_for_usb_roles(
                    roles, managed_startup_recovery || service_start,
                    [&] { return discover_usb_roles(devices_config.can_serial); },
                    [] { return stop_requested.load(); },
                    [] { return std::chrono::steady_clock::now(); },
                    [](auto until) { std::this_thread::sleep_until(until); },
                    [](const char* reason) { std::cerr << "D16 waiting for USB roles: " << reason << '\n'; });
                if (!found)
                    return 0;
            } catch (const std::runtime_error&) {
                if (devices_config.recovering_usb && !duration && !stop_requested.load())
                    return 75;
                throw;
            }
            std::cout << "USB roles: IMU=" << roles.imu.tty << " RC=" << roles.remote.tty
                      << " CAN=" << (roles.can.tty.empty() ? roles.can.address : roles.can.tty)
                      << " hub=" << roles.hub.filename() << std::endl;
        }
        if (recover_usb) {
            const bool reset = prepare_idle_usb(devices_config, stop_requested, std::cout);
#ifdef DIRECT_NATIVE_SOCKETCAN
            if (reset && run)
                devices_config.recovering_usb = true;
#else
            (void)reset;
#endif
        }
        if (stop_requested.load())
            return 0;
#ifdef DIRECT_NATIVE_SOCKETCAN
        const auto pair = discover_can_pair(devices_config.can_serial);
        const unsigned hip = unsigned(devices_config.hip_dev_id);
        std::cout << "SocketCAN serial=" << devices_config.can_serial << " hip=" << pair.ports[hip].name
                  << " dev_id=" << hip << " wheel=" << pair.ports[hip ^ 1].name << " dev_id=" << (hip ^ 1)
                  << std::endl;
#endif
        if (check)
            return check_communications(devices_config, ChassisConfig{}, duration ? duration : 12000);
#ifndef DIRECT_NATIVE_SOCKETCAN
        std::cout << "SDK=" << loaded.dli_fname << " sha256=" << fast_sdk_sha << " ";
#endif
        std::cout << "engine=" << engine << " sha256=" << sha << '\n';
        // 2. 校验并预热模型，建立推理线程和日志会话。
        TensorRtPolicy network(engine, sha);
        std::unique_ptr<TensorRtPolicy> alt_walk_network;
        if (alt_walk) {
            alt_walk_network = std::make_unique<TensorRtPolicy>(required("--alt-walk-engine"),
                                                               required("--alt-walk-engine-sha256"));
            std::cout << "WalkAlt profile=4 ready: " << required("--alt-walk-engine") << std::endl;
        }
#ifdef DIRECT_EXP02_CANDIDATE
        std::unique_ptr<exp02::Engine> vision;
        if (visual) {
            vision = std::make_unique<exp02::Engine>(required("--step-engine"), required("--step-engine-sha256"));
            for (int i = 0; i < 5; ++i)
                vision->run({}, {}, {});
            std::cout << (aa_v20 ? "Step profile=3 A-A v20 visual: " : "Step profile=3 exp02 candidate: ")
                      << required("--step-engine") << std::endl;
        }
#endif
        std::unique_ptr<TensorRtPolicy> step_network;
        if (args.count("--step-engine")
#ifdef DIRECT_EXP02_CANDIDATE
            && !visual
#endif
        ) {
            if (required("--step-engine-sha256") == sha)
                throw std::invalid_argument("Step engine must differ from Walk");
            step_network = std::make_unique<TensorRtPolicy>(required("--step-engine"),
                                                           required("--step-engine-sha256"));
            std::cout << "Step profile=3 ready: " << required("--step-engine") << std::endl;
        }
        std::unique_ptr<TensorRtPolicy> down_network;
        if (args.count("--down-engine")) {
            if (required("--down-engine-sha256") == sha)
                throw std::invalid_argument("Down engine must differ from Walk");
            down_network = std::make_unique<TensorRtPolicy>(required("--down-engine"),
                                                           required("--down-engine-sha256"));
            std::cout << "Down profile=2 ready: " << required("--down-engine") << std::endl;
        }
        std::unique_ptr<TensorRtPolicy> jump_network;
        if (args.count("--jump-engine")) {
            jump_network =
                std::make_unique<TensorRtPolicy>(required("--jump-engine"), required("--jump-engine-sha256"));
            std::cout << (sm_jump ? "Jump profile=5 ready: " : "Jump profile=1 ready: ")
                      << required("--jump-engine") << std::endl;
        }
        ChassisConfig chassis_config;
        PolicyWorker::WalkOutput walk_output;
#ifdef DIRECT_ORT_CPU
        if (sha == "5941c68957d1cfc90127615bb2c2a64c121373288ccef815093ef459d6411279") {
            chassis_config.rl.walk8300 = true;
            chassis_config.rl.walk_forward_limit = 2.5f;
            std::cout << "Walk 8300 mixed profile=0 history=125 CH5=26/28/30cm accel=4" << std::endl;
        }
        if (args.count("--step-engine-sha256") &&
            required("--step-engine-sha256") == "a7cfea82fbf41192d423f3ecea3c566d8f556dd1f966c20846a4cef957113702") {
            chassis_config.rl.step_forward_limit = 1.4f;
            std::cout << "Step impact25 g036 state=232 levels=1/2 max=1.4m/s" << std::endl;
        }
        if (network.recurrent_walk()) {
            chassis_config.rl.recurrent_walk = true;
            walk_output = [&network] { return network.walk_output(); };
            std::cout << "Walk profile=0 SuperMimic 4500 AUTO FP32 memory=139 ready" << std::endl;
        }
        if (sm_jump) {
            if (jump_network && chassis_config.rl.walk8300 && jump_network->recurrent_walk())
                walk_output = [&jump_network] { return jump_network->walk_output(); };
            else if (jump_network || !network.recurrent_walk())
                throw std::invalid_argument("Internal jump requires SuperMimic 4500 AUTO");
            chassis_config.rl.supermimic_jump = true;
            std::cout << "SuperMimic 4500 AUTO jump profile=5 scale=" << JumpPolicyConfig::output_scale
                      << " internal preload" << std::endl;
        }
        if (roll_notch != WalkNotch::Off) {
            if (!network.recurrent_walk())
                throw std::invalid_argument("Walk roll notch requires SuperMimic 4500 AUTO");
            chassis_config.rl.walk_roll_notch = roll_notch;
            std::cout << "Manual Walk roll gyro X"
                      << (roll_notch == WalkNotch::GyroAndHips ? " + four hip velocities" : "")
                      << " notch 9.5 Hz Q=5 full depth rate=100 Hz" << std::endl;
        }
#endif
        chassis_config.static_height_capture = static_capture;
        chassis_config.down_observe = down_observe;
        chassis_config.rl.jump_model_available = bool(jump_network) && !sm_jump;
        chassis_config.rl.alt_walk_model_available = bool(alt_walk_network);
        chassis_config.rl.down_model_available = bool(down_network);
        chassis_config.rl.step_model_available = bool(step_network);
        if (stop_requested.load())
            return 0;
        PolicyRouter legacy{network, jump_network.get(), down_network.get(), step_network.get(),
                            alt_walk_network.get()};
#ifdef DIRECT_EXP02_CANDIDATE
        std::optional<exp02::Live<PolicyRouter, exp02::Engine>> route;
        if (vision) {
            route.emplace(legacy, *vision, age_ns);
            chassis_config.rl.step_model_available = true;
            chassis_config.rl.aa_v20_direct = aa_v20;
            chassis_config.rl.step_vision_max_age_ns = age_ns;
            chassis_config.rl.step_confirm_frames = step_rule.frames;
            std::cout << "Step standby: high Walk, "
                      << (step_rule.frames ? "visual trigger configured" : "record only, visual trigger disabled")
                      << std::endl;
        }
        PolicyWorker inference([&](const PolicyInput& in) {
            if (!route)
                return legacy(in);
            return route->infer(in, [&] { return exp02::latest(args.at("--exp02-depth")); }, exp02::clock_ns);
        }, [&]() -> StepDepthSample {
            const auto packet = exp02::latest(args.at("--exp02-depth"));
            if (packet.capture_ns <= 0 || packet.capture_ns > packet.arrival_ns ||
                packet.arrival_ns > exp02::clock_ns())
                return {};
            return inspect_step_depth(packet.depth, packet.number, packet.capture_ns, step_rule);
        }, walk_output, [&] { return route ? route->trace() : StepTrace{}; });
#else
        PolicyWorker inference(legacy, {}, walk_output);
#endif
        // 首次投入后由后台写线程建目录和文件，同一服务会话内暂停后继续追加。
        std::filesystem::path session_folder;
        if (managed_startup_recovery) {
            const char* id = std::getenv("INVOCATION_ID");
            if (id && std::strlen(id) == 32 && std::strspn(id, "0123456789abcdef") == 32) {
                const auto folder = std::filesystem::path("/var/log/jetson-direct") / (std::string("session-") + id);
                if (folder / "control.csv" == log)
                    session_folder = folder;
            }
        }
        std::atomic<bool> recording{false};
        std::unique_ptr<LogSession> session;
        std::unique_ptr<LogFile> file;
#ifdef DIRECT_NATIVE_SOCKETCAN
        std::unique_ptr<PowerRecorder> power;
        CanRejectLog rejected;
        rejected.queue.set_recording(false);
        devices_config.can_rejects = &rejected.queue;
#endif
        AsyncRecorder recorder([&](const ControlRecord& record) {
            if (!record.log_sequence && record.receiver.valid) {
                const auto& f = record.feedback;
                const auto& d = record.receiver;
                const auto age = f.remote_received_ns < 0 ? -1 : (f.now_ns - f.remote_received_ns) / 1000000;
                std::fprintf(stderr,
                             "D16 standby rc=%u age_ms=%lld s1=%d s2=%d wheel=%d level=%d stop=%u "
                             "accepted=%llu errors=%llu reopens=%llu transport_fault=%u hips_enabled=%u\n",
                             unsigned(f.remote_valid), static_cast<long long>(age), f.remote_s1, f.remote_s2,
                             f.remote_wheel, f.remote_height_level, unsigned(record.control.command.confirmed_stop),
                             static_cast<unsigned long long>(d.remote_rx.accepted),
                             static_cast<unsigned long long>(d.remote_rx.decode_errors),
                             static_cast<unsigned long long>(d.remote_reopen_attempts),
                             unsigned(f.transport_fault), unsigned(f.hips_enabled));
                return;
            }
            if (!file) {
                if (!record.log_sequence)
                    return;
                if (!session_folder.empty() && !std::filesystem::create_directory(session_folder))
                    throw std::runtime_error("Existing D16 session directory");
                session = std::make_unique<LogSession>(log, entry_name, std::vector<std::string>(argv, argv + argc));
                file = std::make_unique<LogFile>(log, *session, down_observe);
#ifdef DIRECT_NATIVE_SOCKETCAN
                rejected.open(log);
                power = std::make_unique<PowerRecorder>(log, "/", &recording);
#endif
                std::cout << "CONTROL LOG=" << log << std::endl;
            }
#ifdef DIRECT_NATIVE_SOCKETCAN
            rejected.drain(record.log_sequence ? 64 : 1024);
#endif
            if (record.log_sequence) {
                file->write(record);
            } else {
                file->capture.pause();
                session->sync(file->file, true);
                file->pending_rows = 0;
            }
        });
        std::cout << "CAN serial=" << devices_config.can_serial << " hips=FD 1M/4M wheels=classic 1M\n";
        // 关节旁路只保存有效 NORMAL，跨过程连续记录由主日志负责。
        std::unique_ptr<lqr14::Recorder> shadow;
        if (shadow_requested)
            shadow = std::make_unique<lqr14::Recorder>(required("--lqr14-shadow-bank"),
                                                       required("--lqr14-shadow-log"));
        // 未指定文件时也加载同一张联合表。R3 仅能旁路记录，不能接管输出。
        const bool record_joint = shadow && (normal14 || shadow->bank().joint());
        const auto& active_bank = record_joint ? shadow->bank().requireJoint() : lqr14::Bank::installed();
        lqr14::Bank::installedAir();
        std::cout << "LQR14 NORMAL ACTIVE C22 CRC32=4E4C78F6, AIR J1 CRC32=DB35614C, Park7-W0R50-N9 "
                     "speed max=3 window=4 step=0.10, brake gap=2.4, proportional=0.50-0.80 wait=0 rise=50 late=450-600, "
                     "LQR travel roll rate notch=9Hz Q=4.5 depth=0.60, reverse swing look=30ms gap=3, "
                     "LQR right up=CH5 mid=travel down=compensation, hold rise=200 bias release=0.20 position=5-5.5 "
                     "slow=4-5xLP2-1 pitchRate=0.20 alpha=0.04 pitch band=1.5-2 cap=0.045 wait=500 rise=500 "
                     "hold mean length=0.18-0.30m yaw gain=3-7 cap=0.18-0.58 "
                     "aligned damping=2.4-4.8/1000ms plus 0-2.8/200ms, initial dual support stable=250ms "
                     "straight rebound=0.25 cap=0.08rad rise=500ms, "
                     "LQR link loss requires DOWN, D2 allocation, no axial floor"
                  << std::endl;
        // 3. 接入设备并运行周期控制，退出后依次完成撤出和日志收尾。
#ifdef DIRECT_NATIVE_SOCKETCAN
        devices_config.paced_trial = true;
#endif
#ifdef DIRECT_NATIVE_SOCKETCAN
        std::unique_ptr<LiveDevices> owner;
        if (service_start) {
            owner = start_socketcan_service(devices_config, chassis_config, stop_requested, startup_note);
            if (!owner)
                return 0;
            startup_log.clear();
        } else {
            owner = std::make_unique<LiveDevices>(devices_config, chassis_config, &stop_requested);
            verify_socketcan_startup(*owner, chassis_config, stop_requested, devices_config.recovering_usb,
                                     managed_startup_recovery);
        }
        auto& devices = *owner;
        devices.monitor_runtime_can();
        if (managed_startup_recovery && ::unlink(devices_config.idle_usb_reset_marker.c_str()) < 0 && errno != ENOENT)
            throw std::system_error(errno, std::generic_category(), "Clear startup USB recovery attempt");
        if (managed_startup_recovery)
            devices.monitor_runtime_serial();
#else
        LiveDevices devices(devices_config, chassis_config, &stop_requested);
#endif
        RunSource source(devices, stop_requested, recorder);
        auto started = std::chrono::steady_clock::now();
        ControlLoop loop(chassis_config, active_bank);
        bool pause_pending = false;
        int64_t next_standby_ns = 0;
        ControlLogWindow window;
        const auto stats = loop.run(
            source,
            devices,
            stop_requested,
            &inference,
            [&](const ControlRecord& record) {
                const bool was_recording = recording.load(std::memory_order_relaxed);
                const bool active = window.update(record.control);
                if (active != was_recording) {
                    recording.store(active);
#ifdef DIRECT_NATIVE_SOCKETCAN
                    rejected.queue.set_recording(active);
#endif
                }
                if (active) {
                    pause_pending = false;
                    auto observed = record;
                    observed.receiver = devices.diagnostics();
                    recorder.enqueue(observed);
                }
                if (!active && (was_recording || pause_pending))
                    pause_pending = !recorder.pause();
                // 待机每两秒取样一次，由现有日志线程输出，不创建控制 CSV。
                if (!active && !pause_pending && record.feedback.now_ns >= next_standby_ns) {
                    next_standby_ns = record.feedback.now_ns + 2'000'000'000LL;
                    auto observed = record;
                    observed.receiver = devices.diagnostics();
                    recorder.standby(observed);
                }
                if (duration &&
                    std::chrono::steady_clock::now() - started >= std::chrono::milliseconds(duration))
                    stop_requested = true;
            },
            scheduling,
            shadow.get());
        // 控制循环先撤出电机输出，再等待可能较慢的推理线程结束。
        const bool serial_restart = devices.serial_restart_requested();
        bool verified_off = false;
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (serial_restart && !stop_requested.load())
            verified_off = devices.verify_serial_withdrawal(stats, chassis_config);
#endif
        devices.stop_receiver();
        inference.stop();
        recording.store(false);
        recorder.stop();
        if (shadow) {
            const auto s = shadow->finish();
            std::cout << (record_joint ? "LQR14 NORMAL CRC32=" : "LQR14 shadow CRC32=") << std::hex << s.bankId << std::dec
                      << " attempted=" << s.attempted << " written=" << s.written
                      << " dropped=" << s.dropped << " errors=" << s.writeErrors
                      << " segments=" << s.segments << " invalid=" << s.invalid
                      << " outside_grid=" << s.outsideGrid << " max_step_ns=" << s.maxStepNs << '\n';
        }
#ifdef DIRECT_NATIVE_SOCKETCAN
        power.reset();
        if (file)
            rejected.drain(1024);
#endif
        std::cout << "iterations=" << stats.iterations << " motor_frames=" << devices.received_motor_frames()
                  << " late=" << stats.late_cycles << " maximum_lateness_ns=" << stats.maximum_lateness_ns
                  << " log_dropped=" << recorder.dropped() << " log_errors=" << recorder.write_errors()
                  << " exit_zero=" << stats.exit_zero_accepted << "/" << stats.exit_zero_attempts
                  << " exit_disable=" << stats.exit_disable_accepted << "/" << stats.exit_disable_attempts
                  << '\n';
        const bool lost = devices.usb_session_lost();
        const bool control_ok =
            !lost && !devices.failed() && !loop.output_fault_latched() && !recorder.write_errors();
        if (file)
            file->finish();
        const char* reason = control_ok ? "control_run_finished" : "control_or_recording_fault";
        if (serial_restart)
            reason = "dual_serial_recovery";
        if (lost)
            reason = "can_usb_session_lost";
        const bool complete = !session || session->finish(recorder.stats(), control_ok && !serial_restart, reason);
        if (serial_restart && !lost) {
            const auto diag = devices.diagnostics();
            const bool retry = control_ok && verified_off && !stats.record_errors && !stop_requested.load();
            std::cerr << "D16 dual_serial_recovery imu_reopens=" << diag.imu_reopen_attempts
                      << " rc_reopens=" << diag.remote_reopen_attempts << " disabled_confirmed=" << verified_off
                      << " restart=" << retry << '\n';
            return retry ? 75 : 1;
        }
        if (lost) {
            std::cerr << "can_usb_session_lost: transport retired; withdrawal delivery not confirmed\n";
#ifndef DIRECT_NATIVE_SOCKETCAN
            if (auto_usb && !duration && !stop_requested.load() && !recorder.write_errors() &&
                !stats.record_errors)
                return 75;
#endif
        }
        return control_ok && complete ? 0 : 1;
#ifdef DIRECT_NATIVE_SOCKETCAN
    } catch (const SocketCanStartupRetry& error) {
        if (stop_requested.load())
            return 0;
        std::cerr << error.what() << '\n';
        if (managed_startup_recovery) {
            std::cerr << "D16 startup recovery: retry through systemd after releasing devices\n";
            return 75;
        }
        return 1;
#endif
    } catch (const std::exception& error) {
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (!startup_log.empty())
            startup_note(std::string("fatal: ") + error.what());
#endif
        std::cerr << error.what() << '\n';
        return 1;
    }
}

int main(int argc, char** argv) {
    const int result = run_entry(argc, argv);
    if (LiveDevices::requires_process_exit()) {
        // 此时局部对象已收尾。不能再让失效 SDK 的后台线程与静态析构交叉。
        std::cout.flush();
        std::cerr.flush();
        std::_Exit(result == 75 && stop_requested.load() ? 1 : result);
    }
    return result;
}
