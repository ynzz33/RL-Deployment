// 使用脚本传感器输入验证台架流程，不操作实机或证明控制效果。
#include "runtime/lqr_bench.hpp"
#include "runtime/chassis_control.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "control/portable_board/gas_spring.hpp"
#include "control/portable_board/gravity_comp.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace direct::control;

namespace {
void check(bool x, const char* m) {
    if (!x)
        throw std::runtime_error(m);
}

FeedbackFrame feedback(int64_t now, bool enabled) {
    FeedbackFrame f;
    f.now_ns = f.imu_received_ns = now;
    f.motor_received_ns.fill(now);
    f.imu_valid = true;
    f.motors_valid = f.hips_enabled = enabled;
    f.imu.quaternion = {1, 0, 0, 0};
    f.imu.acc_g = {0, 0, 1};
    const float length = 0.23f, centre = pi / 2,
                spread = std::acos((length * length + 0.21f * 0.21f - 0.25f * 0.25f) / (2 * length * 0.21f));
    for (unsigned side = 0; side < 2; ++side) {
        const unsigned i = 2 * side;
        f.hip_position[i] = centre + spread - pi;
        f.hip_position[i + 1] = centre - spread;
        const auto leg = solve_leg(f.hip_position[i] + pi, f.hip_position[i + 1], 0, 0, 0.21f, 0.25f);
        gravity_leg_result_t g{};
        Gravity_Comp_Compute(machine->compensation.gravity, length, 0, &g);
        const auto torque = leg.torques(100 - 0.65f * 9.81f - Gas_Spring_Force(length), g.torque);
        for (unsigned j = 0; j < 2; ++j) {
            f.hip_torque[i + j] = torque[j];
            f.hip_status[i + j] = uint8_t(enabled);
        }
    }
    return f;
}

struct Io : LqrBenchIo {
    int64_t time = 1000000000, end = 0;
    unsigned enabled = 0, disabled = 0, records = 0;
    int stale = -1, fail_at = -1, stop_at = -1;
    bool foreign = false, ack = true, record_fail = false, control_started = false,
         expire_during_send = false;
    std::atomic<bool> stop{false};
    Status rejected = Status::TransportFault;

    struct Sent {
        MotorFrame frame;
        bool stopped;
    };

    std::vector<Sent> tx;

    FeedbackFrame poll() override {
        auto f = feedback(time, ack && enabled == 15 && disabled == 0);
        if (!ack)
            for (unsigned i = 0; i < 4; ++i)
                f.motor_received_ns[i] = -1;
        if (stale >= 0 && control_started && disabled == 0) {
            if (stale == 6)
                f.imu_received_ns = time - 200000001;
            else
                f.motor_received_ns[unsigned(stale)] = time - 200000001;
        }
        f.transport_fault = foreign;
        return f;
    }

    int64_t now() const noexcept override {
        return time;
    }

    void wait_until(int64_t n) noexcept override {
        time = n;
    }

    void deadline(int64_t n) noexcept override {
        end = n;
    }

    bool record(const FeedbackFrame& f, const TickResult& t, const OutputRecord&) noexcept override {
        if (f.remote_valid)
            std::terminate();
        if (t.mode == Mode::Lqr)
            control_started = true;
        ++records;
        return !record_fail;
    }

    bool disabled_confirmed() const noexcept override {
        return disabled == 15;
    }

    Status failure_status() const noexcept override {
        return rejected;
    }

    bool send(const MotorFrame& f) noexcept override {
        const bool withdraw = withdrawal_frame(f);
        if (!withdraw && (stop.load() || time >= end)) {
            rejected = Status::Stopped;
            return false;
        }
        const int n = int(tx.size());
        tx.push_back({f, stop.load()});
        if (n == stop_at)
            stop = true;
        for (unsigned i = 0; i < 4; ++i)
            if (f.bus == BusRole::Hips && f.id == direct::ChassisCalibration::hip_control_id[i]) {
                if (dm_state_frame(f, 0xfc))
                    enabled |= 1u << i;
                if (dm_state_frame(f, 0xfd))
                    disabled |= 1u << i;
            }
        if (expire_during_send && control_started && !withdraw) {
            time = end + 1;
            expire_during_send = false;
        }
        return n != fail_at;
    }
};
}

int main() {
    try {
        {
            ChassisConfig cfg;
            LqrBenchProgramConfig program;
            validate_lqr_bench_program(program, cfg, 0.23f);
            int64_t vx_begin = -1, yaw_begin = -1, longest = 0;
            float low = 1, high = 0;
            for (int64_t n = 0; n <= 300000; ++n) {
                const auto t = n * 1000000;
                const auto target = lqr_bench_setpoint(t, cfg, program, 0.23f, true);
                check(std::abs(target.velocity) <= 0.250001f && std::abs(target.yaw_rate) <= 0.250001f,
                      "motion target exceeded 0.25");
                check(target.velocity == 0 || target.yaw_rate == 0, "linear and yaw commands overlapped");
                if (target.height_command) {
                    check(target.length >= 0.159999f && target.length <= 0.280001f,
                          "height escaped allowed range");
                    low = std::min(low, target.length);
                    high = std::max(high, target.length);
                }
                if (target.velocity != 0) {
                    if (vx_begin < 0)
                        vx_begin = t;
                } else if (vx_begin >= 0) {
                    longest = std::max(longest, t - vx_begin);
                    vx_begin = -1;
                }
                if (target.yaw_rate != 0) {
                    if (yaw_begin < 0)
                        yaw_begin = t;
                } else if (yaw_begin >= 0) {
                    longest = std::max(longest, t - yaw_begin);
                    yaw_begin = -1;
                }
            }
            check(longest <= 3000000000LL && low <= 0.160001f && high >= 0.279999f,
                  "motion duration/range coverage");
            check(std::abs(lqr_bench_setpoint(120500000000LL, cfg, program, 0.23f, true).velocity - 0.25f) <
                      1e-6f,
                  "forward pulse peak");
            const auto denied = lqr_bench_setpoint(120500000000LL, cfg, program, 0.23f, false);
            check(denied.velocity == 0 && denied.yaw_rate == 0 && !denied.height_command,
                  "motion continued outside NORMAL");
            program.pulse_ns = 3000000001LL;
            bool rejected = false;
            try {
                validate_lqr_bench_program(program, cfg, 0.23f);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            check(rejected, "pulse longer than 3 seconds accepted");
        }
        {
            Io io;
            io.stop_at = 0;
            auto r = run_lqr_bench(io, {}, 0.23f, 300000000000LL, io.stop);
            check(r.reason == Status::Stopped && r.valid_updates == 0, "300-second lease or stop priority");
        }
        {
            Io io;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == Status::Idle && r.confirmed && r.disabled && r.valid_updates > 0 &&
                      r.normal_updates > 0,
                  "finite manual LQR did not enter normal and withdraw");
            check(r.disables == 12 && r.zeros == 15 && r.updates <= 150, "bounded lease/withdrawal counts");
        }
        for (unsigned source = 0; source < 7; ++source) {
            Io io;
            io.stale = int(source);
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == (source == 6  ? Status::ImuTimeout
                               : source < 4 ? Status::DmTimeout
                                            : Status::DjiTimeout) &&
                      r.valid_updates == 0 && r.disables == 12 && r.disabled,
                  "per-device 200ms fault did not withdraw");
        }
        {
            Io io;
            io.foreign = true;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(io.tx.empty() && !r.confirmed, "startup foreign controller sent enables");
        }
        {
            Io io;
            io.ack = false;
            auto r = run_lqr_bench(io, {}, 0.23f, 10000000, io.stop);
            check(!r.confirmed && r.valid_updates == 0 && r.disables == 12,
                  "no enable confirmation allowed LQR");
        }
        {
            Io io;
            io.fail_at = 4;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == Status::TransportFault && r.disables == 12 && r.disabled,
                  "send failure did not withdraw");
        }
        {
            Io io;
            io.stop_at = 10;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == Status::Stopped && r.disables == 12, "stop did not withdraw");
            for (const auto& s : io.tx)
                check(!s.stopped || withdrawal_frame(s.frame), "non-withdrawal after stop");
        }
        {
            Io io;
            io.record_fail = true;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == Status::TransportFault && r.disables == 12, "record failure did not withdraw");
        }
        {
            Io io;
            io.expire_during_send = true;
            auto r = run_lqr_bench(io, {}, 0.23f, 150000000, io.stop);
            check(r.reason == Status::Idle && r.disables == 12 && r.disabled,
                  "deadline during send was not a normal safe expiry");
        }
        {
            ChassisControl formal;
            auto f = feedback(1000000000, true);
            ControlRequest r;
            r.mode = Mode::Lqr;
            r.operator_enabled = r.output_permitted = true;
            r.leg_length = 0.23f;
            const auto out = formal.tick(f, r);
            check(out.status == Status::RemoteTimeout && !out.permit && !out.candidate.valid,
                  "formal entry RC gate was bypassed");
            BoardController controller({});
            FeedbackEstimator estimator;
            ManualBenchPermit expired{0, 1};
            check(!controller.step_manual_bench(f, estimator.update(f), r, expired).valid,
                  "expired manual authorization allowed output");
        }
        std::cout
            << "PASS finite manual LQR, real-source deadlines, enable confirmation, stop/send/log withdrawal, no fake RC, formal gate retained\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
