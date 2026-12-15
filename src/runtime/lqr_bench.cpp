// 限时 LQR 台架的状态检查、周期执行与撤出。
#include "lqr_bench.hpp"
#include "feedback_deadlines.hpp"
#include <algorithm>
#include <stdexcept>

namespace direct::control {
Status lqr_bench_health(const FeedbackFrame& f, const ChassisConfig& cfg, int64_t now, bool active) {
    if (f.transport_fault)
        return Status::TransportFault;
    if (f.imu_sensor_counter_fault || !f.imu_valid ||
        !source_fresh(now, f.imu_received_ns, cfg.serial_timeout_ns))
        return Status::ImuTimeout;
    if (f.hip_fault_confirmed)
        return Status::MotorFault;
    for (unsigned i = 4; i < 6; ++i)
        if (!source_fresh(now, f.motor_received_ns[i], cfg.dji_timeout_ns))
            return Status::DjiTimeout;
    if (active) {
        for (unsigned i = 0; i < 4; ++i)
            if (!source_fresh(now, f.motor_received_ns[i], cfg.active_dm_timeout_ns))
                return Status::DmTimeout;
        if (!f.hips_enabled)
            return Status::EnableLost;
        if (!f.motors_valid)
            return Status::InvalidFeedback;
    }
    return Status::Running;
}

LqrBenchResult run_lqr_bench(LqrBenchIo& io,
                             const ChassisConfig& cfg,
                             float length,
                             int64_t duration,
                             const std::atomic<bool>& stop,
                             const LqrBenchProgramConfig* program) {
    // 1. 核对目标和授权时长，观察启动反馈。
    if (!std::isfinite(length) || length < cfg.min_leg_length || length > cfg.max_leg_length ||
        duration <= 0 || duration > 300000000000LL)
        throw std::invalid_argument("Invalid finite LQR bench target/duration");
    if (program) {
        validate_lqr_bench_program(*program, cfg, length);
        if (duration != 300000000000LL)
            throw std::invalid_argument("Motion program requires exactly 300 seconds");
    }
    LqrBenchResult result;
    MotorOutput output(cfg);
    FeedbackEstimator estimator(cfg);
    BoardController controller(cfg);
    FeedbackFrame frame;
    const auto startup = io.now() + 1000000000;
    while (io.now() < startup) {
        frame = io.poll();
        if (stop.load() || frame.transport_fault || frame.hip_fault_confirmed) {
            result.reason = stop.load()             ? Status::Stopped
                            : frame.transport_fault ? Status::TransportFault
                                                    : Status::MotorFault;
            return result;
        }
        io.wait_until(io.now() + 1000000);
    }
    frame = io.poll();
    result.reason = lqr_bench_health(frame, cfg, io.now(), false);
    if (result.reason != Status::Running)
        return result;
    if (!estimator.update(frame).imu.valid) {
        result.reason = Status::InvalidFeedback;
        return result;
    }
    if (stop.load()) {
        result.reason = Status::Stopped;
        return result;
    }
    const auto epoch = io.now();
    const ManualBenchPermit permit{epoch, epoch + duration};
    io.deadline(permit.end_ns);

    // 2. 准备统一撤出，发送使能并等待新鲜反馈确认。
    struct Cleanup {
        LqrBenchIo& io;
        MotorOutput& output;
        LqrBenchResult& result;
        FeedbackFrame& frame;
        int64_t confirm_window;
        bool active = false;

        void run() noexcept {
            if (!active)
                return;
            TickResult off;
            off.disable_requested = true;
            for (unsigned i = 0; i < 3; ++i) {
                off.now_ns = io.now();
                off.status = result.reason;
                const auto r = output.apply(off, io);
                result.zeros += r.zero_accepted;
                result.disables += r.disable_accepted;
                io.record(frame, off, r);
                io.wait_until(io.now() + 10000000);
            }
            active = false;
            const auto until = io.now() + confirm_window;
            while (io.now() < until) {
                try {
                    io.poll();
                    if (io.disabled_confirmed()) {
                        result.disabled = true;
                        break;
                    }
                } catch (...) {
                    break;
                }
                io.wait_until(io.now() + 1000000);
            }
        }

        ~Cleanup() {
            run();
        }
    } cleanup{io, output, result, frame, cfg.active_dm_timeout_ns};

    cleanup.active = true;
    TickResult arm;
    arm.enable_requested = true;
    const auto sent = output.apply(arm, io, &stop);
    result.enables = sent.enable_accepted;
    if (sent.interrupted || sent.fault_latched) {
        result.reason = sent.interrupted ? Status::Stopped : sent.fault_status;
        cleanup.run();
        return result;
    }
    while (permit.valid_at(io.now())) {
        frame = io.poll();
        result.reason = stop.load() ? Status::Stopped : lqr_bench_health(frame, cfg, io.now(), false);
        if (result.reason != Status::Running)
            break;
        bool enabled = frame.hips_enabled && frame.motors_valid;
        for (unsigned i = 0; i < 4; ++i)
            enabled &= frame.motor_received_ns[i] >= permit.begin_ns &&
                       source_fresh(io.now(), frame.motor_received_ns[i], cfg.active_dm_timeout_ns);
        if (enabled) {
            result.confirmed = true;
            break;
        }
        io.wait_until(io.now() + 1000000);
    }
    if (!result.confirmed) {
        if (result.reason == Status::Running)
            result.reason = Status::EnableLost;
        cleanup.run();
        return result;
    }
    // 3. 在固定授权期限内运行 LQR，逐拍检查、发送并记录。
    ControlRequest request;
    request.mode = Mode::Lqr;
    request.operator_enabled = request.output_permitted = true;
    request.leg_length = length;
    result.reason = Status::Idle;
    auto next = io.now();
    int64_t previous = -1;
    while (permit.valid_at(io.now())) {
        const auto cycle_begin = io.now();
        frame = io.poll();
        frame.now_ns = io.now();
        result.reason = stop.load() ? Status::Stopped : lqr_bench_health(frame, cfg, frame.now_ns, true);
        if (result.reason != Status::Running)
            break;
        if (previous >= frame.now_ns) {
            result.reason = Status::TimeDiscontinuity;
            break;
        }
        previous = frame.now_ns;
        if (!permit.valid_at(frame.now_ns)) {
            result.reason = Status::Idle;
            break;
        }
        const auto& state = estimator.update(frame);
        if (!state.valid) {
            result.reason = Status::InvalidFeedback;
            break;
        }
        LqrBenchSetpoint target;
        if (program) {
            target = lqr_bench_setpoint(frame.now_ns - permit.begin_ns,
                                        cfg,
                                        *program,
                                        length,
                                        controller.diagnostics().route == BoardRoute::Normal);
            request.velocity = target.velocity;
            request.yaw_rate = target.yaw_rate;
            if (target.height_command)
                request.leg_length = target.length;
        }
        TickResult tick;
        tick.now_ns = frame.now_ns;
        tick.mode = Mode::Lqr;
        tick.dispatch = true;
        tick.command = request;
        tick.scenario_phase = uint32_t(target.phase);
        tick.candidate = controller.step_manual_bench(frame, state, request, permit);
        tick.process = controller.diagnostics();
        tick.permit = tick.candidate.valid;
        tick.status = tick.permit ? Status::Running : Status::WaitingObservation;
        if (!tick.candidate.valid && !controller.waiting()) {
            result.reason = Status::CalculationFailed;
            break;
        }
        if (auto reset = controller.take_length_reset())
            request.leg_length = *reset;
        const auto output_begin = io.now();
        const auto applied = output.apply(tick, io, &stop);
        const auto output_end = io.now();
        controller.submission(applied);
        const bool expected_expiry = applied.fault_latched && applied.fault_status == Status::Stopped &&
                                     !stop.load() && !permit.valid_at(io.now());
        if (expected_expiry) {
            tick.status = Status::Idle;
            result.deadline_guard_triggered = true;
        }
        ControlRecord::Timing timing;
        timing.valid = true;
        timing.input_begin_ns = cycle_begin;
        timing.input_end_ns = frame.now_ns;
        timing.compute_begin_ns = frame.now_ns;
        timing.compute_end_ns = output_begin;
        timing.output_begin_ns = output_begin;
        timing.output_end_ns = output_end;
        if (!io.record_timed(frame, tick, applied, timing)) {
            result.reason = Status::TransportFault;
            break;
        }
        if (expected_expiry) {
            result.reason = Status::Idle;
            break;
        }
        if (applied.interrupted || applied.fault_latched) {
            result.reason = applied.interrupted ? Status::Stopped : applied.fault_status;
            break;
        }
        ++result.updates;
        if (applied.applied.valid) {
            ++result.valid_updates;
            if (tick.process.route == BoardRoute::Normal)
                ++result.normal_updates;
        }
        result.reason = Status::Idle;
        next += 1000000;
        const auto finish = io.now();
        result.maximum_cycle_ns = std::max(result.maximum_cycle_ns, finish - cycle_begin);
        if (next < finish) {
            ++result.late_cycles;
            result.maximum_lateness_ns = std::max(result.maximum_lateness_ns, finish - next);
            next = finish + 1000000;
        }
        io.wait_until(next);
    }
    // 4. 结束时归零、失能，并收集失能确认。
    cleanup.run();
    return result;
}
}
