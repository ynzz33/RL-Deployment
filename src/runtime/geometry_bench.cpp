// 限时几何台架的使能、目标过渡、记录与撤出。
#include "geometry_bench.hpp"
#include "feedback_deadlines.hpp"
#include <stdexcept>

namespace direct::control {
GeometryBenchResult run_geometry_bench(GeometryBenchIo& io,
                                       const ChassisConfig& cfg,
                                       float length,
                                       float angle,
                                       int64_t ramp,
                                       int64_t hold,
                                       const std::atomic<bool>& stop) {
    return run_geometry_sequence(io, cfg, {{length, angle}}, ramp, hold, stop);
}

GeometryBenchResult run_geometry_sequence(GeometryBenchIo& io,
                                          const ChassisConfig& cfg,
                                          const std::vector<GeometryTarget>& targets,
                                          int64_t ramp,
                                          int64_t hold,
                                          const std::atomic<bool>& stop) {
    // 1. 核对目标序列与时长，观察启动反馈。
    if (targets.empty() || targets.size() > 4 || ramp <= 0 || hold <= 0 || ramp > 30000000000LL ||
        hold > 30000000000LL)
        throw std::invalid_argument("Invalid geometry sequence");
    for (const auto& target : targets) {
        const float length = target.length, angle = target.angle;
        if (!std::isfinite(length) || !std::isfinite(angle) || length < cfg.geometry_pd.target_length_min ||
            length > cfg.geometry_pd.target_length_max || !cfg.geometry_pd.contains_angle(angle))
            throw std::invalid_argument("Invalid geometric bench target or duration");
    }
    const auto length = targets.front().length, angle = targets.front().angle;
    GeometryBenchResult result;
    MotorOutput output(cfg);
    LegGeometryController controller(cfg);
    auto health = [&](const FeedbackFrame& f, bool active) {
        if (stop.load())
            return Status::Stopped;
        if (f.transport_fault)
            return Status::TransportFault;
        if (f.hip_fault_confirmed)
            return Status::MotorFault;
        for (unsigned i = 4; i < 6; ++i)
            if (!source_fresh(io.now(), f.motor_received_ns[i], cfg.dji_timeout_ns))
                return Status::DjiTimeout;
        if (active) {
            for (unsigned i = 0; i < 4; ++i)
                if (!source_fresh(io.now(), f.motor_received_ns[i], cfg.active_dm_timeout_ns))
                    return Status::DmTimeout;
            if (!f.hips_enabled)
                return Status::EnableLost;
            if (!f.motors_valid)
                return Status::InvalidFeedback;
        }
        return Status::Running;
    };
    const auto startup = io.now() + 1000000000;
    FeedbackFrame frame;
    while (io.now() < startup) {
        frame = io.poll();
        if (stop.load() || frame.transport_fault || frame.hip_fault_confirmed) {
            result.reason = health(frame, false);
            return result;
        }
        io.wait_until(io.now() + 1000000);
    }
    frame = io.poll();
    result.reason = health(frame, false);
    if (result.reason != Status::Running)
        return result;

    // 2. 准备撤出，发送使能并等待反馈确认。
    struct Cleanup {
        GeometryBenchIo& io;
        MotorOutput& output;
        GeometryBenchResult& result;
        bool active = false;

        void run() noexcept {
            if (!active)
                return;
            TickResult off;
            off.disable_requested = true;
            for (unsigned i = 0; i < 3; ++i) {
                auto record = output.apply(off, io);
                result.zeros += record.zero_accepted;
                result.disables += record.disable_accepted;
                io.wait_until(io.now() + 10000000);
            }
            active = false;
        }

        ~Cleanup() {
            run();
        }
    } cleanup{io, output, result};

    cleanup.active = true;
    const auto epoch = io.now();
    io.deadline(epoch + ramp + hold);
    TickResult arm;
    arm.enable_requested = true;
    auto armed = output.apply(arm, io, &stop);
    result.enables = armed.enable_accepted;
    if (armed.fault_latched || armed.interrupted) {
        result.reason = armed.interrupted ? Status::Stopped : armed.fault_status;
        cleanup.run();
        return result;
    }
    const auto enable_window = epoch + ramp + hold; // 限制台架启动等待，不作为投入后的 DM 看门狗。
    while (io.now() < enable_window) {
        frame = io.poll();
        result.reason = health(frame, false);
        if (result.reason != Status::Running)
            break;
        bool fresh = frame.hips_enabled && frame.motors_valid;
        for (unsigned i = 0; i < 4; ++i)
            fresh &= frame.motor_received_ns[i] >= epoch &&
                     source_fresh(io.now(), frame.motor_received_ns[i], cfg.active_dm_timeout_ns);
        if (fresh) {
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
    // 3. 从实测几何起步，逐段过渡、保持并记录输出。
    if (!controller.start(frame, length, angle, ramp)) {
        result.reason = Status::CalculationFailed;
        cleanup.run();
        return result;
    }
    result.reason = Status::Idle;
    const auto end = io.now() + int64_t(targets.size()) * (ramp + hold);
    io.deadline(end);
    auto next = io.now();
    unsigned segment = 0;
    auto segment_end = io.now() + ramp + hold;
    while (io.now() < end) {
        frame = io.poll();
        const auto status = health(frame, true);
        if (status != Status::Running) {
            result.reason = status;
            break;
        }
        if (io.now() >= end)
            break;
        if (io.now() >= segment_end && segment + 1 < targets.size()) {
            ++segment;
            segment_end += ramp + hold;
            if (!controller.retarget(frame, targets[segment].length, targets[segment].angle, ramp)) {
                result.reason = Status::CalculationFailed;
                break;
            }
        }
        const auto geometry = controller.step(frame);
        if (!geometry.torque.valid) {
            result.reason = Status::CalculationFailed;
            break;
        }
        TickResult tick;
        tick.dispatch = tick.permit = true;
        tick.candidate = geometry.torque;
        const auto sent = output.apply(tick, io, &stop);
        if (!io.record(geometry, sent.fault_latched ? sent.fault_status : Status::Running)) {
            result.reason = Status::TransportFault;
            break;
        }
        if (sent.fault_latched || sent.interrupted) {
            result.reason = sent.interrupted ? Status::Stopped : sent.fault_status;
            break;
        }
        ++result.updates;
        next += 1000000;
        if (next < io.now())
            next = io.now() + 1000000;
        io.wait_until(next);
    }
    // 4. 统一归零、失能，并等待失能反馈。
    cleanup.run();
    const auto until = io.now() + cfg.active_dm_timeout_ns;
    while (io.now() < until) {
        io.poll();
        if (io.disabled_confirmed()) {
            result.disabled = true;
            break;
        }
        io.wait_until(io.now() + 1000000);
    }
    return result;
}
}
