// 单拍控制调度：安全检查、模式切换和 LQR/RL 输出。
#include "chassis_control.hpp"
#include "control/math.hpp"
#include <stdexcept>

namespace direct::control {
ChassisControl::ChassisControl(const ChassisConfig& config)
    : config_(config), estimator_(config), lqr_(config), rl_(config), jump_switch_(config.rl.jump_policy),
      safety_(config) {
    if (config.upper_length <= 0 || config.lower_length <= 0 || config.wheel_reduction <= 0 ||
        config.min_leg_length <= 0 || config.max_leg_length < config.min_leg_length ||
        config.rl.action_timeout_ns <= 0 || config.imu_timeout_ns <= 0 || config.remote_timeout_ns <= 0 ||
        config.active_dm_timeout_ns <= 0 || config.dji_timeout_ns <= 0 || config.rl.ready_timeout_ns <= 0 ||
        config.rl.terminal_timeout_ns <= 0 || !std::isfinite(config.rl.jump_policy.output_scale) ||
        config.rl.jump_policy.output_scale <= 0 || config.rl.jump_policy.output_scale > 1)
        throw std::invalid_argument("Invalid chassis geometry or timing configuration");
    reset();
}

void ChassisControl::clear_session() {
    ++generation_;
    tick_ = 0;
    fallen_since_ns_ = ready_lost_ns_ = -1;
    active_ = Mode::Idle;
    lqr_.reset();
    rl_.reset();
    held_ = {};
    action_ = {};
    action_profile_ = PolicyProfile::Walk;
    pending_ = action_ready_ = action_unused_ = rl_failed_ = false;
    jump_switch_ = JumpPolicySwitch(config_.rl.jump_policy);
}

void ChassisControl::reset() {
    clear_session();
    estimator_.reset();
    last_ns_ = -1;
    safety_.restart_session();
}

void ChassisControl::notify_transport_fault() {
    safety_.trip(Status::TransportFault);
    clear_session();
}

void ChassisControl::notify_output_failure(Status reason) {
    if (reason == Status::Running || reason == Status::Idle)
        reason = Status::TransportFault;
    safety_.trip(reason);
    clear_session();
}

void ChassisControl::notify_stop() {
    safety_.trip(Status::Stopped);
    clear_session();
}

bool ChassisControl::accept_policy(const PolicyResult& result, int64_t now) {
    const auto& input = result.input;
    if (active_ != Mode::Rl || !pending_ || input.generation != generation_ ||
        input.sequence != pending_input_.sequence || input.requested_ns != pending_input_.requested_ns ||
        input.profile != pending_input_.profile || now < input.requested_ns ||
        now - input.requested_ns >= config_.rl.action_timeout_ns)
        return false;
    pending_ = false;
    if (!result.valid || !finite(result.action)) {
        // 推理失败不发布动作，撤销已持有候选，再按独立的持续不可用期限处理。
        action_ready_ = action_unused_ = false;
        held_ = {};
        if (ready_lost_ns_ < 0)
            ready_lost_ns_ = now;
        return false;
    }
    for (unsigned i = 0; i < action_size; ++i)
        action_[i] = clip(result.action[i], config_.rl.action_clip);
    action_ns_ = input.requested_ns;
    action_profile_ = input.profile;
    action_ready_ = action_unused_ = true;
    ready_lost_ns_ = -1;
    return true;
}

void ChassisControl::run_rl(const FeedbackFrame& in,
                            const EstimatedFeedback& state,
                            const ControlRequest& request,
                            TickResult& out) {
    // 1. 检查终止姿态和推理时序，按 PD 节拍采样反馈。
    if (state.imu.gravity[2] > config_.rl.terminal_gravity_z) {
        if (fallen_since_ns_ < 0)
            fallen_since_ns_ = in.now_ns;
        rl_failed_ |= in.now_ns - fallen_since_ns_ >= config_.rl.terminal_timeout_ns;
    } else
        fallen_since_ns_ = -1;
    if (rl_failed_) {
        held_ = {};
        pending_ = action_ready_ = false;
        out.dispatch = true;
        out.status = Status::RlFailed;
        return;
    }
    const bool pd_due = tick_ % ChassisConfig::rl_divisor == 0;
    const bool policy_due = tick_ % ChassisConfig::policy_divisor == 0;
    if (pending_ && in.now_ns - pending_input_.requested_ns >= config_.rl.action_timeout_ns)
        pending_ = false;
    if (pd_due && !rl_.sample(in, state)) {
        held_ = {};
        out.dispatch = true;
        out.status = Status::CalculationFailed;
        return;
    }
    // 2. 构建观测，选择行走/跳跃策略并发布异步推理请求。
    if (policy_due && !pending_ && (!rl_.warmup_started() || rl_.warmed())) {
        const bool warmup = !rl_.warmup_started();
        if (!rl_.build(request, pending_input_)) {
            held_ = {};
            out.dispatch = true;
            out.status = Status::CalculationFailed;
            return;
        }
        const auto& process = lqr_.diagnostics();
        const float force = 0.5f * (process.support_force[0] + process.support_force[1]);
        const uint32_t flags = (request.jump_policy_standby ? 1u : 0u) | (request.jump ? 2u : 0u) |
                               (process.air_valid ? 4u : 0u);
        const bool jumping =
            jump_switch_.update(flags, uint32_t(generation_), uint64_t(in.now_ns / 1000), force);
        JumpPolicyInput flat{};
        std::copy(pending_input_.observation.begin(), pending_input_.observation.end(), flat.begin());
        std::copy(
            pending_input_.history.begin(), pending_input_.history.end(), flat.begin() + observation_size);
        const auto jump_input = jump_switch_.input(flat);
        pending_input_.profile = jumping ? PolicyProfile::Jump : PolicyProfile::Walk;
        if (jump_switch_.phase == JumpPolicySwitch::Fault || (jumping && !config_.rl.jump_model_available)) {
            out.status =
                jump_switch_.phase == JumpPolicySwitch::Fault ? Status::RlFailed : Status::PolicyUnavailable;
            held_ = {};
            out.dispatch = true;
            return;
        }
        if (jumping) {
            std::copy_n(jump_input.begin(), observation_size, pending_input_.observation.begin());
            std::copy_n(jump_input.begin() + observation_size, history_size, pending_input_.history.begin());
        }
        if (warmup) {
            action_ = {};
            rl_.action_adopted(action_);
            action_ns_ = in.now_ns;
            action_ready_ = true;
        } else {
            pending_input_.generation = generation_;
            pending_input_.sequence = ++sequence_;
            pending_input_.requested_ns = in.now_ns;
            pending_ = out.policy_requested = true;
            out.policy = pending_input_;
        }
    }
    // 3. 检查动作就绪与有效期，再按 PD 节拍计算并保持力矩。
    if (!action_ready_) {
        if (ready_lost_ns_ < 0)
            ready_lost_ns_ = in.now_ns;
        out.dispatch = true;
        held_ = {};
        out.permit = false;
        out.status = in.now_ns - ready_lost_ns_ >= config_.rl.ready_timeout_ns ? Status::PolicyTimeout
                                                                               : Status::WaitingPolicy;
        return;
    }
    ready_lost_ns_ = -1;
    if (in.now_ns - action_ns_ >= config_.rl.action_timeout_ns) {
        out.dispatch = pd_due || held_.valid;
        held_ = {};
        out.status = Status::PolicyTimeout;
        return;
    }
    if (pd_due) {
        held_ = rl_.torque(action_, action_profile_);
        if (!held_.valid)
            out.status = Status::CalculationFailed;
        else if (action_unused_) {
            rl_.action_adopted(action_);
            action_unused_ = false;
        }
        out.dispatch = true;
    }
    out.candidate = held_;
    out.policy_profile = action_profile_;
}

TickResult ChassisControl::tick(const FeedbackFrame& in, const ControlRequest& request) {
    // 1. 记录本拍请求，更新反馈估计和过程观测。
    TickResult out{};
    out.now_ns = in.now_ns;
    out.mode = request.mode;
    out.command = request;
    const bool had_output = held_.valid;
    const bool time_ok = in.now_ns >= 0 && (last_ns_ < 0 || in.now_ns > last_ns_);
    last_ns_ = in.now_ns;
    const auto& state = estimator_.update(in);
    // 观测随当前输入健康状态推进；故障锁存仍独立禁止出力，直到显式重新投入。
    lqr_.observe(in, state, request, time_ok && request.output_permitted);
    out.process = lqr_.diagnostics();
    // 2. 检查时间、操作目标及安全许可。
    const bool request_ok = std::isfinite(request.velocity) && std::isfinite(request.yaw_rate) &&
                            std::isfinite(request.leg_length) &&
                            request.leg_length >= config_.min_leg_length &&
                            request.leg_length <= config_.max_leg_length &&
                            (request.mode == Mode::Idle || request.mode == Mode::Lqr ||
                             request.mode == Mode::Rl || request.mode == Mode::Compensation);
    Status failure = Status::Running;
    if (!time_ok)
        failure = Status::TimeDiscontinuity;
    else if (!request_ok)
        failure = Status::InvalidRequest;
    else if (request.mode == Mode::Lqr && request.operator_enabled && request.output_permitted &&
             !request.normal_balance && !config_.ground_recovery)
        failure = Status::PostureRequired;
    SafetyDecision safety{};
    if (failure != Status::Running) {
        safety_.trip(failure, in.now_ns);
        safety = safety_.decision();
    } else
        safety = safety_.evaluate(in, request, state.imu.valid);
    if (safety.permit && (!state.motor_valid || (request.mode != Mode::Rl && !state.valid))) {
        safety_.trip(Status::InvalidFeedback);
        safety = safety_.decision();
    }
    if (!safety.permit) {
        if (active_ != Mode::Idle)
            clear_session();
        // 单独使能时沿用 H7 的零力矩轮询，让 DM 继续反馈。
        out.dispatch = had_output || safety.withdraw || safety.status == Status::ArmedNoTorque;
        out.disable_requested = safety.withdraw;
        out.enable_requested = safety.enable_requested;
        out.status = safety.status;
        out.fault_latched = safety.fault_latched;
        out.generation = generation_;
        return out;
    }
    // 3. 处理模式切换，计算 LQR、RL 或独立补偿的候选输出。
    if (active_ != request.mode) {
        clear_session();
        active_ = request.mode;
    }
    out.tick = tick_;
    out.generation = generation_;
    out.status = Status::Running;
    out.permit = true;
    if (request.mode == Mode::Lqr || request.mode == Mode::Compensation) {
        held_ = lqr_.step(in, state, request);
        out.process = lqr_.diagnostics();
        out.leg_length_reset = lqr_.take_length_reset();
        out.candidate = held_;
        out.dispatch = true;
        if (!held_.valid) {
            out.status = lqr_.waiting() ? Status::WaitingObservation : Status::CalculationFailed;
            if (lqr_.waiting())
                out.permit = false;
        }
    } else
        run_rl(in, state, request, out);
    // 4. 计算或策略失败时锁存故障并撤销本拍动作。
    if (out.status == Status::CalculationFailed || out.status == Status::RlFailed ||
        out.status == Status::PolicyTimeout || out.status == Status::PolicyUnavailable) {
        safety_.trip(out.status);
        const auto fault = safety_.decision();
        clear_session();
        out.candidate = {};
        out.permit = false;
        out.dispatch = fault.withdraw || had_output;
        out.disable_requested = fault.withdraw;
        out.fault_latched = true;
        out.policy_requested = false;
        out.generation = generation_;
        return out;
    }
    ++tick_;
    return out;
}
}
