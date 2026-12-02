#include "chassis_control.hpp"
#include "control/math.hpp"
#include <stdexcept>

namespace direct::control {
ChassisControl::ChassisControl(const ChassisConfig& config)
    : config_(config), estimator_(config), lqr_(config), rl_(config), safety_(config) {
    if (config.upper_length <= 0 || config.lower_length <= 0 || config.wheel_reduction <= 0 ||
        config.min_leg_length <= 0 || config.max_leg_length < config.min_leg_length || config.rl.action_timeout_ns <= 0 ||
        config.imu_timeout_ns <= 0 || config.remote_timeout_ns <= 0 || config.active_dm_timeout_ns <= 0 ||
        config.dji_timeout_ns <= 0)
        throw std::invalid_argument("Invalid chassis geometry or timing configuration");
    reset();
}
void ChassisControl::clear_session() {
    ++generation_;
    tick_ = fallen_ticks_ = 0;
    active_ = Mode::Idle;
    lqr_.reset(); rl_.reset();
    held_ = {};
    action_ = {};
    pending_ = action_ready_ = action_unused_ = rl_failed_ = false;
}
void ChassisControl::reset() {
    clear_session();
    estimator_.reset();
    last_ns_ = -1;
    safety_.restart_session();
}
void ChassisControl::notify_transport_fault() { safety_.trip(Status::TransportFault); clear_session(); }
void ChassisControl::notify_stop() { safety_.trip(Status::Stopped); clear_session(); }
bool ChassisControl::accept_policy(const PolicyResult& result, int64_t now) {
    const auto& input = result.input;
    if (active_ != Mode::Rl || !pending_ || input.generation != generation_ ||
        input.sequence != pending_input_.sequence || input.requested_ns != pending_input_.requested_ns ||
        now < input.requested_ns || now - input.requested_ns >= config_.rl.action_timeout_ns) return false;
    pending_ = false;
    if (!result.valid || !finite(result.action)) return false;
    for (unsigned i = 0; i < action_size; ++i) action_[i] = clip(result.action[i], config_.rl.action_clip);
    action_ns_ = input.requested_ns;
    action_ready_ = action_unused_ = true;
    return true;
}
void ChassisControl::run_rl(const FeedbackFrame& in, const EstimatedFeedback& state,
                           const ControlRequest& request, TickResult& out) {
    fallen_ticks_ = state.imu.gravity[2] > config_.rl.terminal_gravity_z ? fallen_ticks_ + 1 : 0;
    rl_failed_ |= fallen_ticks_ >= config_.rl.terminal_ticks;
    if (rl_failed_) {
        held_ = {};
        pending_ = action_ready_ = false;
        out.dispatch = true;
        out.status = Status::RlFailed;
        return;
    }
    const bool pd_due = tick_ % ChassisConfig::rl_divisor == 0;
    const bool policy_due = tick_ % ChassisConfig::policy_divisor == 0;
    if (pending_ && in.now_ns - pending_input_.requested_ns >= config_.rl.action_timeout_ns) pending_ = false;
    if (pd_due && !rl_.sample(in, state)) {
        held_ = {};
        out.dispatch = true;
        out.status = Status::CalculationFailed;
        return;
    }
    if (policy_due && !pending_ && (!rl_.warmup_started() || rl_.warmed())) {
        const bool warmup = !rl_.warmup_started();
        if (!rl_.build(request, pending_input_)) {
            held_ = {};
            out.dispatch = true;
            out.status = Status::CalculationFailed;
            return;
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
    if (!action_ready_ || in.now_ns - action_ns_ >= config_.rl.action_timeout_ns) {
        out.dispatch = pd_due || held_.valid;
        held_ = {};
        out.status = Status::PolicyTimeout;
        return;
    }
    if (pd_due) {
        held_ = rl_.torque(action_);
        if (!held_.valid) out.status = Status::CalculationFailed;
        else if (action_unused_) { rl_.action_adopted(action_); action_unused_ = false; }
        out.dispatch = true;
    }
    out.candidate = held_;
}
TickResult ChassisControl::tick(const FeedbackFrame& in, const ControlRequest& request) {
    TickResult out{};
    out.now_ns = in.now_ns;
    out.mode = request.mode;
    const bool had_output = held_.valid;
    const bool time_ok = in.now_ns >= 0 && (last_ns_ < 0 || in.now_ns > last_ns_);
    last_ns_ = in.now_ns;
    const auto& state = estimator_.update(in);
    const bool request_ok = std::isfinite(request.velocity) && std::isfinite(request.yaw_rate) &&
        std::isfinite(request.leg_length) && request.leg_length >= config_.min_leg_length &&
        request.leg_length <= config_.max_leg_length &&
        (request.mode == Mode::Idle || request.mode == Mode::Lqr || request.mode == Mode::Rl);
    Status failure = Status::Running;
    if (!time_ok) failure = Status::TimeDiscontinuity;
    else if (!request_ok) failure = Status::InvalidRequest;
    else if (request.mode == Mode::Lqr && request.operator_enabled && request.output_permitted && !request.normal_balance)
        failure = Status::PostureRequired;
    SafetyDecision safety{};
    if (failure != Status::Running) {
        safety_.trip(failure, in.now_ns);
        safety = safety_.decision();
    } else safety = safety_.evaluate(in, request, state.imu.valid);
    if (safety.permit && (!state.motor_valid || (request.mode == Mode::Lqr && !state.valid))) {
        safety_.trip(Status::InvalidFeedback);
        safety = safety_.decision();
    }
    if (!safety.permit) {
        if (active_ != Mode::Idle) clear_session();
        out.dispatch = had_output || safety.withdraw;
        out.disable_requested = safety.withdraw;
        out.enable_requested = safety.enable_requested;
        out.status = safety.status;
        out.fault_latched = safety.fault_latched;
        out.generation = generation_;
        return out;
    }
    if (active_ != request.mode) { clear_session(); active_ = request.mode; }
    out.tick = tick_;
    out.generation = generation_;
    out.status = Status::Running;
    out.permit = true;
    if (request.mode == Mode::Lqr) {
        held_ = lqr_.step(in, state, request);
        out.candidate = held_;
        out.dispatch = true;
        if (!held_.valid) out.status = Status::CalculationFailed;
    } else run_rl(in, state, request, out);
    if (out.status == Status::CalculationFailed || out.status == Status::RlFailed || out.status == Status::PolicyTimeout) {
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
