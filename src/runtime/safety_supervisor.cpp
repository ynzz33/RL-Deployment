#include "safety_supervisor.hpp"
#include <algorithm>
#include <utility>

namespace direct::control {
bool SafetySupervisor::fresh(int64_t now, int64_t received, int64_t timeout) const {
    return received >= 0 && received <= now && now - received <= timeout;
}
void SafetySupervisor::trip(Status reason, int64_t now_ns) {
    if (fault_ == Status::Idle) {
        fault_ = reason;
        fault_since_ns_ = now_ns >= 0 ? now_ns : last_now_ns_;
        release_received_ns_ = -1;
        release_seen_ = false;
        pending_withdraw_ = true;
    }
    status_ = fault_;
    arming_since_ = active_since_ = -1;
    enable_requested_ = false;
    enable_sent_ = false;
}
void SafetySupervisor::restart_session() {
    arming_since_ = active_since_ = -1;
    enable_requested_ = enable_sent_ = false;
    status_ = fault_ == Status::Idle ? Status::Idle : fault_;
}
SafetyDecision SafetySupervisor::decision() {
    return {status_, status_ == Status::Running && fault_ == Status::Idle,
        std::exchange(enable_requested_, false), std::exchange(pending_withdraw_, false), fault_ != Status::Idle};
}
Status SafetySupervisor::base_health(const FeedbackFrame& in, bool imu_valid) const {
    if (!in.remote_valid || !fresh(in.now_ns, in.remote_received_ns, config_.remote_timeout_ns)) return Status::RemoteTimeout;
    if (!in.imu_valid || !fresh(in.now_ns, in.imu_received_ns, config_.imu_timeout_ns)) return Status::ImuTimeout;
    if (!imu_valid) return Status::InvalidFeedback;
    for (unsigned i = 4; i < 6; ++i)
        if (!fresh(in.now_ns, in.motor_received_ns[i], config_.dji_timeout_ns)) return Status::DjiTimeout;
    if (in.hip_fault_confirmed) return Status::MotorFault;
    return Status::Running;
}
SafetyDecision SafetySupervisor::evaluate(const FeedbackFrame& in, const ControlRequest& request, bool imu_valid) {
    last_now_ns_ = in.now_ns;
    enable_requested_ = false;
    const bool released = !request.operator_enabled || request.mode == Mode::Idle;
    const bool fresh_release = released && in.remote_valid && fresh(in.now_ns, in.remote_received_ns, config_.remote_timeout_ns);
    const bool wanted = !released && request.output_permitted;
    if (fault_ != Status::Idle) {
        if (fresh_release && in.remote_received_ns > fault_since_ns_) {
            release_seen_ = true;
            release_received_ns_ = in.remote_received_ns;
        }
        if (!release_seen_ || !wanted || in.remote_received_ns <= release_received_ns_ ||
            base_health(in, imu_valid) != Status::Running) return decision();
        fault_ = Status::Idle;
        release_seen_ = false;
        restart_session();
    }
    if (!wanted) {
        if (!released && (active_since_ >= 0 || enable_sent_)) {
            trip(Status::PermissionRevoked);
            return decision();
        }
        if (active_since_ >= 0 || enable_sent_) pending_withdraw_ = true;
        restart_session();
        return decision();
    }
    const auto health = base_health(in, imu_valid);
    if (health != Status::Running) {
        trip(health);
        return decision();
    }
    if (active_since_ < 0) {
        if (arming_since_ < 0) arming_since_ = in.now_ns;
        bool confirmed = in.hips_enabled;
        for (unsigned i = 0; i < 4; ++i)
            confirmed &= in.motor_received_ns[i] >= arming_since_ && in.motor_received_ns[i] <= in.now_ns;
        if (!confirmed) {
            status_ = Status::WaitingEnable;
            if (!enable_sent_) { enable_requested_ = true; enable_sent_ = true; }
            return decision(); // No DM timeout in standby/enable-confirmation phase.
        }
        active_since_ = in.now_ns;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const auto last = in.motor_received_ns[i];
        if (last < 0 || last > in.now_ns || in.now_ns - std::max(active_since_, last) > config_.active_dm_timeout_ns) {
            trip(Status::DmTimeout);
            return decision();
        }
    }
    if (!in.hips_enabled) { trip(Status::EnableLost); return decision(); }
    if (!in.motors_valid) { trip(Status::InvalidFeedback); return decision(); }
    status_ = Status::Running;
    return decision();
}
}
