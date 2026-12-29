// 管理投入许可、反馈期限及通信恢复后的重新投入。
#include "safety_supervisor.hpp"
#include "feedback_deadlines.hpp"
#include "io/recovery_timing.hpp"
#include <algorithm>
#include <utility>

namespace direct::control {
bool SafetySupervisor::fresh(int64_t now, int64_t received, int64_t timeout) const {
    return source_fresh(now, received, timeout);
}

void SafetySupervisor::trip(Status reason, int64_t now_ns) {
    // 包括发送前最后一次检查才发现的故障。普通会话复位不等价于操作员撤力。
    if (running_lqr_ && (reason == Status::RemoteTimeout || reason == Status::TransportFault))
        require_down_ = true;
    running_lqr_ = false;
    if (fault_ == Status::Idle) {
        fault_ = reason;
        fault_since_ns_ = now_ns >= 0 ? now_ns : last_now_ns_;
        pending_withdraw_ = true;
    }
    // 恢复期间若整条通信链失效，不能沿用单髋的快速恢复路径。
    if (fault_ == Status::DmTimeout && (reason == Status::TransportFault ||
        reason == Status::RemoteTimeout || reason == Status::ImuTimeout || reason == Status::DjiTimeout)) {
        fault_ = reason;
        fault_since_ns_ = now_ns >= 0 ? now_ns : last_now_ns_;
    }
    if (reason == Status::Stopped)
        fault_ = Status::Stopped;
    healthy_since_ns_ = -1;
    status_ = fault_;
    arming_since_ = active_since_ = -1;
    enable_requested_ = false;
    enable_sent_ = false;
    prearm_previous_ = false;
}

void SafetySupervisor::restart_session() {
    running_lqr_ = false;
    dm_attempt_ = 0;
    healthy_since_ns_ = -1;
    arming_since_ = active_since_ = -1;
    enable_requested_ = enable_sent_ = false;
    prearm_previous_ = false;
    status_ = fault_ == Status::Idle ? Status::Idle : fault_;
}

SafetyDecision SafetySupervisor::decision() {
    return {status_,
            status_ == Status::Running && fault_ == Status::Idle,
            std::exchange(enable_requested_, false),
            std::exchange(pending_withdraw_, false),
            fault_ != Status::Idle};
}

Status SafetySupervisor::base_health(const FeedbackFrame& in, bool imu_valid) const {
    const auto deadline = feedback_deadline_status(in, config_, false);
    if (deadline != Status::Running)
        return deadline;
    if (!imu_valid)
        return Status::InvalidFeedback;
    if (in.hip_fault_confirmed)
        return Status::MotorFault;
    return Status::Running;
}

SafetyDecision SafetySupervisor::evaluate(const FeedbackFrame& in,
                                          const ControlRequest& request,
                                          bool imu_valid) {
    // 停机信号优先，其他故障仅在原因仍存在时阻止恢复。
    last_now_ns_ = in.now_ns;
    enable_requested_ = false;
    if (fault_ == Status::Stopped)
        return decision();
    if (in.transport_fault) {
        trip(Status::TransportFault);
        return decision();
    }
    if (in.imu_recovery_pending) {
        trip(Status::ImuTimeout);
        return decision();
    }
    const auto health = base_health(in, imu_valid);
    if (fault_ == Status::Idle && (active_since_ >= 0 || enable_sent_) && health != Status::Running) {
        trip(health);
        return decision();
    }
    const bool prearm = request.prearm_only && request.mode == Mode::Lqr && !request.operator_enabled;
    const bool released = !prearm && (!request.operator_enabled || request.mode == Mode::Idle);
    const bool wanted = prearm || (!released && request.output_permitted);
    const bool communication_fault = fault_ == Status::ImuTimeout || fault_ == Status::RemoteTimeout ||
                                     fault_ == Status::DmTimeout || fault_ == Status::DjiTimeout ||
                                     fault_ == Status::TransportFault;
    if (fault_ != Status::Idle) {
        // 只认故障后的新输入，恢复目标由本拍 RC 决定。四髋在重新使能后单独确认。
        const auto oldest = std::min({in.imu_received_ns, in.remote_received_ns,
                                      in.motor_received_ns[4], in.motor_received_ns[5]});
        if (health != Status::Running || oldest <= fault_since_ns_ ||
            (in.imu_recovery_ready_ns > 0 && in.remote_received_ns <= in.imu_recovery_ready_ns) ||
            (!released && !wanted)) {
            healthy_since_ns_ = -1;
            return decision();
        }
        const bool dm_recovery = fault_ == Status::DmTimeout;
        if (dm_recovery) {
            if (in.now_ns - fault_since_ns_ < recovery_timing::ns(recovery_timing::can_delay(0)))
                return decision();
        } else if (communication_fault) {
            if (healthy_since_ns_ < 0)
                healthy_since_ns_ = in.now_ns;
            if (in.now_ns - healthy_since_ns_ < config_.serial_timeout_ns || oldest <= healthy_since_ns_)
                return decision();
        }
        // 先通过原有新鲜度和稳定时长检查，再接受明确的左下。此拍只能回待机。
        if (require_down_) {
            if (!released || !request.confirmed_stop || in.remote_s1 != 2)
                return decision();
            require_down_ = false;
        }
        fault_ = Status::Idle;
        restart_session();
        if (wanted) {
            dm_attempt_ = dm_recovery ? 1u : 0u;
            arming_since_ = in.now_ns;
            enable_sent_ = enable_requested_ = true;
            prearm_previous_ = prearm;
            status_ = Status::WaitingEnable;
        }
        return decision();
    }
    if (!wanted) {
        if (!released && (active_since_ >= 0 || enable_sent_)) {
            trip(Status::PermissionRevoked);
            return decision();
        }
        if (active_since_ >= 0 || enable_sent_)
            pending_withdraw_ = true;
        restart_session();
        return decision();
    }
    if (health != Status::Running) {
        trip(health);
        return decision();
    }
    const bool from_prearm = std::exchange(prearm_previous_, prearm);
    if (prearm)
        active_since_ = -1;
    if (active_since_ < 0) {
        running_lqr_ = false;
        if (arming_since_ < 0)
            arming_since_ = in.now_ns;
        bool confirmed = in.hips_enabled;
        for (unsigned i = 0; i < 4; ++i)
            confirmed &= in.motor_received_ns[i] >= arming_since_ &&
                         fresh(in.now_ns, in.motor_received_ns[i], config_.active_dm_timeout_ns);
        if (!confirmed) {
            status_ = Status::WaitingEnable;
            // 每轮重建全部四髋的确认基线，拒绝迟到的上一轮应答。
            // 只有髋反馈超时走 20 ms 重试，普通使能仍为 100 ms。
            const auto delay = dm_attempt_ ? std::min(config_.hip_recovery_retry_ns,
                recovery_timing::ns(recovery_timing::can_delay(dm_attempt_))) : config_.enable_retry_ns;
            if (!enable_sent_ || (from_prearm && !prearm) || in.now_ns - arming_since_ >= delay) {
                arming_since_ = in.now_ns;
                enable_requested_ = enable_sent_ = true;
                if (dm_attempt_ && dm_attempt_ < recovery_timing::can_restart_limit)
                    ++dm_attempt_;
            }
            return decision();
        }
        dm_attempt_ = 0;
        if (prearm) {
            status_ = Status::ArmedNoTorque;
            return decision();
        }
        active_since_ = in.now_ns;
    }
    // 投入后检查反馈期限与使能状态。
    for (unsigned i = 0; i < 4; ++i) {
        const auto last = in.motor_received_ns[i];
        if (!fresh(in.now_ns, last, std::min(config_.active_dm_timeout_ns, config_.hip_running_limit_ns))) {
            trip(Status::DmTimeout);
            return decision();
        }
    }
    if (!in.hips_enabled) {
        trip(Status::EnableLost);
        return decision();
    }
    if (!in.motors_valid) {
        trip(Status::InvalidFeedback);
        return decision();
    }
    status_ = Status::Running;
    running_lqr_ = request.mode == Mode::Lqr;
    return decision();
}
}
