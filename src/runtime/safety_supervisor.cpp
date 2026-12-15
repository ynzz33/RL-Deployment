// 管理投入许可、反馈期限和故障锁存。
#include "safety_supervisor.hpp"
#include "feedback_deadlines.hpp"
#include <algorithm>
#include <utility>

namespace direct::control {
bool SafetySupervisor::fresh(int64_t now, int64_t received, int64_t timeout) const {
    return source_fresh(now, received, timeout);
}

void SafetySupervisor::trip(Status reason, int64_t now_ns) {
    if (fault_ == Status::Idle) {
        fault_ = reason;
        fault_since_ns_ = now_ns >= 0 ? now_ns : last_now_ns_;
        pending_withdraw_ = true;
    }
    // 再次故障使旧释放确认失效，后续恢复不能沿用旧关闭指令作为投入许可。
    release_received_ns_ = -1;
    release_seen_ = false;
    healthy_since_ns_ = -1;
    status_ = fault_;
    arming_since_ = active_since_ = -1;
    enable_requested_ = false;
    enable_sent_ = false;
    prearm_previous_ = false;
}

void SafetySupervisor::restart_session() {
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
    // 检查基础健康与操作员释放，再推进待机、使能确认、运行及故障恢复状态。
    last_now_ns_ = in.now_ns;
    enable_requested_ = false;
    if (in.transport_fault) {
        trip(Status::TransportFault);
        return decision();
    }
    if (in.imu_recovery_pending) {
        trip(Status::ImuTimeout);
        return decision();
    }
    // 遥控断线不能被解释成操作员主动释放。
    if (fault_ == Status::Idle && (active_since_ >= 0 || enable_sent_)) {
        const auto health = base_health(in, imu_valid);
        if (health != Status::Running) {
            trip(health);
            return decision();
        }
    }
    const bool prearm = request.prearm_only && request.mode == Mode::Lqr && !request.operator_enabled;
    const bool released = !prearm && (!request.operator_enabled || request.mode == Mode::Idle);
    const bool fresh_release =
        released && in.remote_valid && fresh(in.now_ns, in.remote_received_ns, config_.serial_timeout_ns);
    const bool wanted = prearm || (!released && request.output_permitted);
    const bool communication_fault = fault_ == Status::ImuTimeout || fault_ == Status::RemoteTimeout ||
                                     fault_ == Status::DmTimeout || fault_ == Status::DjiTimeout ||
                                     fault_ == Status::TransportFault;
    if (communication_fault) {
        // 以新鲜的 IMU、遥控及两轮回传验证恢复。DM 需在新使能请求后逐个确认。
        const auto oldest_feedback = std::min({in.imu_received_ns, in.remote_received_ns,
                                               in.motor_received_ns[4], in.motor_received_ns[5]});
        if (base_health(in, imu_valid) != Status::Running || oldest_feedback <= fault_since_ns_) {
            healthy_since_ns_ = -1;
            return decision();
        }
        if (healthy_since_ns_ < 0)
            healthy_since_ns_ = in.now_ns;
        if (in.now_ns - healthy_since_ns_ < config_.serial_timeout_ns || oldest_feedback <= healthy_since_ns_)
            return decision();
        fault_ = Status::Idle;
        restart_session();
        if (wanted) {
            arming_since_ = in.now_ns;
            enable_sent_ = enable_requested_ = true;
            prearm_previous_ = prearm;
            status_ = Status::WaitingEnable;
        }
        return decision();
    }
    if (fault_ != Status::Idle) {
        if (fresh_release && in.remote_received_ns > std::max(fault_since_ns_, in.imu_recovery_ready_ns)) {
            release_seen_ = true;
            release_received_ns_ = in.remote_received_ns;
        }
        if (!release_seen_ || released || in.remote_received_ns <= release_received_ns_)
            return decision();
        if (!wanted || base_health(in, imu_valid) != Status::Running) {
            // 输入异常期间的开启请求不保留为后续自动投入授权。
            release_seen_ = false;
            release_received_ns_ = -1;
            return decision();
        }
        fault_ = Status::Idle;
        release_seen_ = false;
        restart_session();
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
    const auto health = base_health(in, imu_valid);
    if (health != Status::Running) {
        trip(health);
        return decision();
    }
    const bool from_prearm = std::exchange(prearm_previous_, prearm);
    if (prearm)
        active_since_ = -1;
    if (active_since_ < 0) {
        if (arming_since_ < 0)
            arming_since_ = in.now_ns;
        bool confirmed = in.hips_enabled;
        for (unsigned i = 0; i < 4; ++i)
            confirmed &= in.motor_received_ns[i] >= arming_since_ &&
                         fresh(in.now_ns, in.motor_received_ns[i], config_.active_dm_timeout_ns);
        if (!confirmed) {
            status_ = Status::WaitingEnable;
            // 待机反馈过期后，正式投入需要重新确认使能。
            if (from_prearm && !prearm) {
                arming_since_ = in.now_ns;
                enable_sent_ = false;
            }
            if (!enable_sent_) {
                enable_requested_ = true;
                enable_sent_ = true;
            }
            return decision(); // 待机和等待使能确认阶段不启动 DM 运行期无反馈计时。
        }
        if (prearm) {
            status_ = Status::ArmedNoTorque;
            return decision();
        }
        active_since_ = in.now_ns;
    }
    // 投入后检查反馈期限与使能状态。
    for (unsigned i = 0; i < 4; ++i) {
        const auto last = in.motor_received_ns[i];
        if (!fresh(in.now_ns, last, config_.active_dm_timeout_ns)) {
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
    return decision();
}
}
