#pragma once
#include "control/process/board_controller.hpp"
#include "control/rl/rl_controller.hpp"
#include "control/rl/roll_notch.hpp"
#include "control/rl/jump_policy_switch.hpp"
#include "control/rl/supermimic_jump.hpp"
#include "control/rl/down_ramp.hpp"
#include "control/rl/step_handoff.hpp"
#include "safety_supervisor.hpp"

namespace direct::control {
// 每个实例由单一线程管理，历史状态互不共享。
class ChassisControl {
public:
    explicit ChassisControl(const ChassisConfig& config = {}, const lqr14::Bank& bank = lqr14::Bank::installed());

    // 仅返回当前 NORMAL 拍由十四态生成的实际候选。
    const lqr14::NormalFrame* normal14() const noexcept {
        return active_ == Mode::Lqr ? lqr_.normal14() : nullptr;
    }
    // feedback 为本拍反馈、request 为操作目标；返回本拍状态、力矩和推理请求。
    TickResult tick(const FeedbackFrame& feedback, const ControlRequest& request);
    // 接收异步推理结果；now_ns 为当前单调纳秒，拒绝代次不符或过期动作。
    bool accept_policy(const PolicyResult& result, int64_t now_ns);
    // 重置数值历史，不跳过恢复所需的新反馈。
    void reset();
    // 通信异常、输出失败或停止时记录原因并清理当前控制会话。
    void notify_transport_fault();
    void notify_output_failure(Status reason);
    void notify_stop();

    Status fault_reason() const {
        return safety_.fault();
    }

    bool read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept {
        return active_ == Mode::Lqr && lqr_.read_shadow_input(now_ns, input);
    }

    const RlPdState& rl_pd() const {
        return rl_.pd_state();
    }

    const BoardDiagnostics& process_state() const {
        return lqr_.diagnostics();
    }

    const ChassisConfig& config() const {
        return config_;
    }

private:
    int64_t capture_hold_begin_ns_ = -1;
    unsigned capture_hold_stage_ = 0;
    void clear_session();
    void run_rl(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&, TickResult&);
    ChassisConfig config_;
    FeedbackEstimator estimator_;
    BoardController lqr_;
    RlController rl_;
    std::array<RollNotch, 5> roll_notch_{}; // 车体横滚、左前、左后、右前、右后。
    DownRamp down_ramp_{};
    StepHandoff step_{};
    int64_t step_prepare_ns_ = 0;
    bool down_selected_ = false, walk_wait_center_ = false;
    JumpPolicySwitch jump_switch_;
    SuperMimicJump sm_jump_;
    SafetySupervisor safety_;
    Mode active_ = Mode::Idle;
    PolicyProfile action_profile_ = PolicyProfile::Walk;
    uint64_t generation_ = 0, sequence_ = 0, tick_ = 0;
    int64_t last_ns_ = -1, action_ns_ = 0;
    PolicyInput pending_input_{};
    std::array<float, action_size> action_{};
    TorqueCommand held_{};
    PolicyResult accepted_policy_{}, returned_policy_{};
    int64_t policy_accepted_ns_ = 0, policy_received_ns_ = 0;
    uint64_t rejected_results_ = 0;
    bool result_event_ = false, result_accepted_ = false;
    int64_t fallen_since_ns_ = -1, ready_lost_ns_ = -1;
    bool pending_ = false, action_ready_ = false, action_unused_ = false, rl_failed_ = false;
    bool need_recovery_action_ = false;
};
}
