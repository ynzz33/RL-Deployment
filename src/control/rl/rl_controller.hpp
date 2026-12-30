#pragma once
#include "robot/estimation/feedback_estimator.hpp"

namespace direct::control {
struct RlPdState {
    std::array<float, action_size> target{}, model_torque{}, velocity{};
    std::array<float, action_size> target_unclipped{}, torque_unclipped{};
    std::array<float, 4> position{};
};

class RlController {
public:
    explicit RlController(const ChassisConfig& config = {});
    // 清空观测历史和上一动作，重新预热。
    void reset();
    // 采样当前反馈并更新模型坐标；无效输入返回 false。
    bool sample(const FeedbackFrame&, const EstimatedFeedback&);
    // 由操作目标构建策略输入并推进观测历史；输入未就绪时返回 false。
    bool build(const ControlRequest&, PolicyInput&);
    // 四髋和双轮先按原 RL 限幅，仅实际采用 Jump 动作时再缩放。
    TorqueCommand torque(const std::array<float, action_size>& action, PolicyProfile profile);
    // 仅在动作被控制侧采用后更新上一动作观测。
    void action_adopted(const std::array<float, action_size>& action);

    bool warmup_started() const {
        return initialized_;
    }

    bool warmed() const {
        return warmup_steps_ >= ChassisConfig::policy_divisor / ChassisConfig::rl_divisor;
    }

    const RlPdState& pd_state() const {
        return pd_;
    }

private:
    ChassisConfig config_;
    RlPdState pd_{};
    std::array<float, 4> position_offset_{};
    std::array<float, 3> gyro_{}, gravity_{};
    std::array<float, action_size> last_action_{};
    std::array<float, history_size> history_{};
    float walk_velocity_ = 0.f;
    unsigned warmup_steps_ = 0;
    bool mapped_ = false, sampled_ = false, initialized_ = false, history_seeded_ = false;
};
}
