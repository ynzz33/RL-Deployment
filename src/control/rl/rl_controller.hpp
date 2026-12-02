#pragma once
#include "robot/estimation/feedback_estimator.hpp"

namespace direct::control {
struct RlPdState {
    std::array<float, action_size> target{}, model_torque{}, velocity{};
    std::array<float, 4> position{};
};
class RlController {
public:
    explicit RlController(const ChassisConfig& config = {});
    void reset();
    bool sample(const FeedbackFrame&, const EstimatedFeedback&);
    bool build(const ControlRequest&, PolicyInput&);
    TorqueCommand torque(const std::array<float, action_size>& action);
    void action_adopted(const std::array<float, action_size>& action);
    bool warmup_started() const { return initialized_; }
    bool warmed() const { return warmup_steps_ >= ChassisConfig::policy_divisor / ChassisConfig::rl_divisor; }
    const RlPdState& pd_state() const { return pd_; }
private:
    ChassisConfig config_;
    RlPdState pd_{};
    std::array<float, 4> position_offset_{};
    std::array<float, 3> gyro_{}, gravity_{};
    std::array<float, action_size> last_action_{};
    std::array<float, history_size> history_{};
    float gyro_filter_alpha_ = 1;
    unsigned warmup_steps_ = 0;
    bool mapped_ = false, sampled_ = false, initialized_ = false, history_seeded_ = false;
};
}
