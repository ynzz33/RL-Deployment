#pragma once
#include "robot/estimation/feedback_estimator.hpp"

namespace direct::control {
struct GeometryLegResult {
    std::array<LegState, 2> measured{};
    std::array<float, 2> length_reference{}, angle_reference{}, force{}, swing{};
    TorqueCommand torque{};
};

// 纯几何与 PD 控制；使能确认、停止、超时和撤出由台架传输层负责。
class LegGeometryController {
public:
    explicit LegGeometryController(const ChassisConfig& config = {}) : config_(config) {
    }

    // 由四髋位置/速度求解左右腿几何。
    std::array<LegState, 2> measure(const FeedbackFrame&) const;
    // 以当前反馈建立过渡；length_target 单位 m、angle_target 单位 rad、ramp_ns 为过渡纳秒。
    bool start(const FeedbackFrame&, float length_target, float angle_target, int64_t ramp_ns);
    // 从当前反馈重新设置目标与过渡时间，参数单位同 start。
    bool retarget(const FeedbackFrame&, float length_target, float angle_target, int64_t ramp_ns);
    // 按本拍反馈推进目标插值与 PD，返回几何、参考值及关节力矩。
    GeometryLegResult step(const FeedbackFrame&);

private:
    ChassisConfig config_;
    std::array<LegState, 2> initial_{};
    float length_ = 0, angle_ = 0;
    int64_t start_ns_ = -1, ramp_ns_ = 0;
    std::array<float, 2> last_length_reference_{}, last_angle_reference_{};
};
}
