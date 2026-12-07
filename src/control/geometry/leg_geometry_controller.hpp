#pragma once
#include "robot/estimation/feedback_estimator.hpp"
namespace direct::control {
struct GeometryLegResult {
    std::array<LegState,2> measured{};
    std::array<float,2> length_reference{},angle_reference{},force{},swing{};
    TorqueCommand torque{};
};
// Pure geometry/PD. No IMU, RC, LQR, RL, spring or gravity feedforward.
// Bench transport owns enable confirmation, stop, timeout and withdrawal.
class LegGeometryController {
public:
    explicit LegGeometryController(const ChassisConfig& config={}):config_(config){}
    std::array<LegState,2> measure(const FeedbackFrame&)const;
    bool start(const FeedbackFrame&,float length_target,float angle_target,int64_t ramp_ns);
    bool retarget(const FeedbackFrame&,float length_target,float angle_target,int64_t ramp_ns);
    GeometryLegResult step(const FeedbackFrame&);
private:
    ChassisConfig config_;
    std::array<LegState,2> initial_{};
    float length_=0,angle_=0;
    int64_t start_ns_=-1,ramp_ns_=0;
    std::array<float,2> last_length_reference_{},last_angle_reference_{};
};
}
