#pragma once
#include "robot/estimation/feedback_estimator.hpp"
#include "control/math.hpp"

namespace direct::control {
using GainMatrix = std::array<std::array<float, 10>, 4>;
GainMatrix evaluate_gain(float left_length, float right_length);
struct LqrState {
    std::array<float, 10> state{}, target{};
    std::array<float, 4> output{};
    std::array<float, 2> axial_force{}, length_reference{};
    GainMatrix gain{};
    bool valid = false;
};
class VelocityObserver {
public:
    float update(float wheel_velocity, float acceleration);
    void reset() { *this = {}; }
private:
    void correct(unsigned axis, float innovation, float noise);
    std::array<float, 2> state_{};
    std::array<std::array<float, 2>, 2> covariance_{};
    bool initialized_ = false;
};
class LqrController {
public:
    explicit LqrController(const ChassisConfig& config = {}) : config_(config) {}
    TorqueCommand step(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&);
    void reset();
    const LqrState& state() const { return state_; }
private:
    ChassisConfig config_;
    LqrState state_{};
    VelocityObserver velocity_;
    LowPass pitch_rate_, yaw_rate_, roll_rate_, height_rate_;
    std::array<float, 2> evaluated_length_{-1, -1}, reference_rate_{};
    float position_ = 0, heading_ = 0, previous_velocity_target_ = 0, yaw_limit_ = 0;
    bool initialized_ = false, position_armed_ = false;
};
}
