#pragma once
#include "control/control_types.hpp"
#include <stdexcept>

namespace direct::control {
struct LegState {
    float length = 0, angle = 0, length_rate = 0, angle_rate = 0;
    std::array<std::array<float, 2>, 2> jacobian{};
    bool valid = false;
    std::array<float, 2> torques(float force, float swing) const;
};
LegState solve_leg(float front, float rear, float front_rate, float rear_rate,
    float upper, float lower, float offset = 0);
struct ImuState {
    std::array<float, 4> quaternion{};
    std::array<float, 3> gyro{}, acceleration{}, gravity{};
    float pitch = 0, roll = 0, yaw = 0, forward_acceleration = 0;
    bool valid = false;
};
struct EstimatedFeedback {
    ImuState imu{};
    std::array<LegState, 2> legs{};
    bool motor_valid = false, valid = false;
};
class FeedbackEstimator {
public:
    explicit FeedbackEstimator(const ChassisConfig& config = {}) : config_(config) {
        for (unsigned axis : config.imu_axes) if (axis >= 3) throw std::invalid_argument("Invalid IMU axis");
        for (unsigned axis : config.euler_axes) if (axis >= 3) throw std::invalid_argument("Invalid Euler axis");
    }
    const EstimatedFeedback& update(const FeedbackFrame& input);
    void reset() { state_ = {}; last_imu_ns_ = -1; }
private:
    ChassisConfig config_;
    EstimatedFeedback state_{};
    int64_t last_imu_ns_ = -1;
};
}
