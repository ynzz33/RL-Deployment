#pragma once
#include <array>
#include <cstdint>
#include "robot_calibration.hpp"

namespace direct::control {
inline constexpr float pi = 3.14159265358979323846f;
inline constexpr unsigned action_size = 6;
inline constexpr unsigned observation_size = 25;
inline constexpr unsigned history_frames = 5;
inline constexpr unsigned history_size = observation_size * history_frames;

struct RlConfig {
    std::array<int, 6> signs{1, 1, -1, -1, 1, -1};
    std::array<float, 4> zero{};
    std::array<float, 4> nominal{-0.604720554f, 0.608324173f, 0.604720554f, -0.608324173f};
    std::array<float, 4> reference{-0.664720554f, 0.667594582f, 0.664720554f, -0.667594582f};
    std::array<float, 4> kp{20, 20, 20, 20}, kd{1, 1, 1, 1};
    std::array<float, 2> wheel_kp{0.1f, 0.1f};
    float position_scale = 0.5f, position_limit = 3.14f;
    float wheel_scale = 10, wheel_speed_limit = 150, wheel_torque_limit = 3.9f;
    float pitch_target = -2.0f * pi / 180.0f;
    float gyro_scale = 0.25f, joint_velocity_scale = 0.05f, velocity_scale = 2, height_scale = 5;
    float velocity_limit = 3, yaw_limit = 2, min_height = 0.17f, max_height = 0.30f;
    float action_clip = 100, observation_clip = 100, gyro_x_cutoff = 8;
    float terminal_gravity_z = -0.1f;
    int64_t action_timeout_ns = 100000000;
    unsigned terminal_ticks = 1010;
};
struct LqrConfig {
    float wheel_radius = ChassisCalibration::wheel_radius, mass = 25.544f, track = 0.42551f, height_offset = 0.07113f;
    float turn_feedforward = 0.2f;
    float pitch_yaw_filter = 0.6f, roll_filter = 0.01f, height_rate_filter = 0.30f;
    float position_target = 0.17f, position_reset = 3.5f, position_arm_speed = 0.15f, leg_tolerance = 0.15f;
    float length_rate = 1.3f, length_acceleration = 1;
    float minimum_force = -10, height_trim_low = -70, height_trim_high = -8;
    float yaw_budget = 0.70f, yaw_release_rate = 3, yaw_max = 5;
    bool spring_compensation = true, gravity_compensation = true;
};
struct ChassisConfig {
    static constexpr float hip_torque_limit = ChassisCalibration::hip_torque_max;
    static constexpr float dt = 0.001f;
    static constexpr unsigned rl_divisor = 5, policy_divisor = 10;
    float upper_length = ChassisCalibration::upper_length, lower_length = ChassisCalibration::lower_length;
    std::array<float, 2> leg_angle_offset{};
    float min_leg_length = 0.14f, max_leg_length = 0.33f, initial_leg_length = 0.15f;
    float hip_position_period = 2 * ChassisCalibration::hip_position_max;
    float wheel_reduction = ChassisCalibration::wheel_reduction;
    float wheel_torque_limit = ChassisCalibration::wheel_torque_max;
    std::array<int, 4> hip_output_sign = ChassisCalibration::hip_output_sign;
    std::array<int, 2> wheel_output_sign = ChassisCalibration::wheel_output_sign;
    std::array<unsigned, 3> imu_axes{1, 0, 2};
    std::array<unsigned, 3> euler_axes{1, 0, 2}; // Robot pitch, roll, yaw.
    std::array<int, 3> euler_sign{1, -1, 1};
    std::array<int, 3> gyro_sign{-1, 1, 1}, accel_sign{-1, -1, -1}, quaternion_sign{-1, 1, 1};
    RlConfig rl{};
    LqrConfig lqr{};
    // User confirmed all feedback deadlines at 200 ms, 2026-12-02.
    int64_t imu_timeout_ns = 200000000;
    int64_t remote_timeout_ns = 200000000;
    int64_t active_dm_timeout_ns = 200000000;
    int64_t dji_timeout_ns = 200000000;
};
}
