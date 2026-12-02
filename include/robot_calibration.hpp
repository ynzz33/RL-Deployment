#pragma once
#include <array>
#include <cstdint>

namespace direct {
// Single physical calibration snapshot from old-car 99ca4bd; model-space RL
// signs and nominal poses belong to the controller configuration separately.
struct ChassisCalibration {
    static constexpr float hip_position_max = 3.14159f;
    static constexpr float hip_velocity_max = 45.0f;
    static constexpr float hip_torque_max = 40.0f;
    static constexpr float upper_length = 0.21f, lower_length = 0.25f;
    static constexpr float wheel_reduction = 15.3333333f, wheel_radius = 0.0525f;
    static constexpr float wheel_torque_max = 6.0f * (wheel_reduction / 19.2f);
    inline static constexpr std::array<float, 4> hip_zero{0.476998f, 1.974491f, 0.476998f, 1.974491f};
    inline static constexpr std::array<int, 4> hip_feedback_sign{1, 1, -1, -1};
    inline static constexpr std::array<int, 4> hip_output_sign{1, 1, -1, -1};
    inline static constexpr std::array<int, 2> wheel_feedback_sign{-1, 1};
    inline static constexpr std::array<int, 2> wheel_output_sign{-1, 1};
    inline static constexpr std::array<uint32_t, 4> hip_control_id{0x01, 0x03, 0x02, 0x04};
    inline static constexpr std::array<uint32_t, 4> hip_feedback_id{0x11, 0x13, 0x12, 0x14};
    inline static constexpr std::array<uint32_t, 2> wheel_feedback_id{0x202, 0x201};
};
static_assert(ChassisCalibration::hip_torque_max == 40.0f);
}
