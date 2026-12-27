#pragma once
#include <array>
#include <cstdint>

namespace direct {
// 以旧车 99ca4bd 为基础，轮半径采用 5800H 现车配置。RL 模型符号和默认姿态单独管理。
struct ChassisCalibration {
    static constexpr float hip_position_max = 3.14159f;
    static constexpr float hip_velocity_max = 45.0f;
    // 四髋驱动器 MIT T_MAX 决定收发刻度，控制限幅独立于协议量程。
    static constexpr float hip_mit_torque_max = 54.0f;
    static constexpr float hip_torque_limit = 40.0f;
    static constexpr float upper_length = 0.21f, lower_length = 0.25f;
    static constexpr float wheel_reduction = 15.3333333f, wheel_radius = 0.060f; // m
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

static_assert(ChassisCalibration::hip_torque_limit == 40.0f);
static_assert(ChassisCalibration::hip_mit_torque_max >= ChassisCalibration::hip_torque_limit);
}
