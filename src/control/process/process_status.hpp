#pragma once
#include <array>
#include <cstdint>

namespace direct::control {
enum class BoardRoute {
    Observe,
    Normal,
    Fallen,
    Inverted,
    Flight,
    Jump,
    Stair,
    WithdrawWait,
    Failed,
    Compensation
};

struct BoardDiagnostics {
    BoardRoute route = BoardRoute::Observe;
    uint8_t recovery_phase = 0, recovery_fault = 0, jump_phase = 0, jump_reason = 0, stair_phase = 0,
            stair_reason = 0;
    uint8_t recovery_retry = 0, post_phase = 0;
    uint16_t stair_flags = 0;
    uint32_t stair_events = 0;
    std::array<float, 2> stair_deviation{}, stair_acceleration{};
    bool recovery_exhausted = false;
    bool observation_valid = false, air_valid = false, flight = false, landed = false, jump_rejected = false;
    std::array<float, 2> support_force{}, length_target{}, angle_target{}, axial_force{}, swing_torque{};
    std::array<float, 2> measured_length{}, measured_angle{};
    std::array<float, 4> spring_delta{}, gravity_delta{};
    float height_estimate = 0, height_reference = 0, height_trim = 0, body_pitch = 0, body_roll = 0;
    float geometry_height = 0;
    bool geometry_height_valid = false;
    float yaw_rate = 0, vertical_accel = 0;
    uint8_t compensation_requested = 0;
    bool spring_model_valid = false, gravity_model_valid = false, height_control_valid = false,
         compensation_saturated = false;
};
}
