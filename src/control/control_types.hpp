#pragma once
#include "hi229.hpp"
#include "motor_feedback.hpp"
#include "robot/config/chassis_config.hpp"
#include <array>
#include <cstdint>
#include <optional>
#include "control/process/process_status.hpp"

namespace direct::control {
enum class Mode {
    Idle,
    Lqr,
    Rl,
    Compensation
};

// 机器人关节顺序：左前髋、左后髋、右前髋、右后髋，再接左轮、右轮。
struct FeedbackFrame {
    int64_t now_ns = 0;
    std::array<float, 4> hip_position{}, hip_velocity{}, hip_torque{};
    std::array<float, 2> wheel_velocity{};
    std::array<int64_t, 6> motor_received_ns{-1, -1, -1, -1, -1, -1};
    ImuSample imu{};
    int64_t imu_received_ns = -1;
    int64_t imu_recovery_ready_ns = -1;
    int64_t remote_received_ns = -1;
    bool remote_valid = false;
    bool hip_fault_confirmed = false;
    std::array<uint8_t, 4> hip_status{};
    bool transport_fault = false;
    bool motors_valid = false, hips_enabled = false, imu_valid = false;
    bool imu_recovery_pending = false;
    bool imu_sensor_counter_fault = false;
    uint64_t imu_duplicate_packets = 0, imu_counter_backwards = 0, imu_counter_wraps = 0;
};

struct ControlRequest {
    Mode mode = Mode::Idle;
    float velocity = 0, yaw_rate = 0;
    float leg_length = Board_Default_Parameters().rc.len_init;
    bool operator_enabled = false, output_permitted = false, normal_balance = false;
    bool spin = false;
    bool jump = false, jump_policy_standby = false;
    bool prearm_only = false; // 允许四髋使能，不请求控制力矩。
};

struct TorqueCommand {
    std::array<float, 4> hips{};
    std::array<float, 2> wheels{};
    bool valid = false;
};
enum class PolicyProfile {
    Walk,
    Jump
};

struct PolicyInput {
    std::array<float, observation_size> observation{};
    std::array<float, history_size> history{};
    uint64_t generation = 0, sequence = 0;
    int64_t requested_ns = 0;
    PolicyProfile profile = PolicyProfile::Walk;
};

struct PolicyResult {
    PolicyInput input{};
    std::array<float, action_size> action{};
    bool valid = false;
};
enum class Status {
    Idle,
    Running,
    InvalidFeedback,
    InvalidRequest,
    WaitingPolicy,
    CalculationFailed,
    PostureRequired,
    TimeDiscontinuity,
    RlFailed,
    ImuTimeout,
    RemoteTimeout,
    DmTimeout,
    DjiTimeout,
    WaitingEnable,
    EnableLost,
    MotorFault,
    Stopped,
    TransportFault,
    PolicyTimeout,
    PermissionRevoked,
    WaitingObservation,
    PolicyUnavailable,
    ArmedNoTorque
};

struct TickResult {
    int64_t now_ns = 0;
    uint64_t tick = 0, generation = 0;
    Mode mode = Mode::Idle;
    Status status = Status::Idle;
    TorqueCommand candidate{};
    bool dispatch = false, permit = false, policy_requested = false;
    bool enable_requested = false, disable_requested = false, fault_latched = false;
    PolicyInput policy{};
    PolicyProfile policy_profile = PolicyProfile::Walk;
    BoardDiagnostics process{};
    std::optional<float> leg_length_reset;
    ControlRequest command{};
    uint32_t scenario_phase = 0;
};

FeedbackFrame decoded_feedback(int64_t now,
                               const std::array<HipFeedback, 4>& hips,
                               const std::array<WheelFeedback, 2>& wheels,
                               const ImuSample& imu,
                               int64_t imu_time,
                               bool imu_online,
                               int64_t remote_time = -1,
                               bool remote_online = false);
}
