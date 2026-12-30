#pragma once
#include "hi229.hpp"
#include "motor_feedback.hpp"
#include "robot/config/chassis_config.hpp"
#include <array>
#include <cstdint>
#include <optional>
#include "control/process/process_status.hpp"
#include "control/rl/step_vision.hpp"
#include "runtime/static_height_capture.hpp"

namespace direct::control {
enum class Mode {
    Idle,
    Lqr,
    Rl,
    Compensation
};

// 机器人关节顺序：左前髋、左后髋、右前髋、右后髋，再接左轮、右轮。
struct FeedbackFrame {
    std::array<DmCanFrame, 64> captured_can{};
    unsigned captured_can_count = 0;
    uint64_t captured_can_overflow = 0;
    int64_t now_ns = 0;
    std::array<float, 4> hip_position{}, hip_velocity{}, hip_torque{};
    std::array<float, 2> wheel_velocity{};
    std::array<float, 2> wheel_position{};
    std::array<int16_t, 2> wheel_current_raw{}, wheel_hardware_current_raw{}, wheel_hardware_rpm{};
    std::array<uint16_t, 2> wheel_hardware_encoder{};
    std::array<int8_t, 2> wheel_temperature{};
    std::array<uint8_t, 4> hip_mos_temperature{}, hip_rotor_temperature{};
    std::array<uint32_t, 6> feedback_can_id{};
    std::array<uint64_t, 6> feedback_source_timestamp_raw{};
    std::array<bool, 6> feedback_valid{};
    std::array<std::array<uint8_t, 8>, 6> feedback_payload{};
    std::array<int, 4> remote_channels{};
    int remote_wheel = 0, remote_s1 = 0, remote_s2 = 0;
    int remote_height_level = 0; // 回中拨轮已选择的腿长档，-1 / 0 / 1。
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

// 传统 LQR 的附加动作独立于 RL 策略选择，默认仅行进。
enum class LqrAction { Travel, JumpStandby, Spin, Stair };

struct ControlRequest {
    HeightCaptureState height_capture{};
    float operator_vx_unclipped = 0, operator_yaw_unclipped = 0;
    Mode mode = Mode::Idle;
    LqrAction lqr_action = LqrAction::Travel;
    float velocity = 0, yaw_rate = 0;
    float leg_length = Board_Default_Parameters().rc.len_init;
    bool operator_enabled = false, output_permitted = false, normal_balance = false;
    bool spin = false;
    bool jump = false, jump_policy_standby = false;
    bool jump_crouching = false; // RL 跳前 Walk 正在请求最低腿长
    bool prearm_only = false; // 允许四髋使能，不请求控制力矩。
    bool confirmed_stop = false; // 新鲜、已验证遥控的左下，不能用空请求或离线代替。
    bool down_observe = false;
    float down_height_command = 0; // 按当前模型限幅后的目标机高，m。
    bool down_target_ready = false; // 仅表示指令达标，不代表已到沿或已落稳。
    bool step_selected = false;
    bool step_standby = false; // 双上档视觉待定，当前仍用 Walk。
    std::optional<float> forward_stick; // 实车归一化前后杆量，离线直接速度命令不填。
    bool step_walk_switch = false; // 已确认的普通 Walk 档可重新准备 Step。
    float step_model_height = 0.f; // 仅 Step 与交接期间覆盖模型高度，单位 m。
    bool alt_walk = false;         // 左上右下的第二套 Walk，沿用普通行走命令和历史。
};

struct TorqueCommand {
    std::array<float, 4> hips{};
    std::array<float, 2> wheels{};
    bool valid = false;
};
enum class PolicyProfile {
    Walk = 0,
    Jump = 1,
    Down = 2,
    Step = 3,
    WalkAlt = 4,
    SuperMimicJump = 5 // 仍由 Walk 4500 推理，采用跳跃的输出倍率。
};

inline bool jump_output(PolicyProfile profile) {
    return profile == PolicyProfile::Jump || profile == PolicyProfile::SuperMimicJump;
}

inline bool uses_walk_memory(PolicyProfile profile) {
    return profile == PolicyProfile::Walk || profile == PolicyProfile::SuperMimicJump;
}

// 遥控映射和本拍策略请求共用同一选择，不能用拨杆位置替代模型。
inline PolicyProfile walk_step_profile(const ControlRequest& cmd) {
    if (cmd.step_selected)
        return PolicyProfile::Step;
    return cmd.alt_walk ? PolicyProfile::WalkAlt : PolicyProfile::Walk;
}

using WalkMemory = std::array<float, 139>;

struct PolicyInput {
    std::array<float, observation_size> observation{};
    std::array<float, history_size> history{};
    uint64_t generation = 0, sequence = 0;
    int64_t requested_ns = 0;
    PolicyProfile profile = PolicyProfile::Walk;
    int64_t queued_ns = 0; // 策略线程实际入队时间，仅记录，不用于动作期限。
    int64_t step_prepare_ns = 0; // 本代次原始双上档沿，视觉首帧必须晚于此时间。
    bool mask_step_depth = false;
    bool step_standby = false;
    std::optional<WalkMemory> walk_memory;
};

// 同一策略线程在成功返回后读取，仅供记录视觉模型的实际输入和动作修正。
struct StepTrace {
    uint64_t frame = 0;
    int64_t capture_ns = 0;
    std::array<float, 3> impact{};
    std::array<float, action_size> previous{};
};

struct PolicyResult {
    PolicyInput input{};
    std::array<float, action_size> action{};
    bool valid = false;
    int64_t inference_begin_ns = 0, inference_end_ns = 0;
    StepDepthSample step_depth{};
    std::optional<WalkMemory> walk_next;
    StepTrace step_trace{};
};

// 仅供异步日志：真实返回、采用动作和PD快照，不参与许可或控制计算。
struct RlCapture {
    bool pd_tick = false, applied_valid = false, result_event = false, result_accepted = false;
    uint64_t latest_requested_sequence = 0, rejected_results = 0;
    PolicyResult applied{}, returned{};
    int64_t accepted_ns = 0, result_received_ns = 0, pd_begin_ns = 0, pd_end_ns = 0;
    std::array<float, action_size> action_used{}, target{}, target_unclipped{}, torque_unclipped{},
        torque_clipped{};
    std::array<float, 3> body_gyro{}, body_acc_g{};
    std::array<float, 4> pd_position{};
    std::array<float, 6> pd_velocity{};
    int64_t height_pd_hold_ns = 0;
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

enum class StepReturn { None, Ready, Fallback, Manual };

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
    bool down_ramp_active = false;
    float down_ramp_cap = 0.f;
    bool step_handback = false;
    bool step_wait_center = false;
    bool step_switch_up = false, step_completed = false, step_rearmed = false;
    bool step_ready = false, step_auto = false, step_aborted = false, step_zero_hold = false;
    bool step_visual_trigger = false;
    unsigned step_confirmed_frames = 0;
    unsigned step_levels = 0, step_recoveries = 0;
    unsigned step_wait_ms = 0, step_calm_ms = 0;
    StepReturn step_return = StepReturn::None;
    StepDepthSample step_depth{};
    unsigned step_phase = 0, step_support_ticks = 0; // 连续双侧承重的完整 10 ms 周期数。
    float step_rise_m = 0, step_travel_m = 0;
    uint32_t scenario_phase = 0;
    RlCapture capture{};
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
