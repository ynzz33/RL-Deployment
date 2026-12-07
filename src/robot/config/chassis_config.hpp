#pragma once
#include <array>
#include <cstdint>
#include <cmath>
#include "robot_calibration.hpp"
#include "board_parameters.hpp"
#include "control/portable_board/air_detection.hpp"
#include "control/portable_board/control_condition.hpp"
#include "control/portable_board/slip.hpp"
#include "control/portable_board/rl_types.hpp"

namespace direct::control {
inline constexpr float pi = 3.14159265358979323846f;
inline constexpr unsigned action_size = 6;
inline constexpr unsigned observation_size = 25;
inline constexpr unsigned history_frames = 5;
inline constexpr unsigned history_size = observation_size * history_frames;

// Existing Jetson Jump5200 selector constants, now part of direct config.
struct JumpPolicyConfig {
    float force_threshold=35.0f,velocity_scale_ratio=1.5f,height_target=0.22f,height_scale=5.0f;
    uint64_t feedback_gap_us=100000,takeoff_confirm_us=30000,landing_buffer_us=80000,total_timeout_us=1400000;
};
struct RlConfig {
    RlConfig();
    JumpPolicyConfig jump_policy{};
    bool jump_model_available=false;
    std::array<int, 6> signs{};
    std::array<float, 4> zero{};
    std::array<float, 4> nominal{},reference{},kp{},kd{};
    std::array<float, 2> wheel_kp{};
    float position_scale=0,position_limit=0,wheel_scale=0,wheel_speed_limit=0,wheel_torque_limit=0;
    float pitch_target=0,gyro_scale=0,joint_velocity_scale=0,velocity_scale=0,height_scale=0;
    float velocity_limit=0,yaw_limit=0,min_height=0,max_height=0;
    float action_clip=RL_ACTION_CLIP,observation_clip=0,gyro_x_cutoff=8;
    float terminal_gravity_z=0;
    int64_t action_timeout_ns=0,ready_timeout_ns=0,terminal_timeout_ns=0;
};
using LqrConfig = machine_lqr_cfg_t;
// Old-car machine_big.lqr.pd.leg_len and jump.angle PD, expressed in SI units.
// Original leg-length D=25000 multiplies the 0.001s base period -> 25 N s/m.
// These are task-space axial force/swing torque limits, not hip torque limits.
struct GeometryPdConfig {
    float target_length_min=0.18f, target_length_max=0.28f;
    float target_angle_center=0;
    float target_angle_max=10.0f*pi/180.0f;
    bool contains_angle(float angle)const{
        return std::isfinite(angle)&&std::abs(std::remainder(angle-target_angle_center,2*pi))<=target_angle_max;
    }
};
struct ChassisConfig {
    static constexpr float hip_torque_limit = ChassisCalibration::hip_torque_max;
    static constexpr float dt = 0.001f;
    static constexpr unsigned rl_divisor = 5, policy_divisor = 10;
    float upper_length = ChassisCalibration::upper_length, lower_length = ChassisCalibration::lower_length;
    std::array<float, 2> leg_angle_offset{Board_Default_Parameters().leg.leg_off_phi0[0],Board_Default_Parameters().leg.leg_off_phi0[1]};
    float min_leg_length=Board_Default_Parameters().leg.leg_len_min,max_leg_length=Board_Default_Parameters().leg.leg_len_max;
    float hip_position_period = 2 * ChassisCalibration::hip_position_max;
    float wheel_reduction = ChassisCalibration::wheel_reduction;
    float wheel_torque_limit = ChassisCalibration::wheel_torque_max;
    std::array<int, 4> hip_output_sign = ChassisCalibration::hip_output_sign;
    std::array<int, 2> wheel_output_sign = ChassisCalibration::wheel_output_sign;
    imu_cfg_t imu=Board_Default_Parameters().imu;
    RlConfig rl{};
    LqrConfig lqr=Board_Default_Parameters().lqr;
    machine_rc_cfg_t rc=Board_Default_Parameters().rc;
    machine_stair_cfg_t stair=Board_Default_Parameters().stair;
    machine_jump_cfg_t jump=Board_Default_Parameters().jump;
    machine_compensation_cfg_t compensation=Board_Default_Parameters().compensation;
    machine_recovery_cfg_t recovery=Board_Default_Parameters().recovery;
    fallen_process_param_t recovery_process=Board_Default_fallen_process_param();
    fallen_detection_param_t fallen=Board_Default_fallen_detection_param();
    air_param_t air=Board_Default_air_param();
    control_condition_param_t condition=Board_Default_control_condition_param();
    slip_param_t slip=Board_Default_slip_param();
    bool spring_compensation=true,gravity_compensation=true;
    bool ground_recovery=true,inverted_recovery=true;
    GeometryPdConfig geometry_pd{};
    // User confirmed all feedback deadlines at 200 ms, 2026-12-02.
    int64_t imu_timeout_ns = 200000000;
    int64_t remote_timeout_ns = 200000000;
    int64_t active_dm_timeout_ns = 200000000;
    int64_t dji_timeout_ns = 200000000;
};
}
