// 集中定义板端过程算法使用的机型与检测参数。
#include "control/portable_board/slip.hpp"
#include "control/portable_board/fallen_detection.hpp"
#include "control/portable_board/air_detection.hpp"
#include "control/portable_board/control_condition.hpp"

#include "robot/config/board_parameters.hpp"
#include "robot_calibration.hpp"
#include <cstddef>
#include <type_traits>

template <class T> static void Assign_Board_Parameter(T& to, const T& from) {
    if constexpr (std::is_array_v<T>) {
        for (std::size_t i = 0; i < std::extent_v<T>; ++i)
            Assign_Board_Parameter(to[i], from[i]);
    } else
        to = from;
}

static const fallen_process_param_t default_fallen_process_param = [] {
    fallen_process_param_t value{};
    value.recovery_settle_time = 0.05f;
    value.recovery_len = 0.28f;
    value.recovery_front_angle = 1.45f;
    value.angle_rate = 10.0f;
    value.recovery_angle_rate = 2.0f;
    value.recovery_pitch_tol = 0.6f;
    value.recovery_stall_time = 0.3f;
    value.recovery_retry_max = 5u;
    value.retry_wait = 0.3f;
    value.length_rate = 0.4f;
    value.extend_len = 0.28f;
    value.length_tol = 0.02f;
    value.length_timeout = 1.5f;
    value.front_angle = 1.20f;
    value.normal_swing_window = 1.0f;
    value.rear_angle = -1.42f;
    value.angle_tol = 0.2f;
    value.angle_timeout = 1.5f;
    value.retract_len = 0.15f;
    value.angle_pos_kp = 45.0f;
    value.angle_pos_kd = 15.0f;
    value.angle_speed_kp = 5.0f;
    value.angle_speed_kd = 5.0f;
    value.angle_speed_max = 10.0f;
    value.stable_time = 0.05f;
    value.support_time = 0.4f;
    return value;
}();
thread_local fallen_process_param_t fallen_process_param = default_fallen_process_param;

const fallen_process_param_t& Board_Default_fallen_process_param() {
    return default_fallen_process_param;
}

const machine_spring_cfg_t machine_spring_leg3 = {
    0.05F, 0.45F, 0.1066F, 0.105F, 0.0473512858F, 0.0206288453F, 0.213803F, 0.0103144227F, 0.0525F, 150.0F};

static const machine_gravity_node_t gravity_nodes_big[] = {
    {0.15f, 0.14696847451069225f, 0.06629277864141764f},
    {0.16f, 0.15233205965915383f, 0.06716142047336403f},
    {0.17f, 0.15785793169809365f, 0.06810379284592012f},
    {0.18f, 0.16353393531619057f, 0.06910968094268703f},
    {0.19f, 0.16932790703247946f, 0.07018361703417686f},
    {0.20f, 0.17523986903670066f, 0.07130926798109767f},
    {0.21f, 0.18125438063671734f, 0.07249103737704407f},
    {0.22f, 0.18735804573062775f, 0.07371456640312009f},
    {0.23f, 0.1935440737919919f, 0.07498472177717272f},
    {0.24f, 0.19981164355462372f, 0.07629346564418214f},
    {0.25f, 0.20613804355334314f, 0.07763950669601141f},
    {0.26f, 0.2125254867068889f, 0.07902583438344704f},
    {0.27f, 0.21897323717751446f, 0.08044798692322885f},
    {0.28f, 0.22546613138118995f, 0.08189613177678175f},
    {0.29f, 0.23200655335571885f, 0.08337530089900726f},
    {0.30f, 0.23859429875837357f, 0.08488368158839482f},
    {0.31f, 0.2452153170175142f, 0.08641615416112892f},
};
static const machine_gravity_cfg_t gravity_big = [] {
    machine_gravity_cfg_t value{};
    value.mass = 1.408f;
    value.gravity = 9.81f;
    value.nodes = gravity_nodes_big;
    value.count = sizeof(gravity_nodes_big) / sizeof(gravity_nodes_big[0]);
    return value;
}();

static const machine_cfg_t machine_big = [] {
    machine_cfg_t value{};
    value.name = "big_wheelleg";
    value.rc.deadband_vel = 10u;
    value.rc.deadband_yaw = 20u;
    value.rc.deadband_len = 20u;
    value.rc.vel_max = 3.0f;
    value.rc.vel_max_rev = 3.0f;
    value.rc.yaw_max = 5.0f;
    value.rc.len_init = 0.15f;
    value.rc.len_rate = 1.3f;
    Assign_Board_Parameter(value.lqr.turn_comp, {25.544f, 0.42551f, 0.07113f, 0.2f});
    Assign_Board_Parameter(value.lqr.motion_guard, {MACHINE_MOTION_GUARD_ENABLE, 0.70f, 3.0f});
    Assign_Board_Parameter(value.lqr.reference.leg_trim, {-0.0f, -0.0f});
    value.lqr.reference.pitch_trim = 0.0f * (3.14159265358979323846f / 180.0f);
    value.lqr.reference.yaw_hold = 1u;
    value.lqr.reference.yaw_rate_hold = 1u;
    value.lqr.position_hold.pos_target = 0.17f;
    value.lqr.position_hold.pos_reset_dist = 3.5f;
    value.lqr.position_hold.pos_arm_vel = 0.15f;
    value.lqr.position_hold.pos_leg_tol = 0.15f;
    value.lqr.position_hold.pos_hold = 1u;
    Assign_Board_Parameter(value.lqr.filter.lpf_alpha, {0.6f, 0.6f, 0.01f, 0.30f});
    value.lqr.roll_height.leg_force_min = -10.0f;
    value.lqr.roll_height.length_ref_accel_max = 1.0f;
    value.lqr.roll_height.roll_height_bias_common_max = 150.0f;
    value.lqr.roll_height.roll_height_bias_diff_max = 40.0f;
    Assign_Board_Parameter(value.lqr.roll_height.support_force,
                           {25.544f * 9.81f * 0.5f, 25.544f * 9.81f * 0.5f});
    value.lqr.pd.leg_len[0].kp = 2200.0f;
    value.lqr.pd.leg_len[0].ki = 0.0f;
    value.lqr.pd.leg_len[0].kd = 25000.0f;
    value.lqr.pd.leg_len[0].max_output = 5000.0f;
    value.lqr.pd.leg_len[0].integral_limit = 0.0f;
    value.lqr.pd.leg_len[1].kp = 2200.0f;
    value.lqr.pd.leg_len[1].ki = 0.0f;
    value.lqr.pd.leg_len[1].kd = 25000.0f;
    value.lqr.pd.leg_len[1].max_output = 5000.0f;
    value.lqr.pd.leg_len[1].integral_limit = 0.0f;
    value.lqr.pd.roll.kp = 600.0f;
    value.lqr.pd.roll.ki = 0.0f;
    value.lqr.pd.roll.kd = 100.0f;
    value.lqr.pd.roll.max_output = 5000.0f;
    value.lqr.pd.roll.integral_limit = 0.0f;
    value.lqr.output.wheel_enable = 1u;
    value.lqr.output.leg_swing_enable = 1u;
    value.stair.mode = STAIR_MODE_AUTO;
    value.stair.detection.confirmed = 1u;
    value.stair.detection.minimum_length = 0.3f;
    value.stair.detection.minimum_forward_speed = 0.0f;
    value.stair.detection.angle_threshold = -0.01f;
    value.stair.detection.acceleration_threshold = -60.0f;
    value.stair.detection.acceleration_tau = 0.01f;
    value.stair.detection.confirm_time = 0.005f;
    value.stair.process.confirmed = 1u;
    value.stair.process.angle_rate = 4.0f;
    value.stair.process.angle_tolerance = 0.1f;
    value.stair.process.confirm_time = 0.05f;
    value.stair.process.stall_angle_progress = 0.01f;
    value.stair.process.swing_timeout_ms = 1500u;
    value.stair.process.total_timeout_ms = 3000u;
    value.stair.process.stall_timeout_ms = 300u;
    value.stair.process.wait_ms = 300u;
    value.jump.process.confirmed = 0u;
    value.jump.process.crouch_len = 0.15f;
    value.jump.process.crouch_tol = 0.01f;
    value.jump.process.crouch_hold = 0.03f;
    value.jump.process.thrust_force = 100.0f;
    value.jump.process.thrust_ramp = 25.0f;
    value.jump.process.thrust_len = 0.30f;
    value.jump.process.liftoff_ratio = 0.3f;
    value.jump.process.liftoff_speed = 0.3f;
    value.jump.process.liftoff_time = 0.01f;
    value.jump.process.retract_len = 0.27f;
    value.jump.process.retract_rate = 3.0f;
    value.jump.process.flight_kp = 3000.0f;
    value.jump.process.flight_kd = 60.0f;
    value.jump.process.touchdown_ratio = 0.3f;
    value.jump.process.touchdown_compression = 0.015f;
    value.jump.process.touchdown_speed = 0.5f;
    value.jump.process.touchdown_time = 0.005f;
    value.jump.process.land_len = 0.20f;
    value.jump.process.land_rate = 0.3f;
    value.jump.process.land_time = 0.15f;
    value.jump.process.land_kp = 800.0f;
    value.jump.process.land_kd = 150.0f;
    value.jump.process.angle_kp = 20.0f;
    value.jump.process.angle_kd = 1.5f;
    value.jump.process.angle_torque_max = 10.0f;
    value.jump.process.pitch_max = 0.5f;
    value.jump.process.roll_max = 0.4f;
    value.jump.process.angle_max = 0.8f;
    value.jump.process.crouch_timeout_ms = 1500u;
    value.jump.process.thrust_timeout_ms = 350u;
    value.jump.process.flight_timeout_ms = 600u;
    value.jump.process.handoff_timeout_ms = 300u;
    value.jump.process.total_timeout_ms = 3000u;
    value.jump.process.wait_ms = 300u;
    Assign_Board_Parameter(value.imu.eul_src, {0, 1, 2});
    Assign_Board_Parameter(value.imu.eul_sign, {-1, 1, 1});
    Assign_Board_Parameter(value.imu.gyr_src, {1, 0, 2});
    Assign_Board_Parameter(value.imu.gyr_sign, {-1, 1, 1});
    Assign_Board_Parameter(value.imu.acc_src, {1, 0, 2});
    Assign_Board_Parameter(value.imu.acc_sign, {-1, -1, -1});
    Assign_Board_Parameter(value.imu.quat_src, {1, 0, 2});
    Assign_Board_Parameter(value.imu.quat_sign, {-1, 1, 1});
    Assign_Board_Parameter(value.rl.motor_sign, {1, 1, -1, -1, 1, -1});
    Assign_Board_Parameter(value.rl.motor_zero, {0.0f, 0.0f, 0.0f, 0.0f});
    Assign_Board_Parameter(value.rl.nominal_pos, {-0.604720554f, 0.608324173f, 0.604720554f, -0.608324173f});
    Assign_Board_Parameter(value.rl.position_limit_center,
                           {-0.664720554f, 0.667594582f, 0.664720554f, -0.667594582f});
    value.rl.observation.gyro_scale = 0.25f;
    value.rl.observation.height_scale = 5.0f;
    value.rl.observation.joint_vel_scale = 0.05f;
    value.rl.observation.obs_clip = 100.0f;
    value.rl.observation.velocity_command_scale = 2.0f;
    value.rl.observation.pitch_target_deg = -2.0f;
    value.rl.observation.velocity_command_limit = 3.0f;
    value.rl.observation.yaw_rate_command_limit = 2.0f;
    value.rl.observation.height_command_min = 0.17f;
    value.rl.observation.height_command_max = 0.30f;
    value.rl.torque.pos_scale = 0.5f;
    value.rl.torque.wheel_vel_scale = 10.0f;
    Assign_Board_Parameter(value.rl.torque.p_gains,
                           {
                               20.0f,
                               20.0f,
                               20.0f,
                               20.0f,
                           });
    Assign_Board_Parameter(value.rl.torque.d_gains,
                           {
                               1.0f,
                               1.0f,
                               1.0f,
                               1.0f,
                           });
    Assign_Board_Parameter(value.rl.torque.wheel_gain, {0.1f, 0.1f});
    value.rl.torque.position_limit = 3.14f;
    value.rl.torque.wheel_speed_limit = 150.0f;
    value.rl.torque.leg_torque_limit = MACHINE_DM_OUTPUT_LIMIT_NM;
    value.rl.torque.wheel_torque_limit = 3.9f;
    value.rl.recovery.terminal_gravity_z = -0.1f;
    value.rl.recovery.terminal_ms = 1010u;
    value.rl.timing.action_timeout_ms = 100u;
    value.rl.timing.ready_timeout_ms = 100u;
    value.wheel.dji_gear_ratio = direct::ChassisCalibration::wheel_reduction;
    value.wheel.dji_trq_clamp = direct::ChassisCalibration::wheel_torque_max;
    value.wheel.wheel_r = direct::ChassisCalibration::wheel_radius;
    for (unsigned i = 0; i < 2; ++i)
        value.wheel.dji_sign[i] = {int8_t(direct::ChassisCalibration::wheel_feedback_sign[i]),
                                   int8_t(direct::ChassisCalibration::wheel_output_sign[i])};
    value.wheel.dji_bus = 3;
    value.hip.dm_pos_max = direct::ChassisCalibration::hip_position_max;
    value.hip.dm_vel_max = direct::ChassisCalibration::hip_velocity_max;
    value.hip.dm_trq_max = direct::ChassisCalibration::hip_mit_torque_max;
    value.hip.dm_trq_clamp = direct::ChassisCalibration::hip_torque_limit;
    for (unsigned i = 0; i < 4; ++i)
        value.hip.dm_sign[i] = {int8_t(direct::ChassisCalibration::hip_feedback_sign[i]),
                                int8_t(direct::ChassisCalibration::hip_output_sign[i])};
    Assign_Board_Parameter(value.hip.dm_bus, {1, 1, 1, 1});
    for (unsigned i = 0; i < 4; ++i)
        value.hip.dm_zero[i] = direct::ChassisCalibration::hip_zero[i];
    value.leg.leg_lu = direct::ChassisCalibration::upper_length;
    value.leg.leg_lg = direct::ChassisCalibration::lower_length;
    value.leg.leg_len_min = MACHINE_BIG_LEG_LEN_MIN;
    value.leg.leg_len_max = MACHINE_BIG_LEG_LEN_MAX;
    Assign_Board_Parameter(value.leg.leg_off_phi0, {-0.0f, -0.0f});
    value.compensation.spring = &machine_spring_leg3;
    value.compensation.gravity = &gravity_big;
    value.recovery.fallen_support_angle_range = 0.6f;
    return value;
}();
thread_local const machine_cfg_t* machine = &machine_big;

const machine_cfg_t& Board_Default_Parameters() {
    return machine_big;
}

// 检测器与观测器参数统一归机器人配置，算法不另设默认参数。
static const slip_param_t default_slip_param = [] {
    slip_param_t value{};
    value.p0_velocity = 0.1f;
    value.p0_acceleration = 0.25f;
    value.q_velocity = 0.007f;
    value.q_acceleration = 0.01f;
    value.r_velocity = 0.01f;
    value.r_acceleration = 0.25f;
    value.gate = 3.0f;
    value.gate_min = 0.4f;
    return value;
}();
thread_local slip_param_t slip_param = default_slip_param;

const slip_param_t& Board_Default_slip_param() {
    return default_slip_param;
}

static const fallen_detection_param_t default_fallen_detection_param = [] {
    fallen_detection_param_t value{};
    value.trigger_angle = 55.0f * LEG_PI / 180.0f;
    value.trigger_pitch = 55.0f * LEG_PI / 180.0f;
    value.trigger_time = 0.1f;
    value.pitch_max = 1.0f;
    return value;
}();
thread_local fallen_detection_param_t fallen_detection_param = default_fallen_detection_param;

const fallen_detection_param_t& Board_Default_fallen_detection_param() {
    return default_fallen_detection_param;
}

static const air_param_t default_air_param = [] {
    air_param_t value{};
    value.enabled = 1u;
    value.control_enabled = 1u;
    value.landing_enabled = 1u;
    value.compression_enabled = 1u;
    value.wheel_mass = 0.65f;
    value.force_off = 35.0f;
    value.force_on = 35.0f;
    value.time_off = 0.20f;
    value.time_on = 0.05f;
    value.derivative_tau = 0.01f;
    value.force_tau = 0.01f;
    value.hip_max = 10.0f;
    value.compression_on = 0.03f;
    value.compression_time = 0.1f;
    value.air_min_height = 0.16f;
    return value;
}();
thread_local air_param_t air_param = default_air_param;

const air_param_t& Board_Default_air_param() {
    return default_air_param;
}

static const control_condition_param_t default_control_condition_param = [] {
    control_condition_param_t value{};
    value.body_contact_height = 0.15f;
    value.confirm_time = 0.05f;
    return value;
}();
thread_local control_condition_param_t control_condition_param = default_control_condition_param;

const control_condition_param_t& Board_Default_control_condition_param() {
    return default_control_condition_param;
}
