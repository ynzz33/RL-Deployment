// 与独立的原始 C 配置比较实际生效参数。
#include "robot/config/chassis_config.hpp"
#include <cstring>
#include <iostream>
#include <stdexcept>
extern const machine_cfg_t* const Reference_machine;
extern fallen_process_param_t Reference_fallen_process_param;
extern air_param_t Reference_air_param;
extern slip_param_t Reference_slip_param;
extern fallen_detection_param_t Reference_fallen_detection_param;
extern control_condition_param_t Reference_control_condition_param;

namespace {
unsigned compared = 0;

template <class T, class U> void same(T a, U b, const char* name) {
    ++compared;
    if (a != b) {
        std::cerr << name << ": " << +a << " != " << +b << '\n';
        throw std::runtime_error(name);
    }
}

void same_string(const char* a, const char* b, const char* name) {
    ++compared;
    if (std::strcmp(a, b))
        throw std::runtime_error(name);
}
}

int main() {
    try {
        const auto& a = Board_Default_Parameters();
        const auto& b = *Reference_machine;
        same_string(a.name, b.name, "machine.name");
        same(a.rc.deadband_vel, b.rc.deadband_vel, "machine.rc.deadband_vel");
        same(a.rc.deadband_yaw, b.rc.deadband_yaw, "machine.rc.deadband_yaw");
        same(a.rc.deadband_len, b.rc.deadband_len, "machine.rc.deadband_len");
        same(a.rc.vel_max, b.rc.vel_max, "machine.rc.vel_max");
        same(a.rc.vel_max_rev, b.rc.vel_max_rev, "machine.rc.vel_max_rev");
        same(a.rc.yaw_max, b.rc.yaw_max, "machine.rc.yaw_max");
        same(a.rc.len_init, b.rc.len_init, "machine.rc.len_init");
        same(a.rc.len_rate, b.rc.len_rate, "machine.rc.len_rate");
        same(a.lqr.turn_comp.mass, b.lqr.turn_comp.mass, "machine.lqr.turn_comp.mass");
        same(a.lqr.turn_comp.track, b.lqr.turn_comp.track, "machine.lqr.turn_comp.track");
        same(a.lqr.turn_comp.height_offset,
             b.lqr.turn_comp.height_offset,
             "machine.lqr.turn_comp.height_offset");
        same(a.lqr.turn_comp.gain, b.lqr.turn_comp.gain, "machine.lqr.turn_comp.gain");
        same(a.lqr.motion_guard.enabled, b.lqr.motion_guard.enabled, "machine.lqr.motion_guard.enabled");
        same(a.lqr.motion_guard.budget_fraction,
             b.lqr.motion_guard.budget_fraction,
             "machine.lqr.motion_guard.budget_fraction");
        same(a.lqr.motion_guard.release_rate,
             b.lqr.motion_guard.release_rate,
             "machine.lqr.motion_guard.release_rate");
        for (unsigned i0 = 0; i0 < 2; ++i0) {
            same(
                a.lqr.reference.leg_trim[i0], b.lqr.reference.leg_trim[i0], "machine.lqr.reference.leg_trim");
        }
        same(a.lqr.reference.pitch_trim, b.lqr.reference.pitch_trim, "machine.lqr.reference.pitch_trim");
        same(a.lqr.reference.yaw_hold, b.lqr.reference.yaw_hold, "machine.lqr.reference.yaw_hold");
        same(a.lqr.reference.yaw_rate_hold,
             b.lqr.reference.yaw_rate_hold,
             "machine.lqr.reference.yaw_rate_hold");
        same(a.lqr.position_hold.pos_target,
             b.lqr.position_hold.pos_target,
             "machine.lqr.position_hold.pos_target");
        same(a.lqr.position_hold.pos_reset_dist,
             b.lqr.position_hold.pos_reset_dist,
             "machine.lqr.position_hold.pos_reset_dist");
        same(a.lqr.position_hold.pos_arm_vel,
             b.lqr.position_hold.pos_arm_vel,
             "machine.lqr.position_hold.pos_arm_vel");
        same(a.lqr.position_hold.pos_leg_tol,
             b.lqr.position_hold.pos_leg_tol,
             "machine.lqr.position_hold.pos_leg_tol");
        same(
            a.lqr.position_hold.pos_hold, b.lqr.position_hold.pos_hold, "machine.lqr.position_hold.pos_hold");
        for (unsigned i1 = 0; i1 < 4; ++i1) {
            same(a.lqr.filter.lpf_alpha[i1], b.lqr.filter.lpf_alpha[i1], "machine.lqr.filter.lpf_alpha");
        }
        same(a.lqr.roll_height.leg_force_min,
             b.lqr.roll_height.leg_force_min,
             "machine.lqr.roll_height.leg_force_min");
        same(a.lqr.roll_height.length_ref_accel_max,
             b.lqr.roll_height.length_ref_accel_max,
             "machine.lqr.roll_height.length_ref_accel_max");
        same(a.lqr.roll_height.roll_height_bias_common_max,
             b.lqr.roll_height.roll_height_bias_common_max,
             "machine.lqr.roll_height.roll_height_bias_common_max");
        same(a.lqr.roll_height.roll_height_bias_diff_max,
             b.lqr.roll_height.roll_height_bias_diff_max,
             "machine.lqr.roll_height.roll_height_bias_diff_max");
        for (unsigned i2 = 0; i2 < 2; ++i2) {
            same(a.lqr.roll_height.support_force[i2],
                 b.lqr.roll_height.support_force[i2],
                 "machine.lqr.roll_height.support_force");
        }
        for (unsigned i3 = 0; i3 < 2; ++i3) {
            same(a.lqr.pd.leg_len[i3].kp, b.lqr.pd.leg_len[i3].kp, "machine.lqr.pd.leg_len.kp");
            same(a.lqr.pd.leg_len[i3].ki, b.lqr.pd.leg_len[i3].ki, "machine.lqr.pd.leg_len.ki");
            same(a.lqr.pd.leg_len[i3].kd, b.lqr.pd.leg_len[i3].kd, "machine.lqr.pd.leg_len.kd");
            same(a.lqr.pd.leg_len[i3].max_output,
                 b.lqr.pd.leg_len[i3].max_output,
                 "machine.lqr.pd.leg_len.max_output");
            same(a.lqr.pd.leg_len[i3].integral_limit,
                 b.lqr.pd.leg_len[i3].integral_limit,
                 "machine.lqr.pd.leg_len.integral_limit");
        }
        same(a.lqr.pd.roll.kp, b.lqr.pd.roll.kp, "machine.lqr.pd.roll.kp");
        same(a.lqr.pd.roll.ki, b.lqr.pd.roll.ki, "machine.lqr.pd.roll.ki");
        same(a.lqr.pd.roll.kd, b.lqr.pd.roll.kd, "machine.lqr.pd.roll.kd");
        same(a.lqr.pd.roll.max_output, b.lqr.pd.roll.max_output, "machine.lqr.pd.roll.max_output");
        same(
            a.lqr.pd.roll.integral_limit, b.lqr.pd.roll.integral_limit, "machine.lqr.pd.roll.integral_limit");
        same(a.lqr.output.wheel_enable, b.lqr.output.wheel_enable, "machine.lqr.output.wheel_enable");
        same(a.lqr.output.leg_swing_enable,
             b.lqr.output.leg_swing_enable,
             "machine.lqr.output.leg_swing_enable");
        same(a.stair.mode, b.stair.mode, "machine.stair.mode");
        same(a.stair.detection.confirmed, b.stair.detection.confirmed, "machine.stair.detection.confirmed");
        same(a.stair.detection.minimum_length,
             b.stair.detection.minimum_length,
             "machine.stair.detection.minimum_length");
        same(a.stair.detection.minimum_forward_speed,
             b.stair.detection.minimum_forward_speed,
             "machine.stair.detection.minimum_forward_speed");
        same(a.stair.detection.angle_threshold,
             b.stair.detection.angle_threshold,
             "machine.stair.detection.angle_threshold");
        same(a.stair.detection.acceleration_threshold,
             b.stair.detection.acceleration_threshold,
             "machine.stair.detection.acceleration_threshold");
        same(a.stair.detection.acceleration_tau,
             b.stair.detection.acceleration_tau,
             "machine.stair.detection.acceleration_tau");
        same(a.stair.detection.confirm_time,
             b.stair.detection.confirm_time,
             "machine.stair.detection.confirm_time");
        same(a.stair.process.confirmed, b.stair.process.confirmed, "machine.stair.process.confirmed");
        same(a.stair.process.angle_rate, b.stair.process.angle_rate, "machine.stair.process.angle_rate");
        same(a.stair.process.angle_tolerance,
             b.stair.process.angle_tolerance,
             "machine.stair.process.angle_tolerance");
        same(
            a.stair.process.confirm_time, b.stair.process.confirm_time, "machine.stair.process.confirm_time");
        same(a.stair.process.stall_angle_progress,
             b.stair.process.stall_angle_progress,
             "machine.stair.process.stall_angle_progress");
        same(a.stair.process.swing_timeout_ms,
             b.stair.process.swing_timeout_ms,
             "machine.stair.process.swing_timeout_ms");
        same(a.stair.process.total_timeout_ms,
             b.stair.process.total_timeout_ms,
             "machine.stair.process.total_timeout_ms");
        same(a.stair.process.stall_timeout_ms,
             b.stair.process.stall_timeout_ms,
             "machine.stair.process.stall_timeout_ms");
        same(a.stair.process.wait_ms, b.stair.process.wait_ms, "machine.stair.process.wait_ms");
        same(a.jump.process.confirmed, b.jump.process.confirmed, "machine.jump.process.confirmed");
        same(a.jump.process.crouch_len, b.jump.process.crouch_len, "machine.jump.process.crouch_len");
        same(a.jump.process.crouch_tol, b.jump.process.crouch_tol, "machine.jump.process.crouch_tol");
        same(a.jump.process.crouch_hold, b.jump.process.crouch_hold, "machine.jump.process.crouch_hold");
        same(a.jump.process.thrust_force, b.jump.process.thrust_force, "machine.jump.process.thrust_force");
        same(a.jump.process.thrust_ramp, b.jump.process.thrust_ramp, "machine.jump.process.thrust_ramp");
        same(a.jump.process.thrust_len, b.jump.process.thrust_len, "machine.jump.process.thrust_len");
        same(
            a.jump.process.liftoff_ratio, b.jump.process.liftoff_ratio, "machine.jump.process.liftoff_ratio");
        same(
            a.jump.process.liftoff_speed, b.jump.process.liftoff_speed, "machine.jump.process.liftoff_speed");
        same(a.jump.process.liftoff_time, b.jump.process.liftoff_time, "machine.jump.process.liftoff_time");
        same(a.jump.process.retract_len, b.jump.process.retract_len, "machine.jump.process.retract_len");
        same(a.jump.process.retract_rate, b.jump.process.retract_rate, "machine.jump.process.retract_rate");
        same(a.jump.process.flight_kp, b.jump.process.flight_kp, "machine.jump.process.flight_kp");
        same(a.jump.process.flight_kd, b.jump.process.flight_kd, "machine.jump.process.flight_kd");
        same(a.jump.process.touchdown_ratio,
             b.jump.process.touchdown_ratio,
             "machine.jump.process.touchdown_ratio");
        same(a.jump.process.touchdown_compression,
             b.jump.process.touchdown_compression,
             "machine.jump.process.touchdown_compression");
        same(a.jump.process.touchdown_speed,
             b.jump.process.touchdown_speed,
             "machine.jump.process.touchdown_speed");
        same(a.jump.process.touchdown_time,
             b.jump.process.touchdown_time,
             "machine.jump.process.touchdown_time");
        same(a.jump.process.land_len, b.jump.process.land_len, "machine.jump.process.land_len");
        same(a.jump.process.land_rate, b.jump.process.land_rate, "machine.jump.process.land_rate");
        same(a.jump.process.land_time, b.jump.process.land_time, "machine.jump.process.land_time");
        same(a.jump.process.land_kp, b.jump.process.land_kp, "machine.jump.process.land_kp");
        same(a.jump.process.land_kd, b.jump.process.land_kd, "machine.jump.process.land_kd");
        same(a.jump.process.angle_kp, b.jump.process.angle_kp, "machine.jump.process.angle_kp");
        same(a.jump.process.angle_kd, b.jump.process.angle_kd, "machine.jump.process.angle_kd");
        same(a.jump.process.angle_torque_max,
             b.jump.process.angle_torque_max,
             "machine.jump.process.angle_torque_max");
        same(a.jump.process.pitch_max, b.jump.process.pitch_max, "machine.jump.process.pitch_max");
        same(a.jump.process.roll_max, b.jump.process.roll_max, "machine.jump.process.roll_max");
        same(a.jump.process.angle_max, b.jump.process.angle_max, "machine.jump.process.angle_max");
        same(a.jump.process.crouch_timeout_ms,
             b.jump.process.crouch_timeout_ms,
             "machine.jump.process.crouch_timeout_ms");
        same(a.jump.process.thrust_timeout_ms,
             b.jump.process.thrust_timeout_ms,
             "machine.jump.process.thrust_timeout_ms");
        same(a.jump.process.flight_timeout_ms,
             b.jump.process.flight_timeout_ms,
             "machine.jump.process.flight_timeout_ms");
        same(a.jump.process.handoff_timeout_ms,
             b.jump.process.handoff_timeout_ms,
             "machine.jump.process.handoff_timeout_ms");
        same(a.jump.process.total_timeout_ms,
             b.jump.process.total_timeout_ms,
             "machine.jump.process.total_timeout_ms");
        same(a.jump.process.wait_ms, b.jump.process.wait_ms, "machine.jump.process.wait_ms");
        for (unsigned i4 = 0; i4 < 3; ++i4) {
            same(a.imu.eul_src[i4], b.imu.eul_src[i4], "machine.imu.eul_src");
        }
        for (unsigned i5 = 0; i5 < 3; ++i5) {
            same(a.imu.eul_sign[i5], b.imu.eul_sign[i5], "machine.imu.eul_sign");
        }
        for (unsigned i6 = 0; i6 < 3; ++i6) {
            same(a.imu.gyr_src[i6], b.imu.gyr_src[i6], "machine.imu.gyr_src");
        }
        for (unsigned i7 = 0; i7 < 3; ++i7) {
            same(a.imu.gyr_sign[i7], b.imu.gyr_sign[i7], "machine.imu.gyr_sign");
        }
        for (unsigned i8 = 0; i8 < 3; ++i8) {
            same(a.imu.acc_src[i8], b.imu.acc_src[i8], "machine.imu.acc_src");
        }
        for (unsigned i9 = 0; i9 < 3; ++i9) {
            same(a.imu.acc_sign[i9], b.imu.acc_sign[i9], "machine.imu.acc_sign");
        }
        for (unsigned i10 = 0; i10 < 3; ++i10) {
            same(a.imu.quat_src[i10], b.imu.quat_src[i10], "machine.imu.quat_src");
        }
        for (unsigned i11 = 0; i11 < 3; ++i11) {
            same(a.imu.quat_sign[i11], b.imu.quat_sign[i11], "machine.imu.quat_sign");
        }
        for (unsigned i12 = 0; i12 < 6; ++i12) {
            same(a.rl.motor_sign[i12], b.rl.motor_sign[i12], "machine.rl.motor_sign");
        }
        for (unsigned i13 = 0; i13 < 4; ++i13) {
            same(a.rl.motor_zero[i13], b.rl.motor_zero[i13], "machine.rl.motor_zero");
        }
        for (unsigned i14 = 0; i14 < 4; ++i14) {
            same(a.rl.nominal_pos[i14], b.rl.nominal_pos[i14], "machine.rl.nominal_pos");
        }
        for (unsigned i15 = 0; i15 < 4; ++i15) {
            same(a.rl.position_limit_center[i15],
                 b.rl.position_limit_center[i15],
                 "machine.rl.position_limit_center");
        }
        same(a.rl.observation.gyro_scale, b.rl.observation.gyro_scale, "machine.rl.observation.gyro_scale");
        same(a.rl.observation.height_scale,
             b.rl.observation.height_scale,
             "machine.rl.observation.height_scale");
        same(a.rl.observation.joint_vel_scale,
             b.rl.observation.joint_vel_scale,
             "machine.rl.observation.joint_vel_scale");
        same(a.rl.observation.obs_clip, b.rl.observation.obs_clip, "machine.rl.observation.obs_clip");
        same(a.rl.observation.velocity_command_scale,
             b.rl.observation.velocity_command_scale,
             "machine.rl.observation.velocity_command_scale");
        same(a.rl.observation.pitch_target_deg,
             b.rl.observation.pitch_target_deg,
             "machine.rl.observation.pitch_target_deg");
        same(a.rl.observation.velocity_command_limit,
             b.rl.observation.velocity_command_limit,
             "machine.rl.observation.velocity_command_limit");
        same(a.rl.observation.yaw_rate_command_limit,
             b.rl.observation.yaw_rate_command_limit,
             "machine.rl.observation.yaw_rate_command_limit");
        same(a.rl.observation.height_command_min,
             b.rl.observation.height_command_min,
             "machine.rl.observation.height_command_min");
        same(a.rl.observation.height_command_max,
             b.rl.observation.height_command_max,
             "machine.rl.observation.height_command_max");
        same(a.rl.torque.pos_scale, b.rl.torque.pos_scale, "machine.rl.torque.pos_scale");
        same(a.rl.torque.wheel_vel_scale, b.rl.torque.wheel_vel_scale, "machine.rl.torque.wheel_vel_scale");
        for (unsigned i16 = 0; i16 < 4; ++i16) {
            same(a.rl.torque.p_gains[i16], b.rl.torque.p_gains[i16], "machine.rl.torque.p_gains");
        }
        for (unsigned i17 = 0; i17 < 4; ++i17) {
            same(a.rl.torque.d_gains[i17], b.rl.torque.d_gains[i17], "machine.rl.torque.d_gains");
        }
        for (unsigned i18 = 0; i18 < 2; ++i18) {
            same(a.rl.torque.wheel_gain[i18], b.rl.torque.wheel_gain[i18], "machine.rl.torque.wheel_gain");
        }
        same(a.rl.torque.position_limit, b.rl.torque.position_limit, "machine.rl.torque.position_limit");
        same(a.rl.torque.wheel_speed_limit,
             b.rl.torque.wheel_speed_limit,
             "machine.rl.torque.wheel_speed_limit");
        same(
            a.rl.torque.leg_torque_limit, b.rl.torque.leg_torque_limit, "machine.rl.torque.leg_torque_limit");
        same(a.rl.torque.wheel_torque_limit,
             b.rl.torque.wheel_torque_limit,
             "machine.rl.torque.wheel_torque_limit");
        same(a.rl.recovery.terminal_gravity_z,
             b.rl.recovery.terminal_gravity_z,
             "machine.rl.recovery.terminal_gravity_z");
        same(a.rl.recovery.terminal_ms, b.rl.recovery.terminal_ms, "machine.rl.recovery.terminal_ms");
        same(a.rl.timing.action_timeout_ms,
             b.rl.timing.action_timeout_ms,
             "machine.rl.timing.action_timeout_ms");
        same(
            a.rl.timing.ready_timeout_ms, b.rl.timing.ready_timeout_ms, "machine.rl.timing.ready_timeout_ms");
        same(a.wheel.dji_gear_ratio, b.wheel.dji_gear_ratio, "machine.wheel.dji_gear_ratio");
        same(a.wheel.dji_trq_clamp, b.wheel.dji_trq_clamp, "machine.wheel.dji_trq_clamp");
        same(a.wheel.wheel_r, b.wheel.wheel_r, "machine.wheel.wheel_r");
        for (unsigned i19 = 0; i19 < MACHINE_WHEEL_NUM; ++i19) {
            same(a.wheel.dji_sign[i19].fb, b.wheel.dji_sign[i19].fb, "machine.wheel.dji_sign.fb");
            same(a.wheel.dji_sign[i19].out, b.wheel.dji_sign[i19].out, "machine.wheel.dji_sign.out");
        }
        same(a.wheel.dji_bus, b.wheel.dji_bus, "machine.wheel.dji_bus");
        same(a.hip.dm_pos_max, b.hip.dm_pos_max, "machine.hip.dm_pos_max");
        same(a.hip.dm_vel_max, b.hip.dm_vel_max, "machine.hip.dm_vel_max");
        same(a.hip.dm_trq_max, 54.f, "Jetson MIT T_MAX");
        same(b.hip.dm_trq_max, 40.f, "original board MIT T_MAX");
        same(a.hip.dm_trq_clamp, b.hip.dm_trq_clamp, "machine.hip.dm_trq_clamp");
        for (unsigned i20 = 0; i20 < MACHINE_LEG_NUM; ++i20) {
            same(a.hip.dm_sign[i20].fb, b.hip.dm_sign[i20].fb, "machine.hip.dm_sign.fb");
            same(a.hip.dm_sign[i20].out, b.hip.dm_sign[i20].out, "machine.hip.dm_sign.out");
        }
        for (unsigned i21 = 0; i21 < MACHINE_LEG_NUM; ++i21) {
            same(a.hip.dm_bus[i21], b.hip.dm_bus[i21], "machine.hip.dm_bus");
        }
        for (unsigned i22 = 0; i22 < MACHINE_LEG_NUM; ++i22) {
            same(a.hip.dm_zero[i22], b.hip.dm_zero[i22], "machine.hip.dm_zero");
        }
        same(a.leg.leg_lu, b.leg.leg_lu, "machine.leg.leg_lu");
        same(a.leg.leg_lg, b.leg.leg_lg, "machine.leg.leg_lg");
        same(a.leg.leg_len_min, b.leg.leg_len_min, "machine.leg.leg_len_min");
        same(a.leg.leg_len_max, b.leg.leg_len_max, "machine.leg.leg_len_max");
        for (unsigned i23 = 0; i23 < 2; ++i23) {
            same(a.leg.leg_off_phi0[i23], b.leg.leg_off_phi0[i23], "machine.leg.leg_off_phi0");
        }
        same(
            bool(a.compensation.spring), bool(b.compensation.spring), "machine.compensation.spring presence");
        if (a.compensation.spring && b.compensation.spring) {
            same((*a.compensation.spring).len_min,
                 (*b.compensation.spring).len_min,
                 "machine.compensation.spring.len_min");
            same((*a.compensation.spring).len_max,
                 (*b.compensation.spring).len_max,
                 "machine.compensation.spring.len_max");
            same((*a.compensation.spring).bar_sum_sq,
                 (*b.compensation.spring).bar_sum_sq,
                 "machine.compensation.spring.bar_sum_sq");
            same((*a.compensation.spring).bar_prod2,
                 (*b.compensation.spring).bar_prod2,
                 "machine.compensation.spring.bar_prod2");
            same((*a.compensation.spring).anchor_sum_sq,
                 (*b.compensation.spring).anchor_sum_sq,
                 "machine.compensation.spring.anchor_sum_sq");
            same((*a.compensation.spring).anchor_prod2,
                 (*b.compensation.spring).anchor_prod2,
                 "machine.compensation.spring.anchor_prod2");
            same((*a.compensation.spring).phase,
                 (*b.compensation.spring).phase,
                 "machine.compensation.spring.phase");
            same((*a.compensation.spring).numerator_scale,
                 (*b.compensation.spring).numerator_scale,
                 "machine.compensation.spring.numerator_scale");
            same((*a.compensation.spring).denominator_scale,
                 (*b.compensation.spring).denominator_scale,
                 "machine.compensation.spring.denominator_scale");
            same((*a.compensation.spring).force_n,
                 (*b.compensation.spring).force_n,
                 "machine.compensation.spring.force_n");
        }
        same(bool(a.compensation.gravity),
             bool(b.compensation.gravity),
             "machine.compensation.gravity presence");
        if (a.compensation.gravity && b.compensation.gravity) {
            same((*a.compensation.gravity).mass,
                 (*b.compensation.gravity).mass,
                 "machine.compensation.gravity.mass");
            same((*a.compensation.gravity).gravity,
                 (*b.compensation.gravity).gravity,
                 "machine.compensation.gravity.gravity");
            for (unsigned i24 = 0; i24 < (*a.compensation.gravity).count; ++i24) {
                same((*a.compensation.gravity).nodes[i24].length,
                     (*b.compensation.gravity).nodes[i24].length,
                     "machine.compensation.gravity.nodes.length");
                same((*a.compensation.gravity).nodes[i24].offset,
                     (*b.compensation.gravity).nodes[i24].offset,
                     "machine.compensation.gravity.nodes.offset");
                same((*a.compensation.gravity).nodes[i24].radius,
                     (*b.compensation.gravity).nodes[i24].radius,
                     "machine.compensation.gravity.nodes.radius");
            }
            same((*a.compensation.gravity).count,
                 (*b.compensation.gravity).count,
                 "machine.compensation.gravity.count");
        }
        same(a.recovery.fallen_support_angle_range,
             b.recovery.fallen_support_angle_range,
             "machine.recovery.fallen_support_angle_range");
        same((Board_Default_fallen_process_param()).recovery_settle_time,
             Reference_fallen_process_param.recovery_settle_time,
             "fallen_process_param_t.recovery_settle_time");
        same((Board_Default_fallen_process_param()).recovery_len,
             Reference_fallen_process_param.recovery_len,
             "fallen_process_param_t.recovery_len");
        same((Board_Default_fallen_process_param()).recovery_front_angle,
             Reference_fallen_process_param.recovery_front_angle,
             "fallen_process_param_t.recovery_front_angle");
        same((Board_Default_fallen_process_param()).angle_rate,
             Reference_fallen_process_param.angle_rate,
             "fallen_process_param_t.angle_rate");
        same((Board_Default_fallen_process_param()).recovery_angle_rate,
             Reference_fallen_process_param.recovery_angle_rate,
             "fallen_process_param_t.recovery_angle_rate");
        same((Board_Default_fallen_process_param()).recovery_pitch_tol,
             Reference_fallen_process_param.recovery_pitch_tol,
             "fallen_process_param_t.recovery_pitch_tol");
        same((Board_Default_fallen_process_param()).recovery_stall_time,
             Reference_fallen_process_param.recovery_stall_time,
             "fallen_process_param_t.recovery_stall_time");
        same((Board_Default_fallen_process_param()).recovery_retry_max,
             Reference_fallen_process_param.recovery_retry_max,
             "fallen_process_param_t.recovery_retry_max");
        same((Board_Default_fallen_process_param()).retry_wait,
             Reference_fallen_process_param.retry_wait,
             "fallen_process_param_t.retry_wait");
        same((Board_Default_fallen_process_param()).length_rate,
             Reference_fallen_process_param.length_rate,
             "fallen_process_param_t.length_rate");
        same((Board_Default_fallen_process_param()).extend_len,
             Reference_fallen_process_param.extend_len,
             "fallen_process_param_t.extend_len");
        same((Board_Default_fallen_process_param()).length_tol,
             Reference_fallen_process_param.length_tol,
             "fallen_process_param_t.length_tol");
        same((Board_Default_fallen_process_param()).length_timeout,
             Reference_fallen_process_param.length_timeout,
             "fallen_process_param_t.length_timeout");
        same((Board_Default_fallen_process_param()).front_angle,
             Reference_fallen_process_param.front_angle,
             "fallen_process_param_t.front_angle");
        same((Board_Default_fallen_process_param()).normal_swing_window,
             Reference_fallen_process_param.normal_swing_window,
             "fallen_process_param_t.normal_swing_window");
        same((Board_Default_fallen_process_param()).rear_angle,
             Reference_fallen_process_param.rear_angle,
             "fallen_process_param_t.rear_angle");
        same((Board_Default_fallen_process_param()).angle_tol,
             Reference_fallen_process_param.angle_tol,
             "fallen_process_param_t.angle_tol");
        same((Board_Default_fallen_process_param()).angle_timeout,
             Reference_fallen_process_param.angle_timeout,
             "fallen_process_param_t.angle_timeout");
        same((Board_Default_fallen_process_param()).retract_len,
             Reference_fallen_process_param.retract_len,
             "fallen_process_param_t.retract_len");
        same((Board_Default_fallen_process_param()).angle_pos_kp,
             Reference_fallen_process_param.angle_pos_kp,
             "fallen_process_param_t.angle_pos_kp");
        same((Board_Default_fallen_process_param()).angle_pos_kd,
             Reference_fallen_process_param.angle_pos_kd,
             "fallen_process_param_t.angle_pos_kd");
        same((Board_Default_fallen_process_param()).angle_speed_kp,
             Reference_fallen_process_param.angle_speed_kp,
             "fallen_process_param_t.angle_speed_kp");
        same((Board_Default_fallen_process_param()).angle_speed_kd,
             Reference_fallen_process_param.angle_speed_kd,
             "fallen_process_param_t.angle_speed_kd");
        same((Board_Default_fallen_process_param()).angle_speed_max,
             Reference_fallen_process_param.angle_speed_max,
             "fallen_process_param_t.angle_speed_max");
        same((Board_Default_fallen_process_param()).stable_time,
             Reference_fallen_process_param.stable_time,
             "fallen_process_param_t.stable_time");
        same((Board_Default_fallen_process_param()).support_time,
             Reference_fallen_process_param.support_time,
             "fallen_process_param_t.support_time");
        same((Board_Default_air_param()).enabled, Reference_air_param.enabled, "air_param_t.enabled");
        same((Board_Default_air_param()).control_enabled,
             Reference_air_param.control_enabled,
             "air_param_t.control_enabled");
        same((Board_Default_air_param()).landing_enabled,
             Reference_air_param.landing_enabled,
             "air_param_t.landing_enabled");
        same((Board_Default_air_param()).compression_enabled,
             Reference_air_param.compression_enabled,
             "air_param_t.compression_enabled");
        same(
            (Board_Default_air_param()).wheel_mass, Reference_air_param.wheel_mass, "air_param_t.wheel_mass");
        same((Board_Default_air_param()).force_off, Reference_air_param.force_off, "air_param_t.force_off");
        same((Board_Default_air_param()).force_on, Reference_air_param.force_on, "air_param_t.force_on");
        same((Board_Default_air_param()).time_off, Reference_air_param.time_off, "air_param_t.time_off");
        same((Board_Default_air_param()).time_on, Reference_air_param.time_on, "air_param_t.time_on");
        same((Board_Default_air_param()).derivative_tau,
             Reference_air_param.derivative_tau,
             "air_param_t.derivative_tau");
        same((Board_Default_air_param()).force_tau, Reference_air_param.force_tau, "air_param_t.force_tau");
        same((Board_Default_air_param()).hip_max, Reference_air_param.hip_max, "air_param_t.hip_max");
        same((Board_Default_air_param()).compression_on,
             Reference_air_param.compression_on,
             "air_param_t.compression_on");
        same((Board_Default_air_param()).compression_time,
             Reference_air_param.compression_time,
             "air_param_t.compression_time");
        same((Board_Default_air_param()).air_min_height,
             Reference_air_param.air_min_height,
             "air_param_t.air_min_height");
        same((Board_Default_slip_param()).p0_velocity,
             Reference_slip_param.p0_velocity,
             "slip_param_t.p0_velocity");
        same((Board_Default_slip_param()).p0_acceleration,
             Reference_slip_param.p0_acceleration,
             "slip_param_t.p0_acceleration");
        same((Board_Default_slip_param()).q_velocity,
             Reference_slip_param.q_velocity,
             "slip_param_t.q_velocity");
        same((Board_Default_slip_param()).q_acceleration,
             Reference_slip_param.q_acceleration,
             "slip_param_t.q_acceleration");
        same((Board_Default_slip_param()).r_velocity,
             Reference_slip_param.r_velocity,
             "slip_param_t.r_velocity");
        same((Board_Default_slip_param()).r_acceleration,
             Reference_slip_param.r_acceleration,
             "slip_param_t.r_acceleration");
        same((Board_Default_slip_param()).gate, Reference_slip_param.gate, "slip_param_t.gate");
        same((Board_Default_slip_param()).gate_min, Reference_slip_param.gate_min, "slip_param_t.gate_min");
        same((Board_Default_fallen_detection_param()).trigger_angle,
             Reference_fallen_detection_param.trigger_angle,
             "fallen_detection_param_t.trigger_angle");
        same((Board_Default_fallen_detection_param()).trigger_pitch,
             Reference_fallen_detection_param.trigger_pitch,
             "fallen_detection_param_t.trigger_pitch");
        same((Board_Default_fallen_detection_param()).trigger_time,
             Reference_fallen_detection_param.trigger_time,
             "fallen_detection_param_t.trigger_time");
        same((Board_Default_fallen_detection_param()).pitch_max,
             Reference_fallen_detection_param.pitch_max,
             "fallen_detection_param_t.pitch_max");
        same((Board_Default_control_condition_param()).body_contact_height,
             Reference_control_condition_param.body_contact_height,
             "control_condition_param_t.body_contact_height");
        same((Board_Default_control_condition_param()).confirm_time,
             Reference_control_condition_param.confirm_time,
             "control_condition_param_t.confirm_time");
        std::cout << "PASS " << compared << " configuration checks including independent MIT T_MAX\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
