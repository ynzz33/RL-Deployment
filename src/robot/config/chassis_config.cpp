#include "chassis_config.hpp"
#include <algorithm>

namespace direct::control {
// 原机型配置的 C++ 视图；参数值统一来自 board_parameters.cpp，不另设一套默认值。
RlConfig::RlConfig() {
    const auto& p = Board_Default_Parameters().rl;
    std::copy_n(p.motor_sign, 6, signs.begin());
    std::copy_n(p.motor_zero, 4, zero.begin());
    std::copy_n(p.nominal_pos, 4, nominal.begin());
    std::copy_n(p.position_limit_center, 4, reference.begin());
    std::copy_n(p.torque.p_gains, 4, kp.begin());
    std::copy_n(p.torque.d_gains, 4, kd.begin());
    std::copy_n(p.torque.wheel_gain, 2, wheel_kp.begin());
    position_scale = p.torque.pos_scale;
    position_limit = p.torque.position_limit;
    wheel_scale = p.torque.wheel_vel_scale;
    wheel_speed_limit = p.torque.wheel_speed_limit;
    wheel_torque_limit = p.torque.wheel_torque_limit;
    pitch_target = p.observation.pitch_target_deg * pi / 180;
    gyro_scale = p.observation.gyro_scale;
    joint_velocity_scale = p.observation.joint_vel_scale;
    velocity_scale = p.observation.velocity_command_scale;
    height_scale = p.observation.height_scale;
    velocity_limit = p.observation.velocity_command_limit;
    yaw_limit = p.observation.yaw_rate_command_limit;
    min_height = p.observation.height_command_min;
    max_height = p.observation.height_command_max;
    observation_clip = p.observation.obs_clip;
    terminal_gravity_z = p.recovery.terminal_gravity_z;
    terminal_timeout_ns = int64_t(p.recovery.terminal_ms) * 1000000;
    action_timeout_ns = int64_t(p.timing.action_timeout_ms) * 1000000;
    ready_timeout_ns = int64_t(p.timing.ready_timeout_ms) * 1000000;
}

static_assert(ChassisConfig::dt == MACHINE_TICK_DT && ChassisConfig::rl_divisor == MACHINE_RL_CTRL_DIV &&
              ChassisConfig::policy_divisor == MACHINE_POLICY_DIV);
}
