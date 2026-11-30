/* 6125：极性检查，48路、LPUART1后台发送；6124布局在下方保留。 */
#include "vofa_debug.h"
#include "joint_sysid.h"
#include "robot_state.h"
#include "machine_config.h"
#include "Vofa_send.h"
#include "jetson_protocol.h"
#include "mono_ns.h"
#include "can_bus.h"
#include "dm.h"
#include "dr16.h"
#include "control_condition.h"
#include "fallen_process.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dma_cache.h"
#include "jetson_usb.h"
#include <math.h>
#include <string.h>

#if SYSID_VOFA_CAPTURE_ENABLE
#include "vofa_sysid_capture.inc"
#endif

#if 0 /* 6124：自起后退诊断，按需手动恢复。 */
void Vofa_Debug_Send(const control_frame_t *frame)
{
    static float dbg[48];
    static uint32_t sequence;
    uint32_t crc;
    taskENTER_CRITICAL();
    memset(dbg, 0, sizeof(dbg));
    dbg[0] = (float)((frame->imu.online ? 1u : 0u) | (frame->rc.online ? 2u : 0u));
    dbg[0] += (float)(Can_Bus_State(1u) == CAN_BUS_STATE_RECOVERING ? 4u : 0u);
    dbg[0] += (float)(Can_Bus_State(1u) == CAN_BUS_STATE_DEAD ? 8u : 0u);
    dbg[1] = (float)((robot_state.motor_enabled ? 1u : 0u) | (torque_output_enabled ? 2u : 0u) |
                     (output_task_lqr_engaged() ? 4u : 0u) | (output_task_rl_engaged() ? 8u : 0u) |
                     (output_debug_dm_sent ? 16u : 0u));
    dbg[2] = (float)ctrl_fault;
    dbg[3] = (float)sequence;
    sequence = (sequence + 1u) & 0x00ffffffu;
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        dbg[4u + i * 4u] = frame->motor_pos[i];
        dbg[5u + i * 4u] = frame->motor_vel[i];
        dbg[6u + i * 4u] = frame->joint_torque[i];
        dbg[7u + i * 4u] = output_dm_torque_nm[i];
        dbg[20u + i] = frame->compensation.spring.delta_dm[i];
    }
    dbg[24] = (float)ctrl_strategy;
    dbg[25] = (float)((frame->motor_valid ? 1u : 0u) | (frame->joint_ready ? 2u : 0u) |
                     (frame->left.output.valid ? 4u : 0u) | (frame->right.output.valid ? 8u : 0u) |
                     (joint_sysid_debug.within_tolerance ? 16u : 0u) |
                     (joint_sysid_debug.collecting ? 32u : 0u) | (joint_sysid_debug.saturated ? 64u : 0u));
    /* bit8~23：LF/LR/RF/RR原始状态码各4位，保留瞬时故障与确认延时证据。 */
    uint32_t motor_states = 0u;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i)
    {
        motor_states |= ((uint32_t)dm_motor_feedback[i].err_raw & 0x0fu) << (8u + 4u * i);
    }
    dbg[25] += (float)motor_states;
#if SYSID_TEST_MODE == SYSID_GAS_SPRING && SYSID_GAS_DIRECTION == SYSID_EXTEND
    dbg[25] += 128.0f; /* bit7：伸腿；收腿为0。 */
#endif
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    if (joint_sysid_debug.target_length_speed > 0.0f) { dbg[25] = (float)((uint32_t)dbg[25] | 128u); }
#endif
    dbg[26] = (float)joint_sysid_debug.point;
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    dbg[27] = joint_sysid_debug.target_length_speed;
#elif SYSID_TEST_MODE == SYSID_GAS_SPRING
    dbg[27] = (float)joint_sysid_debug.stable_elapsed_ms;
#else
    dbg[27] = joint_sysid_debug.swing_speed_target;
#endif
    dbg[28] = joint_sysid_debug.target_length[0];
    dbg[29] = joint_sysid_debug.target_length[1];
    dbg[30] = (float)joint_sysid_debug.elapsed_ms;
    dbg[31] = (float)joint_sysid_debug.phase;
    dbg[32] = (float)joint_sysid_debug.reason;
    dbg[33] = (float)joint_sysid_debug.trial;
    dbg[34] = joint_sysid_debug.actual_angle[0];
    dbg[35] = joint_sysid_debug.actual_angle[1];
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    dbg[34] = joint_sysid_debug.integral_force[0];
    dbg[35] = joint_sysid_debug.integral_force[1];
    dbg[38] = 6121.0f;
#elif SYSID_TEST_MODE == SYSID_GAS_SPRING
    dbg[34] = joint_sysid_debug.integral_force[0];
    dbg[35] = joint_sysid_debug.integral_force[1];
    dbg[38] = 6120.0f;
#else
    dbg[28] = joint_sysid_debug.swing_travel; /* rad，非目标腿长 */
    dbg[29] = 1.0f; /* 被测侧：0左/1右，旧机算法固定右腿 */
    dbg[38] = 6119.0f;
#endif
    /* 6124覆盖旧辨识布局；缓存需结合状态和有效标志解释。 */
    for (uint8_t i = 0u; i < 4u; i++) { dbg[26u + i] = frame->compensation.gravity.delta_dm[i]; }
    dbg[30] = leg_balance.F[0];
    dbg[31] = leg_balance.F[1];
    dbg[32] = leg_balance.length_ramp[0].out;
    dbg[33] = leg_balance.length_ramp[1].out;
    dbg[34] = frame->left.output.virtual_leg_length;
    dbg[35] = frame->right.output.virtual_leg_length;
    dbg[36] = lqr_state.roll;
    dbg[37] = lqr_state.roll_rate;
    dbg[38] = lqr_state.leg_length_target[0];
    dbg[39] = lqr_state.leg_length_target[1];
    dbg[40] = (float)fallen_process_control.lifecycle.phase;
    dbg[41] = (float)control_condition.condition;
    dbg[42] = (float)((control_condition.valid ? 1u : 0u) | (control_condition.normal_ready ? 2u : 0u) |
                      (frame->drive_permit ? 4u : 0u) | (frame->compensation.spring.valid ? 8u : 0u) |
                      (frame->compensation.gravity.valid ? 16u : 0u) | (leg_balance.roll_height.valid ? 32u : 0u) |
                      (leg_balance.cmd.valid ? 64u : 0u));
    dbg[43] = (float)leg_balance.compensation.saturated;
    dbg[4] = frame->wheel_vel[0];
    dbg[8] = frame->wheel_vel[1];
    dbg[12] = (float)lqr_state.pos_trace;
    dbg[16] = lqr_state.target[LQR_X_THB];
    dbg[20] = frame->rc.velocity_target;
    dbg[21] = lqr_state.ds_raw;
    dbg[22] = lqr_state.ds_kf;
    dbg[23] = lqr_state.pos;
    dbg[26] = lqr_state.target[LQR_X_S];
    dbg[27] = lqr_state.x[LQR_X_THB];
    dbg[28] = output_wheel_torque_nm[0];
    dbg[29] = output_wheel_torque_nm[1];
    dbg[46] = 6124.0f;
    dbg[47] = (float)frame->now_ms;
    taskEXIT_CRITICAL();
    /* CRC覆盖192字节，验算时44/45的8字节置零。 */
    crc = jrl_crc((const uint8_t *)dbg, sizeof(dbg));
    dbg[44] = (float)(crc & 0xffffu);
    dbg[45] = (float)(crc >> 16);
    (void)Vofa_Send(dbg, 48u);
}
#endif

/* 只读取后台共享状态；通道42标识反馈有效性，输出后才计算CRC和启动DMA。 */
void Vofa_Debug_Send(const control_frame_t *frame)
{
#if SYSID_VOFA_CAPTURE_ENABLE
    Vofa_Sysid_Send(frame);
#endif
    static float dbg[48];
    static uint32_t sequence;
    uint32_t flags = 0u;
    uint32_t crc;
    uint8_t requests_finite = 1u;
    float max_request = 0.0f;

    taskENTER_CRITICAL();
    memset(dbg, 0, sizeof(dbg));
    dbg[0] = (float)((frame->imu.online ? 1u : 0u) | (frame->rc.online ? 2u : 0u));
    dbg[1] = (float)((robot_state.motor_enabled ? 1u : 0u) | (torque_output_enabled ? 2u : 0u) |
                     (output_task_lqr_engaged() ? 4u : 0u) | (output_task_rl_engaged() ? 8u : 0u));
    dbg[2] = (float)ctrl_fault;
    dbg[3] = (float)sequence;
    sequence = (sequence + 1u) & 0x00ffffffu;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; i++)
    {
        dbg[4u + i] = frame->motor_pos[i];
        dbg[8u + i] = frame->motor_vel[i];
        if (!isfinite(output_dm_torque_nm[i])) { requests_finite = 0u; }
        else { max_request = fmaxf(max_request, fabsf(output_dm_torque_nm[i])); }
        if (motor_state.dm.online[i]) { flags |= 1u << i; }
    }
    dbg[12] = frame->left.output.virtual_leg_angle;
    dbg[13] = frame->right.output.virtual_leg_angle;
    dbg[14] = frame->left.output.d_virtual_leg_angle;
    dbg[15] = frame->right.output.d_virtual_leg_angle;
    dbg[16] = frame->left.output.virtual_leg_length;
    dbg[17] = frame->right.output.virtual_leg_length;
    dbg[18] = frame->left.output.d_virtual_leg_length;
    dbg[19] = frame->right.output.d_virtual_leg_length;
    dbg[20] = frame->imu.euler_rad[ATTITUDE_PITCH]; /* LQR横滚 */
    dbg[21] = frame->imu.euler_rad[ATTITUDE_ROLL];  /* LQR俯仰 */
    dbg[22] = frame->imu.euler_rad[ATTITUDE_YAW];
    dbg[23] = frame->imu.gyro_rad_s[0];
    dbg[24] = frame->imu.gyro_rad_s[1];
    dbg[25] = frame->imu.gyro_rad_s[2];
    for (uint8_t i = 0u; i < 4u; i++) { dbg[26u + i] = frame->imu.quat[i]; }
    for (uint8_t i = 0u; i < 3u; i++) { dbg[30u + i] = frame->imu.acc_g[i]; }
    dbg[33] = frame->wheel_vel[0];
    dbg[34] = frame->wheel_vel[1];
    dbg[35] = frame->rc.velocity_target;
    dbg[36] = frame->rc.yaw_rate_target;
    dbg[37] = (float)dr16.ch0;
    dbg[38] = (float)dr16.ch1;
    dbg[39] = (float)dr16.ch2;
    dbg[40] = (float)dr16.ch3;
    dbg[41] = (float)dr16.wheel;
    if (motor_state.dji.online[0]) { flags |= 1u << 4; }
    if (motor_state.dji.online[1]) { flags |= 1u << 5; }
    if (frame->imu.online) { flags |= 1u << 6; }
    if (frame->rc.online) { flags |= 1u << 7; }
    if (frame->left.output.valid) { flags |= 1u << 8; }
    if (frame->right.output.valid) { flags |= 1u << 9; }
    dbg[42] = (float)flags;
    for (uint8_t i = 0u; i < DJI_MOTOR_NUM; i++)
    {
        if (!isfinite(output_wheel_torque_nm[i])) { requests_finite = 0u; }
        else { max_request = fmaxf(max_request, fabsf(output_wheel_torque_nm[i])); }
    }
    dbg[43] = requests_finite ? max_request : NAN;
    dbg[46] = 6125.0f;
    dbg[47] = (float)frame->now_ms;
    taskEXIT_CRITICAL();
    crc = jrl_crc((const uint8_t *)dbg, sizeof(dbg));
    dbg[44] = (float)(crc & 0xffffu);
    dbg[45] = (float)(crc >> 16);
    (void)Vofa_Send(dbg, 48u);
}
