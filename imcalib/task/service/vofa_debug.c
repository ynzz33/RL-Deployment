/* 6117：双腿同步；28/29左/右目标m，34/35左/右积分力N，仍为40路1kHz。 */
#include "vofa_debug.h"
#include "joint_sysid.h"
#include "robot_state.h"
#include "machine_config.h"
#include "Vofa_send.h"
#include "jetson_protocol.h"
#include "mono_ns.h"
#include "can_bus.h"
#include <string.h>

void Vofa_Debug_Send(const control_frame_t *frame)
{
    static float dbg[40];
    static uint32_t sequence;
    uint32_t crc;
    uint64_t now_ns = Mono_Ns_Get();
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
        dbg[20u + i] = frame->joint_rx_ns[i] && now_ns >= frame->joint_rx_ns[i] ?
                      (float)((now_ns - frame->joint_rx_ns[i]) / 1000u) : -1.0f;
    }
    dbg[24] = (float)ctrl_strategy;
    dbg[25] = (float)((frame->motor_valid ? 1u : 0u) | (frame->joint_ready ? 2u : 0u) |
                     (frame->left.output.valid ? 4u : 0u) | (frame->right.output.valid ? 8u : 0u));
    dbg[26] = (float)(vofa_tx_stats.busy & 0x00ffffffu);
    dbg[27] = (float)(vofa_tx_stats.accepted & 0x00ffffffu);
    dbg[28] = joint_sysid_debug.target_length[0];
    dbg[29] = joint_sysid_debug.target_length[1];
    dbg[30] = (float)joint_sysid_debug.elapsed_ms;
    dbg[31] = (float)joint_sysid_debug.phase;
    dbg[32] = (float)joint_sysid_debug.reason;
    dbg[33] = (float)joint_sysid_debug.trial;
    dbg[34] = joint_sysid_debug.integral_force[0];
    dbg[35] = joint_sysid_debug.integral_force[1];
    dbg[38] = 6117.0f;
    dbg[39] = (float)frame->now_ms;
    /* CRC覆盖160字节，验算时36/37的8字节置零。 */
    crc = jrl_crc((const uint8_t *)dbg, sizeof(dbg));
    dbg[36] = (float)(crc & 0xffffu);
    dbg[37] = (float)(crc >> 16);
    (void)Vofa_Send(dbg, 40u);
}
