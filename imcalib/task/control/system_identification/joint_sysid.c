/* 双腿同步轴向单点辨识：目标保持10秒后慢回0.33m。 */
#include "joint_sysid.h"
#include "robot_state.h"
#include "machine_config.h"
#include "mono_ns.h"
#include "can_bus.h"
#include <math.h>

joint_sysid_debug_t joint_sysid_debug;
static volatile uint8_t selected;
static uint8_t armed;
static volatile uint8_t last_applied_valid;
static float last_applied_dm[DM_MOTOR_NUM];
static uint32_t start_ms;
static float start_length[2];
static float axial_integral_force[2];
static const float trial_target_length_m = 0.14f;
static const uint32_t transition_ms = 2000u;
static const uint32_t trial_hold_ms = 10000u;
static const float return_target_length_m = 0.33f;
static const uint32_t return_time_ms = 4000u;
static uint32_t return_duration_ms;

static void Integral_Reset(void)
{
    for (uint8_t side = 0u; side < 2u; ++side)
    {
        axial_integral_force[side] = joint_sysid_debug.integral_force[side] = 0.0f;
    }
}

static float Length_Transition(float from, float to, uint32_t elapsed, uint32_t duration)
{
    const float u = (float)elapsed / (float)duration;
    const float blend = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
    return from + (to - from) * blend;
}

/* CAN恢复和健康告警不直接中止辨识，确认DEAD才保留CAN撤力条件。 */
uint32_t Joint_Sysid_Qualified_Fault(uint32_t raw_fault, ctrl_strategy_t strategy)
{
    if (strategy == CTRL_STRATEGY_JOINT_SYSID)
    {
        for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i)
        {
            if (Can_Bus_State(machine->hip.dm_bus[i]) == CAN_BUS_STATE_DEAD) { return raw_fault; }
        }
        return raw_fault & ~(uint32_t)FAULT_CAN;
    }
    return raw_fault;
}

/* 主目标保持10秒后慢回0.33m；两腿使用各自实测起始腿长。 */
static void Length_Target_Update(uint32_t elapsed)
{
    if (elapsed < 1500u)
    {
        joint_sysid_debug.phase = 2u;
        joint_sysid_debug.point = 0u;
        joint_sysid_debug.stage_elapsed_ms = elapsed - 500u;
        for (uint8_t side = 0u; side < 2u; ++side) { joint_sysid_debug.target_length[side] = start_length[side]; }
        return;
    }
    const uint32_t stage = elapsed - 1500u;
    joint_sysid_debug.point = 1u;
    if (stage < transition_ms)
    {
        joint_sysid_debug.phase = 7u;
        joint_sysid_debug.stage_elapsed_ms = stage;
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = Length_Transition(start_length[side], trial_target_length_m, stage, transition_ms);
        }
    }
    else if (stage < transition_ms + trial_hold_ms)
    {
        joint_sysid_debug.phase = 3u;
        joint_sysid_debug.stage_elapsed_ms = stage - transition_ms;
        for (uint8_t side = 0u; side < 2u; ++side) { joint_sysid_debug.target_length[side] = trial_target_length_m; }
    }
    else
    {
        const uint32_t returning = stage - transition_ms - trial_hold_ms;
        joint_sysid_debug.point = 2u;
        if (returning < return_duration_ms)
        {
            joint_sysid_debug.phase = 8u;
            joint_sysid_debug.stage_elapsed_ms = returning;
            const float target = Length_Transition(trial_target_length_m, return_target_length_m, returning, return_duration_ms);
            for (uint8_t side = 0u; side < 2u; ++side) { joint_sysid_debug.target_length[side] = target; }
        }
        else
        {
            joint_sysid_debug.phase = 5u;
            joint_sysid_debug.stage_elapsed_ms = returning - return_duration_ms;
            for (uint8_t side = 0u; side < 2u; ++side) { joint_sysid_debug.target_length[side] = return_target_length_m; }
        }
    }
}

static void Hold_Fail(uint32_t reason)
{
    last_applied_valid = 0u;
    Integral_Reset();
    joint_sysid_debug.reason = reason;
    joint_sysid_debug.phase = 6u;
}

void Joint_Sysid_Update_Mode(const control_frame_t *frame, ctrl_strategy_t strategy)
{
    if (strategy != CTRL_STRATEGY_JOINT_SYSID)
    {
        selected = 0u;
        last_applied_valid = 0u;
        Integral_Reset();
        /* 只有明确禁用档建立重新投入资格，上电就在测试档不会启动。 */
        armed = (uint8_t)(frame->rc.online && strategy == CTRL_STRATEGY_DISABLE);
        joint_sysid_debug.phase = 0u;
        joint_sysid_debug.send_fail_streak = 0u;
        joint_sysid_debug.point = 0u;
        joint_sysid_debug.stage_elapsed_ms = 0u;
    }
}

void Joint_Sysid_Update(const control_frame_t *frame, torque_output_t *torque)
{
    const uint8_t index[2][2] = {{DM_MOTOR_LEG_F_LFT, DM_MOTOR_LEG_B_LFT},
                                {DM_MOTOR_LEG_F_RGT, DM_MOTOR_LEG_B_RGT}};
    const leg_state_t *legs[2] = {&frame->left, &frame->right};
    const uint64_t now_ns = Mono_Ns_Get();
    uint32_t elapsed;
    if (joint_sysid_debug.phase == 6u) { return; }
    if (!selected)
    {
        if (!armed) { return; }
        selected = 1u;
        last_applied_valid = 0u;
        Integral_Reset();
        armed = 0u;
        start_ms = frame->now_ms;
        return_duration_ms = return_time_ms;
        joint_sysid_debug.reason = 0u;
        joint_sysid_debug.send_fail_streak = 0u;
        joint_sysid_debug.point = 0u;
        joint_sysid_debug.stage_elapsed_ms = 0u;
        for (uint8_t side = 0u; side < 2u; ++side) { joint_sysid_debug.target_length[side] = legs[side]->output.virtual_leg_length; }
        ++joint_sysid_debug.trial;
        Can_Bus_Diagnostics_Reset(joint_sysid_debug.trial);
    }
    elapsed = frame->now_ms - start_ms;
    joint_sysid_debug.elapsed_ms = elapsed;
    /* 先留500ms给原有通信使能流程，不绕过电机反馈许可。 */
    if (elapsed < 500u)
    {
        joint_sysid_debug.phase = 1u;
        return;
    }
    const uint32_t qualified_fault = Joint_Sysid_Qualified_Fault(ctrl_fault, CTRL_STRATEGY_JOINT_SYSID);
    if (!frame->rc.online || !frame->rc.mode.engage || !torque_output_enabled ||
        (qualified_fault & ~(uint32_t)FAULT_MOTOR) != FAULT_NONE)
    {
        Hold_Fail(1u);
        return;
    }
    if (!frame->motor_valid || !frame->joint_ready)
    {
        Hold_Fail(2u);
        return;
    }
    if (!frame->drive_permit || qualified_fault != FAULT_NONE)
    {
        Hold_Fail(1u);
        return;
    }
    if (!frame->left.output.valid || !frame->left.output.force_valid ||
        !frame->right.output.valid || !frame->right.output.force_valid)
    {
        Hold_Fail(6u);
        return;
    }
    if (joint_sysid_debug.phase == 1u)
    {
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            start_length[side] = legs[side]->output.virtual_leg_length;
            if (!isfinite(start_length[side])) { Hold_Fail(6u); return; }
            const float target = trial_target_length_m;
            if (start_length[side] < machine->leg.leg_len_min || start_length[side] > machine->leg.leg_len_max ||
                target < machine->leg.leg_len_min || target > machine->leg.leg_len_max ||
                return_target_length_m < machine->leg.leg_len_min || return_target_length_m > machine->leg.leg_len_max)
            {
                Hold_Fail(7u); return;
            }
        }
    }
    uint8_t feedback_fresh = 1u;
    for (uint8_t k = 0u; k < DM_MOTOR_NUM; ++k)
    {
        if (!frame->joint_rx_ns[k] || now_ns < frame->joint_rx_ns[k] ||
            now_ns - frame->joint_rx_ns[k] > (uint64_t)MACHINE_DM_OFFLINE_MS * 1000000u ||
            !isfinite(frame->motor_pos[k]) || !isfinite(frame->motor_vel[k]) || !isfinite(frame->joint_torque[k]))
        {
            Hold_Fail(2u);
            return;
        }
        if (now_ns - frame->joint_rx_ns[k] > 5000000u) { feedback_fresh = 0u; }
    }
    /* 5~50ms反馈间隙只保持最近有效请求，冻结积分；超时或无缓存则退出。 */
    if (!feedback_fresh)
    {
        if (!last_applied_valid) { Hold_Fail(2u); return; }
        for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { torque->dm[i] = last_applied_dm[i]; }
        torque->valid = 1u;
        return;
    }
    Length_Target_Update(elapsed);
    /* 两腿分别使用原解算、PID和力矩映射，不改变任何标定符号。 */
    for (uint8_t side = 0u; side < 2u; ++side)
    {
        const leg_state_t *leg = legs[side];
        const float kp = machine->lqr.pd.leg_len[side].kp;
        const float ki = machine->lqr.pd.leg_len[side].ki;
        const float kd = machine->lqr.pd.leg_len[side].kd * MACHINE_LQR_DT;
        const float length_error = joint_sysid_debug.target_length[side] - leg->output.virtual_leg_length;
        const float axial_pd = kp * length_error - kd * leg->output.d_virtual_leg_length;
        const float integral_step = (joint_sysid_debug.phase == 3u || joint_sysid_debug.phase == 8u || joint_sysid_debug.phase == 5u) ?
                                    ki * length_error * MACHINE_TICK_DT : 0.0f;
        const float candidate_integral = axial_integral_force[side] + integral_step;
        float mapped[2];
        if (!isfinite(axial_pd) || !isfinite(candidate_integral) ||
            !Leg_Force_Map_Forward(leg, axial_pd + candidate_integral, 0.0f, mapped) ||
            !isfinite(mapped[0]) || !isfinite(mapped[1]))
        {
            Hold_Fail(6u); return;
        }
        uint8_t integrate = 1u;
        for (uint8_t i = 0u; i < 2u; ++i)
        {
            const float torque_step = leg->output.force_map[i][0] * integral_step;
            if (fabsf(mapped[i]) > machine->hip.dm_trq_max && mapped[i] * torque_step > 0.0f)
            {
                integrate = 0u; break;
            }
        }
        if (integrate) { axial_integral_force[side] = candidate_integral; }
        else if (!Leg_Force_Map_Forward(leg, axial_pd + axial_integral_force[side], 0.0f, mapped) ||
                 !isfinite(mapped[0]) || !isfinite(mapped[1]))
        {
            Hold_Fail(6u); return;
        }
        joint_sysid_debug.integral_force[side] = axial_integral_force[side];
        for (uint8_t i = 0u; i < 2u; ++i) { torque->dm[index[side][i]] = mapped[i]; }
    }
    torque->valid = 1u;
}

void Joint_Sysid_Record(const control_frame_t *frame,
                        const torque_output_t *requested, const torque_output_t *applied)
{
    (void)frame;
    if (!selected || joint_sysid_debug.phase == 6u) { return; }
    if (!requested->valid) { return; }
    /* 出力许可失效仍退出；发送返回值只作诊断，不参与退出或缓存有效性。 */
    if (!applied->valid) { Hold_Fail(1u); return; }
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { last_applied_dm[i] = applied->dm[i]; }
    last_applied_valid = 1u;
    if (output_debug_dm_sent)
    {
        joint_sysid_debug.send_fail_streak = 0u;
        return;
    }
    ++joint_sysid_debug.send_fail_streak;
}
