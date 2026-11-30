/* 编译选择：连续气弹簧标定或旧机摆角辨识；最终输出/遥控入口共用。 */
#include "joint_sysid.h"
#include "robot_state.h"
#include "machine_config.h"
#include "mono_ns.h"
#include "can_bus.h"
#include "dm.h"
#include "fallen_process.h"
#include "pid.h"
#include <string.h>
#include <math.h>

joint_sysid_debug_t joint_sysid_debug;
/* SYSID只依赖四髋在线且无错误，不要求两轮在线。 */
uint8_t Joint_Sysid_Motor_Valid(void)
{
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    const uint8_t count = 2u; /* 左前/左后；无弹簧辨识只测试左腿。 */
#else
    const uint8_t count = DM_MOTOR_NUM;
#endif
    for (uint8_t i = 0u; i < count; ++i)
    {
        if (!Dm_Is_Online(i) || Dm_Has_Fault(i)) { return 0u; }
    }
    return 1u;
}

/* 原始故障留日志；SYSID排除轮离线，其他策略仍检查全车电机和轮总线。 */
uint32_t Joint_Sysid_Qualified_Fault(uint32_t raw_fault, ctrl_strategy_t strategy)
{
    uint32_t fault = raw_fault;
    if (strategy == CTRL_STRATEGY_JOINT_SYSID)
    {
        if (Joint_Sysid_Motor_Valid()) { fault &= ~(uint32_t)FAULT_MOTOR; }
        else { fault |= FAULT_MOTOR; }
    }
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i)
    {
        if (Can_Bus_State(machine->hip.dm_bus[i]) == CAN_BUS_STATE_DEAD) { return fault | FAULT_CAN; }
    }
    if (strategy != CTRL_STRATEGY_JOINT_SYSID && Can_Bus_State(machine->wheel.dji_bus) == CAN_BUS_STATE_DEAD)
    { return fault | FAULT_CAN; }
    return fault & ~(uint32_t)FAULT_CAN;
}

#if SYSID_TEST_MODE == SYSID_GAS_SPRING || SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
static uint8_t selected, armed, last_applied_valid;
static float last_applied_dm[DM_MOTOR_NUM];
static uint32_t start_ms, stage_start_ms;
static float start_length[2], start_angle[2];
static float axial_integral_force[2];
static robot_pid_t angle_pos_pid[2], angle_speed_pid[2];
static uint8_t angle_history_ready;

/* 测试时序/合格阈值入口；摆角双环直接读取fallen_process_param，不复制增益。 */
static const uint32_t transition_ms = 500u;
static const uint32_t stable_confirm_ms = 1000u;
static const float swing_pd_scale = 0.5f; /* 仅标定摆角双环，P/D为自起的50%，不改自起。 */
static const uint32_t point_hold_ms = 1000u;
static const uint32_t return_time_ms = 4000u;
#if SYSID_GAS_DIRECTION == SYSID_EXTEND
#if SYSID_GAS_GROUP == 1u
static const float first_length_m = 0.14f, last_length_m = 0.23f;
#else
static const float first_length_m = 0.24f, last_length_m = 0.33f;
#endif
static const float direction_sign = 1.0f;
#else
#if SYSID_GAS_GROUP == 1u
static const float first_length_m = 0.33f, last_length_m = 0.24f;
#else
static const float first_length_m = 0.23f, last_length_m = 0.14f;
#endif
static const float direction_sign = -1.0f;
#endif
static const float length_step_m = 0.01f, return_target_length_m = 0.33f;
static const uint32_t point_count = 10u;
static uint32_t active_transition_ms;
static const float length_error_max_m = 0.001f, angle_error_max_rad = 0.1745329252f;
static const float length_speed_max_m_s = 0.005f, angle_speed_max_rad_s = 0.03f;
static uint32_t stable_ms;
static uint8_t advance_pending;

static float Point_Length(uint32_t point)
{
    return point + 1u == point_count ? last_length_m : first_length_m + direction_sign * length_step_m * (float)point;
}

static float Length_Transition(float from, float to, uint32_t elapsed, uint32_t duration)
{
    const float u = fminf(1.0f, (float)elapsed / (float)duration);
    const float blend = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
    return from + (to - from) * blend;
}

static void Integral_Reset(void)
{
    for (uint8_t side = 0u; side < 2u; ++side)
    {
        axial_integral_force[side] = joint_sysid_debug.integral_force[side] = 0.0f;
        memset(&angle_pos_pid[side], 0, sizeof(angle_pos_pid[side]));
        memset(&angle_speed_pid[side], 0, sizeof(angle_speed_pid[side]));
        PID_struct_init(&angle_pos_pid[side], POSITION_PID, fallen_process_param.angle_speed_max, 0.0f,
                        fallen_process_param.angle_pos_kp * swing_pd_scale, 0.0f, fallen_process_param.angle_pos_kd * swing_pd_scale);
        angle_pos_pid[side].angle_wrap = 1u;
        PID_struct_init(&angle_speed_pid[side], POSITION_PID, machine->hip.dm_trq_clamp, 0.0f,
                        fallen_process_param.angle_speed_kp * swing_pd_scale, 0.0f, fallen_process_param.angle_speed_kd * swing_pd_scale);
    }
    angle_history_ready = 0u;
    advance_pending = 0u;
    stable_ms = joint_sysid_debug.stable_elapsed_ms = 0u;
    joint_sysid_debug.within_tolerance = joint_sysid_debug.collecting = joint_sysid_debug.saturated = 0u;
}


static void Hold_Fail(uint32_t reason)
{
    last_applied_valid = 0u;
    Integral_Reset();
    joint_sysid_debug.reason = reason;
    joint_sysid_debug.phase = 6u;
}

#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
#include "sysid_sweep.inc"
#else
#include "sysid_gas.inc"
#endif

void Joint_Sysid_Update_Mode(const control_frame_t *frame, ctrl_strategy_t strategy)
{
    if (strategy != CTRL_STRATEGY_JOINT_SYSID)
    {
        selected = last_applied_valid = 0u;
        Integral_Reset();
        armed = (uint8_t)(frame->rc.online && strategy == CTRL_STRATEGY_DISABLE);
        joint_sysid_debug.phase = 0u;
        joint_sysid_debug.point = joint_sysid_debug.stage_elapsed_ms = joint_sysid_debug.send_fail_streak = 0u;
    }
}

void Joint_Sysid_Update(const control_frame_t *frame, torque_output_t *torque)
{
    const uint8_t index[2][2] = {{DM_MOTOR_LEG_F_LFT, DM_MOTOR_LEG_B_LFT}, {DM_MOTOR_LEG_F_RGT, DM_MOTOR_LEG_B_RGT}};
    const leg_state_t *legs[2] = {&frame->left, &frame->right};
    const uint64_t now_ns = Mono_Ns_Get();
    if (joint_sysid_debug.phase == 6u) { return; }
    if (!selected)
    {
        if (!armed) { return; }
        selected = 1u; armed = last_applied_valid = 0u;
        Integral_Reset();
        start_ms = stage_start_ms = frame->now_ms;
        joint_sysid_debug.reason = joint_sysid_debug.point = joint_sysid_debug.send_fail_streak = 0u;
        joint_sysid_debug.phase = 1u;
        ++joint_sysid_debug.trial;
        Can_Bus_Diagnostics_Reset(joint_sysid_debug.trial);
    }
    joint_sysid_debug.elapsed_ms = frame->now_ms - start_ms;
    if (joint_sysid_debug.elapsed_ms < 500u) { return; }
    const uint32_t fault = Joint_Sysid_Qualified_Fault(ctrl_fault, CTRL_STRATEGY_JOINT_SYSID);
    if (!frame->rc.online || !frame->rc.mode.engage || !torque_output_enabled || !frame->drive_permit || fault != FAULT_NONE)
    { Hold_Fail(1u); return; }
    if (!frame->motor_valid || !frame->joint_ready) { Hold_Fail(2u); return; }
    if (!frame->left.output.valid || !frame->left.output.force_valid
#if SYSID_TEST_MODE != SYSID_NO_SPRING_SWEEP
        || !frame->right.output.valid || !frame->right.output.force_valid
#endif
       ) { Hold_Fail(6u); return; }
    if (joint_sysid_debug.phase == 1u)
    {
        if (fminf(first_length_m,last_length_m) < machine->leg.leg_len_min ||
            fmaxf(first_length_m,last_length_m) > machine->leg.leg_len_max)
        { Hold_Fail(7u); return; }
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            start_length[side] = legs[side]->output.virtual_leg_length;
            start_angle[side] = legs[side]->output.virtual_leg_angle;
            if ((side == 0u || SYSID_TEST_MODE != SYSID_NO_SPRING_SWEEP) && (!isfinite(start_length[side]) || !isfinite(start_angle[side]))) { Hold_Fail(6u); return; }
        }
        /* 首点可能跨多厘米：保持点间每厘米0.5秒的平均速度，不把全部位移塞进0.5秒。 */
        #if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
        const float distance = fabsf(start_length[0]-0.33f);
#else
        const float distance = fmaxf(fabsf(start_length[0]-first_length_m), fabsf(start_length[1]-first_length_m));
#endif
        active_transition_ms = (uint32_t)ceilf(fmaxf(1.0f, distance/length_step_m)*(float)transition_ms);
    }
    joint_sysid_debug.within_tolerance = joint_sysid_debug.collecting = 0u;
    uint8_t fresh = 1u;
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    const uint8_t feedback_count = 2u;
#else
    const uint8_t feedback_count = DM_MOTOR_NUM;
#endif
    for (uint8_t i = 0u; i < feedback_count; ++i)
    {
        if (!frame->joint_rx_ns[i] || now_ns < frame->joint_rx_ns[i] ||
            now_ns-frame->joint_rx_ns[i] > (uint64_t)MACHINE_DM_OFFLINE_MS*1000000u ||
            !isfinite(frame->motor_pos[i]) || !isfinite(frame->motor_vel[i]) || !isfinite(frame->joint_torque[i]))
        { Hold_Fail(2u); return; }
        if (now_ns-frame->joint_rx_ns[i] > 5000000u) { fresh = 0u; }
    }
    /* 短反馈间隙暂停稳定计时及积分，不把旧值计为新稳定样本。 */
    if (!fresh)
    {
        angle_history_ready = 0u;
        if (!last_applied_valid) { Hold_Fail(2u); return; }
        for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { torque->dm[i] = last_applied_dm[i]; }
        torque->valid = 1u;
        return;
    }
    Targets_Update(frame->now_ms);
    uint8_t stable = (uint8_t)(joint_sysid_debug.phase == 3u);
    joint_sysid_debug.saturated = 0u;
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    const uint8_t control_sides = 1u;
    torque->dm[DM_MOTOR_LEG_F_RGT] = torque->dm[DM_MOTOR_LEG_B_RGT] = 0.0f;
    joint_sysid_debug.integral_force[1] = 0.0f;
    joint_sysid_debug.target_length[1] = frame->right.output.virtual_leg_length;
#else
    const uint8_t control_sides = 2u;
#endif
    for (uint8_t side = 0u; side < control_sides; ++side)
    {
        const leg_state_t *leg = legs[side];
        const float length_error = joint_sysid_debug.target_length[side] - leg->output.virtual_leg_length;
        const float angle_error = Angle_Wrap_Pi(joint_sysid_debug.target_angle[side] - leg->output.virtual_leg_angle);
        const float length_speed = leg->output.d_virtual_leg_length;
        const float angle_speed = leg->output.d_virtual_leg_angle;
        joint_sysid_debug.actual_angle[side] = leg->output.virtual_leg_angle;
        if (!isfinite(length_error) || !isfinite(angle_error) || !isfinite(length_speed) || !isfinite(angle_speed))
        { Hold_Fail(6u); return; }
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
        const float length_pid_scale = sweep_length_pid_scale[side];
#else
        const float length_pid_scale = 1.0f;
#endif
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
        const float axial_ki = sweep_left_ki;
        const float axial_pd = length_pid_scale * machine->lqr.pd.leg_len[side].kp * length_error +
            sweep_left_kd * (joint_sysid_debug.target_length_speed - length_speed);
#else
        const float axial_ki = length_pid_scale * machine->lqr.pd.leg_len[side].ki;
        const float axial_pd = length_pid_scale * (machine->lqr.pd.leg_len[side].kp * length_error -
            machine->lqr.pd.leg_len[side].kd * MACHINE_LQR_DT * length_speed);
#endif
        /* 与自起一致：位置环误差环绕，速度环输出摆矩；首拍按本拍误差预置历史。 */
        if (!angle_history_ready) { PID_History_Set(&angle_pos_pid[side], angle_error); }
        const float speed_target = pid_calc(&angle_pos_pid[side], leg->output.virtual_leg_angle,
                                             joint_sysid_debug.target_angle[side], MACHINE_TICK_DT);
        if (!angle_history_ready) { PID_History_Set(&angle_speed_pid[side], speed_target-angle_speed); }
        const float swing_torque = pid_calc(&angle_speed_pid[side], angle_speed, speed_target, MACHINE_TICK_DT);
        #if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
        const uint8_t integrate = 1u;
#else
        const uint8_t integrate = (uint8_t)(joint_sysid_debug.phase == 3u || joint_sysid_debug.phase == 8u || joint_sysid_debug.phase == 5u);
#endif
        const float axial_step = integrate ? axial_ki * length_error * MACHINE_TICK_DT : 0.0f;
        float mapped[2];
        if (!Leg_Force_Map_Forward(leg, axial_pd+axial_integral_force[side]+axial_step,
                                  swing_torque, mapped))
        { Hold_Fail(6u); return; }
        uint8_t accept_integral = 1u;
        for (uint8_t i = 0u; i < 2u; ++i)
        {
            if (!isfinite(mapped[i])) { Hold_Fail(6u); return; }
            const float step = leg->output.force_map[i][0]*axial_step;
            if (fabsf(mapped[i]) > machine->hip.dm_trq_clamp && mapped[i]*step > 0.0f) { accept_integral = 0u; }
        }
        if (accept_integral) { axial_integral_force[side] += axial_step; }
        else if (!Leg_Force_Map_Forward(leg, axial_pd+axial_integral_force[side], swing_torque, mapped))
        { Hold_Fail(6u); return; }
        joint_sysid_debug.integral_force[side] = axial_integral_force[side];
        for (uint8_t i = 0u; i < 2u; ++i)
        {
            if (!isfinite(mapped[i])) { Hold_Fail(6u); return; }
            if (fabsf(mapped[i]) >= machine->hip.dm_trq_clamp) { joint_sysid_debug.saturated = 1u; }
            torque->dm[index[side][i]] = mapped[i];
        }
        stable &= (uint8_t)(fabsf(length_error)<=length_error_max_m && fabsf(angle_error)<=angle_error_max_rad &&
                            fabsf(length_speed)<=length_speed_max_m_s && fabsf(angle_speed)<=angle_speed_max_rad_s);
    }
    angle_history_ready = 1u;
    torque->valid = 1u;
    stable &= (uint8_t)!joint_sysid_debug.saturated;
    joint_sysid_debug.within_tolerance = stable;
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    /* bit5只标匀速目标且双腿跟踪/姿态合格，不按零长速的保持判据推进。 */
    joint_sysid_debug.collecting = (uint8_t)(joint_sysid_debug.phase==3u && !joint_sysid_debug.saturated &&
        fabsf(legs[0]->output.virtual_leg_length-joint_sysid_debug.target_length[0])<=length_error_max_m &&
        fabsf(legs[0]->output.virtual_leg_angle)<=angle_error_max_rad);
    return;
#endif
    if (joint_sysid_debug.phase != 3u) { return; }
    if (!stable) { stable_ms = 0u; }
    else if (stable_ms < stable_confirm_ms+point_hold_ms) { ++stable_ms; }
    joint_sysid_debug.collecting = (uint8_t)(stable && stable_ms>=stable_confirm_ms);
    joint_sysid_debug.stable_elapsed_ms = stable_ms>stable_confirm_ms ? stable_ms-stable_confirm_ms : 0u;
    if (stable_ms >= stable_confirm_ms+point_hold_ms)
    {
        stable_ms = 0u;
        /* 下一个新鲜执行拍推进；本拍保留旧点号/目标/阶段的完整完成记录。 */
        advance_pending = 1u;
    }
}

void Joint_Sysid_Record(const control_frame_t *frame, const torque_output_t *requested, const torque_output_t *applied)
{
    (void)frame;
    if (!selected || joint_sysid_debug.phase == 6u || !requested->valid) { return; }
    if (!applied->valid) { Hold_Fail(1u); return; }
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { last_applied_dm[i] = applied->dm[i]; }
    last_applied_valid = 1u;
    if (output_debug_dm_sent) { joint_sysid_debug.send_fail_streak = 0u; }
    else { ++joint_sysid_debug.send_fail_streak; }
}

#else /* SYSID_SWING: 复用旧机右腿摆速辨识，轴向请求为0。 */
#include "sysid_swing.inc"
#endif
