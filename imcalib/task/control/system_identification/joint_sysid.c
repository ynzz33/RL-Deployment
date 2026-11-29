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
static const float sweep_speed_m_s = 0.010f;
static const float sweep_length_pid_scale[2] = {1.5f, 0.05f};
/* 仅无弹簧左腿：降低积分蓄积，恢复物理速度阻尼，并跟踪扫描目标速度。 */
static const float sweep_left_ki = 2000.0f;
static const float sweep_left_kd = 150.0f;
static const uint32_t sweep_accel_ms = 1000u, sweep_endpoint_ms = 1000u;
static const uint32_t sweep_half_count = 6u; /* 收、伸各3遍 */

/* 余弦速度起停：恒速段严格5mm/s，端点速度/加速度均为0。 */
static float Sweep_Distance(uint32_t elapsed, uint32_t *segment, float *velocity)
{
    const float ramp = (float)sweep_accel_ms * 0.001f;
    const float distance = 0.33f - 0.14f;
    const float total = distance / sweep_speed_m_s + ramp;
    const float t = fminf((float)elapsed*0.001f,total);
    const float pi = 3.14159265359f;
    if (t < ramp)
    {
        *segment = 7u;
        *velocity = 0.5f*sweep_speed_m_s*(1.0f-cosf(pi*t/ramp));
        return 0.5f*sweep_speed_m_s*(t-ramp/pi*sinf(pi*t/ramp));
    }
    if (t < total-ramp)
    {
        *segment = 3u; *velocity = sweep_speed_m_s;
        return sweep_speed_m_s*(t-0.5f*ramp);
    }
    const float u = total-t;
    *segment = 7u; *velocity = 0.5f*sweep_speed_m_s*(1.0f-cosf(pi*u/ramp));
    return distance-0.5f*sweep_speed_m_s*(u-ramp/pi*sinf(pi*u/ramp));
}

static void Targets_Update(uint32_t now)
{
    joint_sysid_debug.collecting = joint_sysid_debug.within_tolerance = 0u;
    joint_sysid_debug.target_length_speed = 0.0f;
    if (now-start_ms < 1500u)
    {
        joint_sysid_debug.phase = 2u;
        for (uint8_t side=0u; side<2u; ++side)
        {
            joint_sysid_debug.target_length[side]=start_length[side];
            joint_sysid_debug.target_angle[side]=start_angle[side];
        }
        return;
    }
    if (joint_sysid_debug.phase==1u || joint_sysid_debug.phase==2u)
    { joint_sysid_debug.phase=9u; stage_start_ms=now; }
    if (joint_sysid_debug.phase==9u)
    {
        for (uint8_t side=0u; side<2u; ++side)
        {
            joint_sysid_debug.target_length[side]=Length_Transition(start_length[side],0.33f,now-stage_start_ms,active_transition_ms);
            joint_sysid_debug.target_angle[side]=Length_Transition(start_angle[side],0.0f,now-stage_start_ms,active_transition_ms);
        }
        if (now-stage_start_ms>=active_transition_ms)
        { joint_sysid_debug.phase=2u; stage_start_ms=now; joint_sysid_debug.point=0u; }
        /* phase2 cannot represent endpoint here: use10 as endpoint dwell. */
        if (joint_sysid_debug.phase==2u) { joint_sysid_debug.phase=10u; }
        return;
    }
    if (joint_sysid_debug.phase==5u)
    {
        for (uint8_t side=0u; side<2u; ++side) { joint_sysid_debug.target_length[side]=0.33f; joint_sysid_debug.target_angle[side]=0.0f; }
        return;
    }
    if (joint_sysid_debug.phase==10u)
    {
        if (now-stage_start_ms<sweep_endpoint_ms) { return; }
        stage_start_ms=now;
    }
    const uint32_t total_ms=(uint32_t)lroundf(((0.33f-0.14f)/sweep_speed_m_s)*1000.0f)+sweep_accel_ms;
    uint32_t segment; float velocity;
    const float distance=Sweep_Distance(now-stage_start_ms,&segment,&velocity);
    const uint8_t extending=(uint8_t)(joint_sysid_debug.point & 1u);
    joint_sysid_debug.phase=segment;
    joint_sysid_debug.stage_elapsed_ms=now-stage_start_ms;
    joint_sysid_debug.target_length_speed=extending ? velocity : -velocity;
    for (uint8_t side=0u; side<2u; ++side)
    {
        joint_sysid_debug.target_length[side]=extending ? 0.14f+distance : 0.33f-distance;
        joint_sysid_debug.target_angle[side]=0.0f;
    }
    if (now-stage_start_ms>=total_ms)
    {
        ++joint_sysid_debug.point;stage_start_ms=now;
        joint_sysid_debug.phase=joint_sysid_debug.point>=sweep_half_count ? 5u : 10u;
    }
}
#else
/* 阶段7：每点0.5秒过渡；阶段3：等稳定并计时；8回程；5完成后保持。 */
static void Targets_Update(uint32_t now)
{
    if (advance_pending)
    {
        advance_pending = 0u;
        stage_start_ms = now;
        joint_sysid_debug.stable_elapsed_ms = 0u;
        if (joint_sysid_debug.point + 1u < point_count)
        {
            for (uint8_t side = 0u; side < 2u; ++side) { start_length[side] = Point_Length(joint_sysid_debug.point); start_angle[side] = 0.0f; }
            active_transition_ms = transition_ms;
            ++joint_sysid_debug.point;
            joint_sysid_debug.phase = 7u;
        }
        else { joint_sysid_debug.phase = 8u; }
    }
    const uint32_t elapsed = now - start_ms;
    if (elapsed < 1500u)
    {
        joint_sysid_debug.phase = 2u;
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = start_length[side];
            joint_sysid_debug.target_angle[side] = start_angle[side];
        }
        return;
    }
    if (joint_sysid_debug.phase == 2u || joint_sysid_debug.phase == 1u)
    {
        joint_sysid_debug.phase = 9u;
        stage_start_ms = now;
    }
    joint_sysid_debug.stage_elapsed_ms = now - stage_start_ms;
    if (joint_sysid_debug.phase == 7u || joint_sysid_debug.phase == 9u)
    {
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = Length_Transition(start_length[side], Point_Length(joint_sysid_debug.point), now-stage_start_ms, active_transition_ms);
            joint_sysid_debug.target_angle[side] = Length_Transition(start_angle[side], 0.0f, now-stage_start_ms, active_transition_ms);
        }
        if (now - stage_start_ms >= active_transition_ms)
        {
            joint_sysid_debug.phase = 3u;
            stage_start_ms = now;
            stable_ms = 0u;
        }
    }
    else if (joint_sysid_debug.phase == 3u)
    {
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = Point_Length(joint_sysid_debug.point);
            joint_sysid_debug.target_angle[side] = 0.0f;
        }
    }
    else if (joint_sysid_debug.phase == 8u)
    {
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = Length_Transition(last_length_m, return_target_length_m, now-stage_start_ms, return_time_ms);
            joint_sysid_debug.target_angle[side] = 0.0f;
        }
        if (now - stage_start_ms >= return_time_ms) { joint_sysid_debug.phase = 5u; stage_start_ms = now; }
    }
    else if (joint_sysid_debug.phase == 5u)
    {
        for (uint8_t side = 0u; side < 2u; ++side)
        {
            joint_sysid_debug.target_length[side] = return_target_length_m;
            joint_sysid_debug.target_angle[side] = 0.0f;
        }
    }
}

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
#include "latency_state.h"
#include "jetson_usb.h"
static uint8_t Map_Swing_Torque(float swing_nm,
                            const leg_state_t *leg, float torque_nm[2])
{
    const leg_output_t *state = &leg->output;
    float mapped_nm[2];

    torque_nm[0] = 0.0f;
    torque_nm[1] = 0.0f;
    if (!state->valid || !isfinite(swing_nm))
    {
        return 0u;
    }

    if (!Leg_Force_Map_Forward(leg, 0.0f, swing_nm, mapped_nm) ||
        !isfinite(mapped_nm[0]) || !isfinite(mapped_nm[1]))
    {
        return 0u;
    }

    torque_nm[0] = mapped_nm[0];
    torque_nm[1] = mapped_nm[1];
    return 1u;
}

enum {
    SysidPreMs = 500u,
    SysidPostMs = 500u
};
static const float sysid_speed_levels_rad_s[] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f};
static const float sysid_speed_kp = 15.0f;
static const float sysid_speed_ki = 1.0f;
static const float sysid_speed_kd = 1.0f;
static robot_pid_t sysid_speed_pd;
static uint8_t sysid_level;
static uint32_t sysid_start_ms;
static uint32_t sysid_trial;
static uint8_t sysid_selected, sysid_failed, sysid_armed;
static uint8_t sysid_started, sysid_complete, sysid_record_ending;
static uint32_t sysid_record_end_ms;
static float sysid_prev_angle, sysid_travel;
static float sysid_ref_nm;
static float sysid_speed_ref;
static uint8_t last_applied_valid;
static float last_applied_dm[DM_MOTOR_NUM];

void Joint_Sysid_Update(const control_frame_t *frame, torque_output_t *torque)
{
    const leg_state_t *leg = &frame->right;
    const uint32_t now = frame->now_ms;
    if (!sysid_selected)
    {
        if (!sysid_armed ||
            sysid_level >= sizeof(sysid_speed_levels_rad_s) / sizeof(sysid_speed_levels_rad_s[0]))
        {
            return;
        }
        sysid_selected = 1u;
        sysid_failed = 0u;
        sysid_armed = 0u;
        sysid_start_ms = now;
        sysid_started = 0u;
        sysid_complete = 0u;
        sysid_record_ending = 0u;
        sysid_travel = 0.0f;
        last_applied_valid = 0u;
        sysid_speed_pd.iout = 0.0f;
        PID_struct_init(&sysid_speed_pd, POSITION_PID, 0.0f, 0.0f,
                        sysid_speed_kp, sysid_speed_ki, sysid_speed_kd);
        ++sysid_trial;
    }
    sysid_ref_nm = 0.0f;
    sysid_speed_ref = 0.0f;
    const uint32_t elapsed = now - sysid_start_ms;
    if (sysid_failed || sysid_complete || elapsed < SysidPreMs) { return; }
    if (!frame->drive_permit || !frame->joint_ready || !frame->motor_valid ||
        !frame->rc.online || !torque_output_enabled ||
        Joint_Sysid_Qualified_Fault(ctrl_fault, CTRL_STRATEGY_JOINT_SYSID) != FAULT_NONE)
    {
        sysid_failed = 1u;
        return;
    }
    /* 与新车一致：5~100ms反馈间隙保持最近有效请求，不以发送返回值退出。 */
    const uint64_t now_ns = Mono_Ns_Get();
    uint8_t fresh = 1u;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i)
    {
        if (!frame->joint_rx_ns[i] || now_ns < frame->joint_rx_ns[i] ||
            now_ns - frame->joint_rx_ns[i] > (uint64_t)MACHINE_DM_OFFLINE_MS * 1000000u ||
            !isfinite(frame->motor_pos[i]) || !isfinite(frame->motor_vel[i]) || !isfinite(frame->joint_torque[i]))
        {
            sysid_failed = 1u;
            return;
        }
        if (now_ns - frame->joint_rx_ns[i] > 5000000u) { fresh = 0u; }
    }
    if (!fresh)
    {
        if (!last_applied_valid) { sysid_failed = 1u; return; }
        for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { torque->dm[i] = last_applied_dm[i]; }
        torque->valid = 1u;
        return;
    }
    float unit_map[2];
    const float angle = leg->output.virtual_leg_angle;
    const float speed = leg->output.d_virtual_leg_angle;
    if (!isfinite(angle) || !isfinite(speed) || !Map_Swing_Torque(1.0f, leg, unit_map))
    {
        sysid_failed = 1u;
        return;
    }
    if (!sysid_started)
    {
        sysid_started = 1u;
        sysid_prev_angle = angle;
        PID_History_Set(&sysid_speed_pd, -speed);
    }
    sysid_travel += Angle_Wrap_Pi(angle - sysid_prev_angle);
    sysid_prev_angle = angle;
    const float progress = fabsf(sysid_travel);
    if (progress >= 3.0f * LEG_2PI)
    {
        sysid_complete = 1u;
        return;
    }
    const float map_peak = fmaxf(fabsf(unit_map[0]), fabsf(unit_map[1]));
    if (!(map_peak > 0.0f))
    {
        sysid_failed = 1u;
        return;
    }
    const float limit = machine->hip.dm_trq_clamp / map_peak;
    const float ramp = fminf((float)(elapsed - SysidPreMs) / 500.0f, 1.0f);
    sysid_speed_ref = ramp * sysid_speed_levels_rad_s[sysid_level];
    sysid_speed_pd.MaxOutput = limit;
    sysid_speed_pd.IntegralLimit = limit;
    sysid_ref_nm = pid_calc(&sysid_speed_pd, speed, sysid_speed_ref, MACHINE_TICK_DT);
    torque->dm[DM_MOTOR_LEG_F_RGT] = unit_map[0] * sysid_ref_nm;
    torque->dm[DM_MOTOR_LEG_B_RGT] = unit_map[1] * sysid_ref_nm;
    torque->valid = 1u;
}

void Joint_Sysid_Record(const control_frame_t *frame,
                                  const torque_output_t *requested,
                                  const torque_output_t *applied)
{
    if (!sysid_selected) { return; }
    const uint32_t now_ms = frame->now_ms;
    joint_sysid_debug.elapsed_ms = frame->now_ms - sysid_start_ms;
    joint_sysid_debug.trial = sysid_trial;
    joint_sysid_debug.point = sysid_level;
    joint_sysid_debug.phase = sysid_failed ? 6u : (sysid_complete ? 5u : (sysid_started ? 3u : 1u));
    joint_sysid_debug.reason = sysid_failed ? 1u : 0u;
    joint_sysid_debug.target_length[0] = frame->left.output.virtual_leg_length;
    joint_sysid_debug.target_length[1] = frame->right.output.virtual_leg_length;
    joint_sysid_debug.actual_angle[0] = frame->left.output.virtual_leg_angle;
    joint_sysid_debug.actual_angle[1] = frame->right.output.virtual_leg_angle;
    joint_sysid_debug.swing_speed_target = sysid_speed_ref;
    joint_sysid_debug.swing_travel = sysid_travel;
    joint_sysid_debug.collecting = (uint8_t)(sysid_started && !sysid_failed && !sysid_complete);

    if (requested->valid && !applied->valid)
    {
        sysid_failed = 1u;
    }
    if (requested->valid && applied->valid)
    {
        for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i) { last_applied_dm[i] = applied->dm[i]; }
        last_applied_valid = 1u;
    }
    if ((sysid_failed || sysid_complete) && !sysid_record_ending)
    {
        sysid_record_ending = 1u;
        sysid_record_end_ms = now_ms;
    }
    if (sysid_record_ending && now_ms - sysid_record_end_ms >= SysidPostMs) { return; }
    const leg_output_t *leg = &frame->right.output;
    const uint64_t now_ns = Mono_Ns_Get();
    const uint32_t status[6] = {
        (leg->valid ? 1u : 0u) | (frame->motor_valid ? 2u : 0u) |
        (output_debug_dm_sent ? 4u : 0u) | (sysid_failed ? 8u : 0u) |
        (applied->valid ? 16u : 0u) | (sysid_ref_nm != 0.0f ? 32u : 0u) |
        (sysid_complete ? 64u : 0u),
        0u, 2u | ((uint32_t)(sysid_level + 1u) << 8) |
        (1u << 16), ctrl_fault,
        Latency_Age_Us(now_ns, frame->joint_rx_ns[DM_MOTOR_LEG_F_RGT]),
        Latency_Age_Us(now_ns, frame->joint_rx_ns[DM_MOTOR_LEG_B_RGT])
    };
    const float values[JRL_SWING_FLOATS] = {
        sysid_ref_nm, 0.0f, frame->motor_pos[DM_MOTOR_LEG_F_RGT], frame->motor_pos[DM_MOTOR_LEG_B_RGT],
        frame->motor_vel[DM_MOTOR_LEG_F_RGT], frame->motor_vel[DM_MOTOR_LEG_B_RGT], frame->joint_torque[DM_MOTOR_LEG_F_RGT], frame->joint_torque[DM_MOTOR_LEG_B_RGT],
        requested->dm[DM_MOTOR_LEG_F_RGT], requested->dm[DM_MOTOR_LEG_B_RGT], requested->dm[DM_MOTOR_LEG_F_RGT], requested->dm[DM_MOTOR_LEG_B_RGT],
        applied->dm[DM_MOTOR_LEG_F_RGT], applied->dm[DM_MOTOR_LEG_B_RGT], leg->virtual_leg_length, leg->d_virtual_leg_length,
        leg->virtual_leg_angle, leg->d_virtual_leg_angle, sysid_speed_ref
    };
    Jetson_Usb_Record_Swing(sysid_trial, status, values);
}

void Joint_Sysid_Update_Mode(const control_frame_t *frame, ctrl_strategy_t strategy)
{
    if (strategy != CTRL_STRATEGY_JOINT_SYSID)
    {
        if (sysid_selected && sysid_record_ending &&
            frame->now_ms - sysid_record_end_ms >= SysidPostMs &&
            sysid_complete && !sysid_failed)
        {
            ++sysid_level;
        }
        sysid_selected = 0u;
        last_applied_valid = 0u;
        sysid_armed = (uint8_t)(frame->rc.online && strategy == CTRL_STRATEGY_DISABLE);
        joint_sysid_debug.phase = 0u;
        joint_sysid_debug.collecting = 0u;
    }
}

#endif
