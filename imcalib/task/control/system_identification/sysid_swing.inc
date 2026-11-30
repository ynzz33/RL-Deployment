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

