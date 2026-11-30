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
