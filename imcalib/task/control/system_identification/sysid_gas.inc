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

