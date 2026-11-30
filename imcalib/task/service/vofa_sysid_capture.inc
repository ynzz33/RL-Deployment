/* 后台采集：只读最新控制帧和诊断缓存，设备反馈并非硬件同步。 */
static void Vofa_Sysid_Send(const control_frame_t *frame)
{
    static float data[40];
    static uint32_t sequence;
    uint32_t flags = 0u;
    uint32_t crc;
    const uint64_t now_ns = Mono_Ns_Get();

    if (frame->rc.mode.strategy == CTRL_STRATEGY_RL) { return; }

    taskENTER_CRITICAL();
    memset(data, 0, sizeof(data));
    data[0] = (float)((frame->imu.online ? 1u : 0u) | (frame->rc.online ? 2u : 0u));
    data[1] = (float)((robot_state.motor_enabled ? 1u : 0u) |
        (torque_output_enabled ? 2u : 0u) | (frame->drive_permit ? 4u : 0u) |
        (output_debug_dm_sent ? 8u : 0u));
    data[2] = (float)ctrl_fault;
    data[3] = (float)sequence;
    sequence = (sequence + 1u) & 0x00ffffffu;
    for (uint8_t i = 0u; i < DM_MOTOR_NUM; ++i)
    {
        const uint8_t base = (uint8_t)(4u + 4u * i);
        data[base] = frame->motor_pos[i];
        data[base + 1u] = frame->motor_vel[i];
        data[base + 2u] = frame->joint_torque[i];
        data[base + 3u] = output_dm_torque_nm[i];
        if (motor_state.dm.online[i]) { flags |= 1u << i; }
        data[20u + i] = (frame->joint_rx_ns[i] && now_ns >= frame->joint_rx_ns[i]) ?
            (float)((now_ns - frame->joint_rx_ns[i]) / 1000u) : -1.0f;
    }
    data[24] = (float)frame->rc.mode.strategy;
    if (frame->motor_valid) { flags |= 1u << 4; }
    if (joint_sysid_debug.within_tolerance) { flags |= 1u << 5; }
    if (joint_sysid_debug.collecting) { flags |= 1u << 6; }
    if (joint_sysid_debug.saturated) { flags |= 1u << 7; }
    data[25] = (float)flags;
    data[26] = (float)joint_sysid_debug.point;
#if SYSID_TEST_MODE == SYSID_SWING
    data[27] = joint_sysid_debug.swing_speed_target;
    data[28] = joint_sysid_debug.swing_travel;
    data[29] = 1.0f;
#else
#if SYSID_TEST_MODE == SYSID_NO_SPRING_SWEEP
    data[27] = joint_sysid_debug.target_length_speed;
#else
    data[27] = (float)joint_sysid_debug.stable_elapsed_ms;
#endif
    data[28] = joint_sysid_debug.target_length[0];
    data[29] = joint_sysid_debug.target_length[1];
#endif
    data[30] = (float)joint_sysid_debug.elapsed_ms;
    data[31] = (float)joint_sysid_debug.phase;
    data[32] = (float)joint_sysid_debug.reason;
    data[33] = (float)joint_sysid_debug.trial;
    data[34] = joint_sysid_debug.integral_force[0];
    data[35] = joint_sysid_debug.integral_force[1];
    data[38] = (float)(6130u + SYSID_TEST_MODE);
    data[39] = (float)frame->now_ms;
    taskEXIT_CRITICAL();

    crc = jrl_crc((const uint8_t *)data, sizeof(data));
    data[36] = (float)(crc & 0xffffu);
    data[37] = (float)(crc >> 16);
    /* 与Jetson共用UART4发送槽；忙时丢弃该次记录，不阻塞控制。 */
    {
        uint8_t tx[JRL_HEADER + 164u + 4u];
        static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};
        jrl_header(tx, JRL_SYSID_SAMPLE, 164u, 0u, (uint32_t)data[33],
                   (uint32_t)data[3], now_ns / 1000u);
        memcpy(tx + JRL_HEADER, data, sizeof(data));
        memcpy(tx + JRL_HEADER + sizeof(data), tail, sizeof(tail));
        (void)Jetson_Uart_Try_Send(tx, (uint16_t)jrl_finish(tx));
    }
}
