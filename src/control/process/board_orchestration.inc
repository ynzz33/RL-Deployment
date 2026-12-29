// 从板端 9f459e3 及当时工作区移植的过程调度；状态由单一控制线程管理，按约定排除 PACE2。

void Control_Postprocess_Request(uint8_t recovery_timeout, uint32_t now_ms) {
    if (control_postprocess.phase != CONTROL_POSTPROCESS_RUN) {
        return;
    }
    /* 任何撤力重判都保留此前已经消耗的地面恢复预算。 */
    if (fallen_process_control.lifecycle.retry > control_postprocess.recovery_retry) {
        control_postprocess.recovery_retry = fallen_process_control.lifecycle.retry;
    }
    if (recovery_timeout) {
        if (control_postprocess.recovery_retry >= fallen_process_param.recovery_retry_max) {
            control_postprocess.exhausted = 1u;
        } else {
            control_postprocess.recovery_retry++;
        }
        fallen_process_control.lifecycle.retry = control_postprocess.recovery_retry;
    }
    control_postprocess.phase = CONTROL_POSTPROCESS_WITHDRAW_WAIT;
    control_postprocess.wait_start_ms = now_ms;
    control_postprocess.flight_timing = 0u;
    control_condition.valid = 0u;
    control_condition.normal_ready = 0u;
}

void Control_Postprocess_Flight_Update(uint8_t active, uint32_t now_ms) {
    if (!active || control_postprocess.phase != CONTROL_POSTPROCESS_RUN) {
        control_postprocess.flight_timing = 0u;
        return;
    }
    if (!control_postprocess.flight_timing) {
        control_postprocess.flight_timing = 1u;
        control_postprocess.flight_start_ms = now_ms;
    } else if ((uint32_t)(now_ms - control_postprocess.flight_start_ms) >= 5000u) {
        Control_Postprocess_Request(0u, now_ms);
    }
}

uint8_t Control_Postprocess_Inhibited(void) {
    return (uint8_t)(control_postprocess.phase != CONTROL_POSTPROCESS_RUN);
}

void Control_Detection_Recheck_Begin(control_frame_t* frame) {
    Air_Detection_Reset(&air_detection);
    Fallen_Detection_Reset(&fallen_detection);
    Control_Condition_Reset(&control_condition);
    frame->landed = 0u;
}

void Control_Detection_Stair_Pause(control_frame_t* frame) {
    control_condition.valid = 0u;
    control_condition.normal_ready = 0u;
    air_detection.valid = 0u;
    air_detection.applied = 0u;
    fallen_detection.valid = 0u;
    frame->landed = 0u;
    stair_detection.trigger = 0u;
    stair_detection.flags =
        (uint16_t)(STAIR_DETECT_PAUSED | (machine->stair.detection.confirmed ? STAIR_DETECT_CONFIRMED : 0u));
}

void Control_Detection_Stair_Update(control_frame_t* frame, uint8_t request) {
    // 主动跳跃占用动作期间，自动台阶不得争用同一执行器输出。
    if (jump_process.phase != JUMP_PROCESS_IDLE || frame->rc.jump_sticks_active) {
        Stair_Detection_Disarm(&stair_detection);
        return;
    }
    stair_detection_input_t input;
    stair_process_input_t process_input;
    if (machine->stair.mode == STAIR_MODE_OFF) {
        Stair_Detection_Reset(&stair_detection);
        return;
    }
    memset(&input, 0, sizeof(input));
    input.angle[0] = Angle_Wrap_Pi(frame->left.output.virtual_leg_angle - frame->imu.pitch_world);
    input.angle[1] = Angle_Wrap_Pi(frame->right.output.virtual_leg_angle - frame->imu.pitch_world);
    input.rate[0] = frame->left.output.d_virtual_leg_angle - frame->imu.gyro_rad_s[1];
    input.rate[1] = frame->right.output.d_virtual_leg_angle - frame->imu.gyro_rad_s[1];
    input.reference[0] = machine->lqr.reference.leg_trim[0];
    input.reference[1] = machine->lqr.reference.leg_trim[1];
    /* 检测先于本拍LQR更新：复用最近有效普通控制拍的融合速度，不重复推进估计器。 */
    input.permit =
        (uint8_t)(frame->left.output.virtual_leg_length >= machine->stair.detection.minimum_length &&
                  frame->right.output.virtual_leg_length >= machine->stair.detection.minimum_length &&
                  lqr_state.valid && lqr_state.ds_kf > machine->stair.detection.minimum_forward_speed &&
                  request && frame->drive_permit && frame->joint_ready && control_condition.valid &&
                  control_condition.condition == CONTROL_NORMAL && control_condition.normal_ready &&
                  output_task_lqr_engaged() && !Control_Postprocess_Inhibited());
    Stair_Detection_Update(&stair_detection, &machine->stair.detection, &input, frame->process_dt);
    // 动作开始会立刻清空判据，在同拍暂停检测前保存触发证据。
    diagnostic.stair_flags = stair_detection.flags;
    if (input.permit) {
        for (unsigned i = 0; i < 2; ++i) {
            diagnostic.stair_deviation[i] = stair_detection.deviation[i];
            diagnostic.stair_acceleration[i] = stair_detection.acceleration[i].out;
        }
    }
    if (machine->stair.mode != STAIR_MODE_AUTO || !machine->stair.detection.confirmed ||
        !stair_detection.trigger) {
        return;
    }
    memset(&process_input, 0, sizeof(process_input));
    process_input.leg[0] = &frame->left;
    process_input.leg[1] = &frame->right;
    process_input.permit = input.permit;
    process_input.now_ms = frame->now_ms;
    if (Stair_Process_Begin(&stair_process, &machine->stair.process, &process_input)) {
        Stair_Detection_Disarm(&stair_detection);
        Control_Detection_Stair_Pause(frame);
    }
}

void Control_Detection_Observe(control_frame_t* frame, uint8_t request) {
    air_input_t input;
    uint8_t was_flight;
    uint8_t normal_running;
    uint8_t zero_effort;
    memset(&input, 0, sizeof(input));
    input.imu = &frame->imu;
    input.leg[0] = &frame->left;
    input.leg[1] = &frame->right;
    input.joint_ready = frame->joint_ready;
    input.elapsed_dt = frame->process_dt;
    for (uint8_t side = 0u; side < 2u; side++) {
        for (uint8_t i = 0u; i < 2u; i++) {
            input.torque[side][i] = frame->joint_torque[side * 2u + i];
        }
    }
    normal_running =
        (uint8_t)(request && frame->drive_permit && control_condition.valid &&
                  control_condition.condition == CONTROL_NORMAL && control_condition.normal_ready);
    /* 先观察FALLEN；AIR是否初始化不能阻止该观测或后续FALLEN选路。 */
    zero_effort = (uint8_t)(!request || !frame->drive_permit || !control_condition.started);
    Control_Condition_Observe(&control_condition,
                              &frame->imu,
                              &frame->left,
                              &frame->right,
                              frame->height,
                              frame->height_valid,
                              zero_effort,
                              normal_running,
                              frame->process_dt);
    was_flight = air_detection.flight;
    Air_Detection_Update(&air_detection, &input);
    frame->landed = (uint8_t)(was_flight && !air_detection.flight && air_detection.valid);
}

uint8_t Control_Detection_Update(control_frame_t* frame, bool rl_handover, bool stair_selected) {
    control_condition_type_t previous;
    uint8_t request;
    uint8_t stair_rechecking = 0u;

    request = (uint8_t)(frame->rc.online && frame->rc.mode.rc_enable &&
                        frame->rc.mode.strategy == CTRL_STRATEGY_LQR && frame->rc.mode.engage);
    if (!request) {
        memset(&control_postprocess, 0, sizeof(control_postprocess));
    }
    frame->landed = 0u;
    if (Stair_Process_Owns_Output(&stair_process)) {
        if (!request || !stair_selected || machine->stair.mode != STAIR_MODE_AUTO) {
            /* 退出投入即作废动作；再次投入从新反馈初判，不续跑旧阶段。 */
            Stair_Process_Abort(&stair_process, STAIR_EXIT_CANCELLED, frame->now_ms);
            Control_Detection_Recheck_Begin(frame);
            Stair_Process_Reset(&stair_process);
            Stair_Detection_Disarm(&stair_detection);
        } else {
            if (!frame->drive_permit || !frame->joint_ready) {
                Stair_Process_Abort(&stair_process, STAIR_EXIT_INPUT, frame->now_ms);
            }
            if (Stair_Process_Advance_Exit(&stair_process, &machine->stair.process, frame->now_ms)) {
                Control_Detection_Recheck_Begin(frame);
            }
            if (stair_process.phase != STAIR_PROCESS_RECHECK) {
                if (stair_process.phase == STAIR_PROCESS_RETRACT ||
                    stair_process.phase == STAIR_PROCESS_ALIGN) {
                    /* 与普通自起一样持续观察，仍由台阶锁存归属，不发布落地/倒地切换。 */
                    Control_Detection_Observe(frame, request);
                    control_condition.valid = control_condition.normal_ready = 0u;
                    frame->landed = 0u;
                    stair_detection.trigger = 0u;
                    stair_detection.flags = STAIR_DETECT_PAUSED;
                } else {
                    Control_Detection_Stair_Pause(frame);
                }
                return 0u;
            }
            stair_rechecking = 1u;
        }
    }
    if (control_postprocess.phase == CONTROL_POSTPROCESS_WITHDRAW_WAIT) {
        control_condition.valid = 0u;
        if (!control_postprocess.exhausted &&
            (float)(uint32_t)(frame->now_ms - control_postprocess.wait_start_ms) * 0.001f + 1.0e-6f >=
                fallen_process_param.retry_wait) {
            /* 本拍保持撤力；下一拍才开始新的初判，不把历史复位当作落地。 */
            Air_Detection_Reset(&air_detection);
            Control_Condition_Reset(&control_condition);
            Fallen_Process_Reset(&fallen_process_control);
            fallen_process_control.lifecycle.retry = control_postprocess.recovery_retry;
            control_postprocess.phase = CONTROL_POSTPROCESS_RECHECK;
        }
        return 0u;
    }
    previous = control_condition.condition;
    Control_Detection_Observe(frame, request);

    Control_Condition_Select(&control_condition,
                             &air_detection,
                             request,
                             frame->drive_permit,
                             (uint8_t)(fallen_process_control.lifecycle.phase == FALLEN_PROCESS_DONE),
                             rl_handover);
    frame->fallen = (uint8_t)(control_condition.started && control_condition.condition == CONTROL_FALLEN);
    robot_state.fallen = frame->fallen;
    frame->nonfallen_drive_permit = (uint8_t)(frame->drive_permit && !frame->fallen);
    if (control_condition.valid && control_condition.condition == CONTROL_FALLEN &&
        previous != CONTROL_FALLEN) {
        frame->landed = 0u;
    }
    if (control_postprocess.phase == CONTROL_POSTPROCESS_RECHECK) {
        /* 重判过程不发布落地事件，只有有效的新判断才能重新开放处理。 */
        frame->landed = 0u;
        if (control_condition.valid) {
            control_postprocess.phase = CONTROL_POSTPROCESS_RUN;
        }
    }
    if (stair_rechecking) {
        frame->landed = 0u;
        if (control_condition.valid) {
            Stair_Process_Reset(&stair_process);
            Stair_Detection_Disarm(&stair_detection);
        }
    } else if (stair_selected && request) {
        Control_Detection_Stair_Update(frame, request);
    } else {
        // 纯行进保留普通平衡、离地和倒地观察，清除台阶判据的连续计时与导数历史。
        Stair_Detection_Disarm(&stair_detection);
    }
    return (uint8_t)(control_condition.valid && control_condition.condition == CONTROL_FALLEN &&
                     previous != CONTROL_FALLEN);
}

void Air_Process_Update(control_frame_t* frame) {
    uint8_t active;
    uint8_t was_active;
    uint8_t precontact;

    was_active = lqr_state.air_control;
    active = (uint8_t)(control_condition.valid && control_condition.condition == CONTROL_FLIGHT &&
                       air_param.enabled && air_param.control_enabled && air_detection.flight);
    /* 压缩候选已开始计时：保持AIR选路，只提前接入腿长环吸收落地冲击。 */
    precontact =
        (uint8_t)(active && air_param.compression_enabled &&
                  (air_detection.landing[0].elapsed > 0.0f || air_detection.landing[1].elapsed > 0.0f));
    frame->landed = (uint8_t)(frame->landed && control_condition.valid && air_param.control_enabled);
    if (frame->landed) {
        rc_command.leg_length_target = 0.2f;
        frame->rc.leg_length_target = rc_command.leg_length_target;
    }
    if (active != was_active) {
        reset_normal14();
        lqr_state.yaw_target = lqr_state.x[LQR_X_PHI];
    }
    lqr_state.air_control = active;
    lqr_state.air_release = (uint8_t)(active && !precontact);
    lqr_state.air_hip_max = air_param.hip_max;
    air_detection.applied = active;
}

void Control_Model_Prepare(control_frame_t* frame) {
    uint8_t enabled = 0u;
    ctrl_strategy_t strategy = frame->rc.mode.strategy;

    if (frame->drive_permit && frame->rc.mode.rc_enable && frame->rc.mode.engage) {
        if (strategy == CTRL_STRATEGY_LQR) {
            if (Stair_Process_Owns_Output(&stair_process) && !control_condition.valid) {
                enabled = LEG_COMP_GRAVITY_WORLD;
            } else if (control_condition.valid && control_condition.condition == CONTROL_FALLEN &&
                       fallen_process_control.lifecycle.enabled) {
                enabled = LEG_COMP_GRAVITY_WORLD;
            } else if (control_condition.valid && control_condition.condition != CONTROL_FALLEN) {
                enabled = LEG_COMP_GRAVITY;
            }
            if (GAS_SPRING_COMP_ENABLE && config.spring_compensation) {
                enabled |= LEG_COMP_SPRING;
            }
        }
    }
    if (!config.gravity_compensation)
        enabled &= ~(LEG_COMP_GRAVITY | LEG_COMP_GRAVITY_WORLD);
    frame->compensation_requested = enabled;
    Leg_Compensation_Prepare(&frame->compensation, &frame->left, &frame->right, &frame->imu, enabled);
}

void Control_State_Update(control_frame_t* frame, uint8_t reset_velocity) {
    if (!LQR_State_Update(&lqr_state, &frame->imu, &frame->left, &frame->right, frame->wheel_vel)) {
        Slip_Reset(&slip_control);
        lqr_state.air_control = 0u;
        lqr_state.air_release = 0u;
        air_detection.applied = 0u;
        control_condition.valid = 0u;
        return;
    }
    Air_Process_Update(frame);
    if (reset_velocity || !slip_control.initialized) {
        Slip_Init(&slip_control, lqr_state.ds_raw, lqr_state.a_fwd);
    } else {
        (void)Slip_Update_Contact(&slip_control,
                                  lqr_state.ds_raw,
                                  lqr_state.a_fwd,
                                  MACHINE_LQR_DT,
                                  (uint8_t)(!lqr_state.air_control || !air_detection.flight));
    }
    if (!slip_control.valid) {
        lqr_state.valid = 0u;
        Slip_Reset(&slip_control);
        return;
    }
    lqr_state.ds_kf = slip_control.velocity;
    lqr_state.x[LQR_X_DS] = slip_control.velocity;
    lqr_state.x[LQR_X_S] = 0.0f;
}

uint8_t LQR_Engage_Update(control_frame_t* frame) {
    uint8_t ready;

    ready = (uint8_t)(lqr_state.valid && (control_condition.condition == CONTROL_FALLEN
                                              ? frame->nonfallen_drive_permit
                                              : (frame->drive_permit && control_condition.valid)));
    if (!ready) {
        lqr_running = 0u;
    } else if (!lqr_running) {
        if (fallen_process_control.lifecycle.recovered) {
            LQR_Init(&lqr_state);
            Control_State_Update(frame, 1u);
            fallen_process_control.lifecycle.recovered = 0u;
        }
        LQR_Enable_Latch(&lqr_state, &frame->rc);
        Leg_Balance_Reset(&leg_balance);
        reset_normal14();
        lqr_running = true;
    }
    return lqr_running;
}

void LQR_Idle(void) {
    reset_normal14();
    motion_guard = {};
    lqr_running = 0u;
    Leg_Balance_Reset(&leg_balance);
    lqr_state.air_control = 0u;
    lqr_state.air_release = 0u;
    air_detection.applied = 0u;
}

void Control_Stair_Balance_Reset(void) {
    LQR_Idle();
    Slip_Reset(&slip_control);
    LQR_Init(&lqr_state);
    lqr_state.valid = 0u;
    Fallen_Process_Init(&stair_normal_control);
}

void Compute_Stair(control_frame_t* frame, torque_output_t* torque) {
    const stair_process_input_t input = [&] {
        stair_process_input_t value{};
        Assign_Board_Parameter(value.leg, {&frame->left, &frame->right});
        value.compensation = &frame->compensation;
        value.now_ms = frame->now_ms;
        value.permit = (uint8_t)(frame->drive_permit && frame->joint_ready &&
                                 frame->rc.mode.strategy == CTRL_STRATEGY_LQR && frame->rc.mode.engage);
        return value;
    }();
    if (stair_process.phase == STAIR_PROCESS_RETRACT || stair_process.phase == STAIR_PROCESS_ALIGN) {
        uint8_t route;
        uint8_t reason;
        stair_process.total_elapsed = (float)(uint32_t)(input.now_ms - stair_process.begin_ms) * 0.001f;
        if (!input.permit ||
            (uint32_t)(input.now_ms - stair_process.begin_ms) >= machine->stair.process.total_timeout_ms) {
            Stair_Process_Abort(
                &stair_process, input.permit ? STAIR_EXIT_TOTAL_TIMEOUT : STAIR_EXIT_INPUT, input.now_ms);
            return;
        }
        if (stair_normal_control.lifecycle.phase == FALLEN_PROCESS_IDLE) {
            /* 后摆曾暂停观测；从委托自起入口重新播种，后续持续观察直到交接。 */
            Air_Detection_Reset(&air_detection);
            Fallen_Detection_Reset(&fallen_detection);
            if (!Fallen_Process_Begin_Retract(
                    &stair_normal_control, &frame->imu, &frame->left, &frame->right)) {
                Stair_Process_Abort(&stair_process, STAIR_EXIT_INPUT, input.now_ms);
                return;
            }
        }
        route = stair_normal_control.lifecycle.phase == FALLEN_PROCESS_DONE
                    ? FALLEN_PROCESS_ROUTE_BALANCE
                    : Fallen_Process_Update(&stair_normal_control,
                                            &frame->imu,
                                            &frame->left,
                                            &frame->right,
                                            &frame->compensation,
                                            input.permit,
                                            machine->stair.process.angle_rate,
                                            frame->process_dt,
                                            torque);
        stair_process.elapsed = stair_normal_control.lifecycle.elapsed;
        for (uint8_t i = 0u; i < 2u; i++) {
            stair_process.length_target[i] = stair_normal_control.actuator.length_ramp[i].out;
            stair_process.angle_ramp[i].out = stair_normal_control.actuator.angle_target[i];
        }
        if (route == FALLEN_PROCESS_ROUTE_BALANCE) {
            if (Compute_LQR_Recovery_Handoff(frame, &stair_normal_control, 0u, 1u, torque)) {
                Stair_Process_Complete(&stair_process, input.now_ms);
                Stair_Detection_Disarm(&stair_detection);
                /* 已在同拍重建并投入LQR，下一拍不能再次做退出复位。 */
                stair_owned_previous = 0u;
            } else if (stair_normal_control.lifecycle.phase == FALLEN_PROCESS_FAILED) {
                Stair_Process_Abort(&stair_process, STAIR_EXIT_MAPPING, input.now_ms);
            }
        } else if (stair_normal_control.lifecycle.phase == FALLEN_PROCESS_FAILED ||
                   route != FALLEN_PROCESS_ROUTE_PREPARE || !torque->valid) {
            Torque_Output_Clear(torque);
            reason = STAIR_EXIT_MAPPING;
            if (stair_normal_control.lifecycle.fault == FALLEN_PROCESS_TIMEOUT) {
                reason = stair_process.phase == STAIR_PROCESS_ALIGN ? STAIR_EXIT_ALIGN_TIMEOUT
                                                                    : STAIR_EXIT_RETRACT_TIMEOUT;
            } else if (stair_normal_control.lifecycle.fault == FALLEN_PROCESS_BAD_POSE) {
                reason = STAIR_EXIT_POSE;
            } else if (stair_normal_control.lifecycle.fault == FALLEN_PROCESS_BAD_INPUT) {
                reason = STAIR_EXIT_INPUT;
            }
            Stair_Process_Abort(&stair_process, reason, input.now_ms);
        } else {
            if (stair_normal_control.lifecycle.phase == FALLEN_PROCESS_SWING) {
                stair_process.phase = STAIR_PROCESS_ALIGN;
            }
        }
        return;
    }
    Stair_Process_Update(&stair_process, &machine->stair.process, &input, frame->process_dt, torque);
}

void Compute_LQR(const control_frame_t* frame, torque_output_t* torque) {
    Torque_Output_Clear(torque);
    rc_command_t command = frame->rc;
    if (lqr_state.air_control) {
        command.velocity_target = 0.0f;
        command.yaw_rate_target = 0.0f;
    }
    if (!lqr_state.valid || !LQR_Reference_Update(&lqr_state, &command))
        return;
    if (!lqr_state.air_control) {
        compute_normal14(*torque);
        return;
    }

    // 空中仍取 J1 的腿摆子矩阵。C22 只用于接地 NORMAL。
    motion_guard = {};
    lqr14::Input in{};
    std::copy_n(lqr_state.x, LQR_X_NUM, in.x.begin());
    std::copy_n(lqr_state.target, LQR_X_NUM, in.target.begin());
    std::copy_n(lqr_state.len, 2, in.length.begin());
    float tp[2]{};
    if (air_bank.airSwing(in, lqr_state.air_hip_max, tp)) {
        torque->valid = Leg_Air_Output(&leg_balance, &lqr_state, &frame->left, &frame->right,
                                       &frame->compensation, tp, MACHINE_LQR_DT, torque);
    }
}

uint8_t Compute_LQR_Recovery_Handoff(control_frame_t* frame,
                                     fallen_process_ctx_t* state,
                                     uint8_t was_done,
                                     uint8_t refresh_state,
                                     torque_output_t* torque) {
    Control_Condition_Recovery_Ready(&control_condition);
    if (!control_condition.valid) {
        Torque_Output_Clear(torque);
        return 0u;
    }
    if (refresh_state) {
        frame->fallen = 0u;
        robot_state.fallen = 0u;
        frame->nonfallen_drive_permit = frame->drive_permit;
        Control_State_Update(frame, 1u);
    }
    /* 同拍从自起交给平衡，更新为普通姿态输入，避免沿用自起补偿。 */
    Control_Model_Prepare(frame);
    Air_Process_Update(frame);
    if (!was_done) {
        if (LQR_Engage_Update(frame)) {
            Compute_LQR(frame, torque);
        } else {
            Fallen_Process_Fail(state, FALLEN_PROCESS_GATED);
        }
    }
    if (!torque->valid) {
        Fallen_Process_Fail(state, FALLEN_PROCESS_BAD_INPUT);
        Torque_Output_Clear(torque);
        LQR_Idle();
        control_condition.condition = CONTROL_FALLEN;
        control_condition.normal_ready = 0u;
    }
    control_condition.normal_ready =
        (uint8_t)(control_condition.valid && control_condition.condition == CONTROL_NORMAL && torque->valid);
    return torque->valid;
}

void Compute_LQR_Fallen_Process(control_frame_t* frame, torque_output_t* torque) {
    uint8_t permit;
    uint8_t route;
    uint8_t was_done;

    permit = frame->recovery_permit;
    was_done = (uint8_t)(fallen_process_control.lifecycle.phase == FALLEN_PROCESS_DONE);
    if (was_done && permit && LQR_Engage_Update(frame)) {
        Compute_LQR(frame, torque);
    }
    if (fallen_process_control.lifecycle.retry < control_postprocess.recovery_retry) {
        fallen_process_control.lifecycle.retry = control_postprocess.recovery_retry;
    }
    route = Fallen_Process_Update(&fallen_process_control,
                                  &frame->imu,
                                  &frame->left,
                                  &frame->right,
                                  &frame->compensation,
                                  permit,
                                  fallen_process_param.angle_rate,
                                  frame->process_dt,
                                  torque);
    if (fallen_process_control.lifecycle.phase == FALLEN_PROCESS_FAILED &&
        fallen_process_control.lifecycle.fault == FALLEN_PROCESS_TIMEOUT) {
        Control_Postprocess_Request(1u, frame->now_ms);
    }
    if (route == FALLEN_PROCESS_ROUTE_BALANCE) {
        (void)Compute_LQR_Recovery_Handoff(frame, &fallen_process_control, was_done, 0u, torque);
    } else {
        LQR_Idle();
    }
}
