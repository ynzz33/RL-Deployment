// 单拍控制调度：安全检查、模式切换和 LQR/RL 输出。
#include "chassis_control.hpp"
#include "control/math.hpp"
#include <stdexcept>
#include <chrono>

namespace direct::control {
ChassisControl::ChassisControl(const ChassisConfig& config, const lqr14::Bank& bank)
    : config_(config), estimator_(config), lqr_(config, bank), rl_(config), jump_switch_(config.rl.jump_policy),
      safety_(config) {
    if (config.rl.supermimic_jump && (config.rl.recurrent_walk == config.rl.walk8300 || !config.rl.step_model_available ||
        config.rl.jump_model_available || config.rl.alt_walk_model_available || config.rl.down_model_available))
        throw std::invalid_argument("Incompatible SuperMimic jump configuration");
    if (config.upper_length <= 0 || config.lower_length <= 0 || config.wheel_reduction <= 0 ||
        config.min_leg_length <= 0 || config.max_leg_length < config.min_leg_length ||
        config.rl.action_timeout_ns <= 0 || config.serial_timeout_ns <= 0 ||
        config.active_dm_timeout_ns <= 0 || config.dji_timeout_ns <= 0 || config.rl.ready_timeout_ns <= 0 ||
        config.rl.terminal_timeout_ns <= 0)
        throw std::invalid_argument("Invalid chassis geometry or timing configuration");
    reset();
}

void ChassisControl::clear_session() {
    if (safety_.fault() != Status::Idle)
        need_recovery_action_ = true;
    capture_hold_begin_ns_ = -1;
    ++generation_;
    tick_ = 0;
    fallen_since_ns_ = ready_lost_ns_ = -1;
    active_ = Mode::Idle;
    lqr_.reset();
    rl_.reset();
    roll_notch_ = {};
    down_ramp_ = {};
    step_.interrupt();
    step_prepare_ns_ = 0;
    down_selected_ = walk_wait_center_ = false;
    held_ = {};
    action_ = {};
    accepted_policy_ = {};
    policy_accepted_ns_ = 0;
    action_profile_ = PolicyProfile::Walk;
    pending_ = action_ready_ = action_unused_ = rl_failed_ = false;
    jump_switch_ = JumpPolicySwitch(config_.rl.jump_policy);
    sm_jump_.reset();
}

void ChassisControl::reset() {
    clear_session();
    estimator_.reset();
    last_ns_ = -1;
    safety_.restart_session();
}

void ChassisControl::notify_transport_fault() {
    safety_.trip(Status::TransportFault);
    clear_session();
}

void ChassisControl::notify_output_failure(Status reason) {
    if (reason == Status::Running || reason == Status::Idle)
        reason = Status::TransportFault;
    safety_.trip(reason);
    clear_session();
}

void ChassisControl::notify_stop() {
    safety_.trip(Status::Stopped);
    clear_session();
}

bool ChassisControl::accept_policy(const PolicyResult& result, int64_t now) {
    returned_policy_ = result;
    policy_received_ns_ = now;
    result_event_ = true;
    result_accepted_ = false;
    const auto& input = result.input;
    if (active_ != Mode::Rl || !pending_ || input.generation != generation_ ||
        input.sequence != pending_input_.sequence || input.requested_ns != pending_input_.requested_ns ||
        input.profile != pending_input_.profile || now < input.requested_ns ||
        now - input.requested_ns >= config_.rl.action_timeout_ns) {
        ++rejected_results_;
        return false;
    }
    pending_ = false;
    // 仅接受本代次、本序号在一个策略周期内返回的完整动作和记忆。
    if (pending_input_.walk_memory &&
        (!result.valid || !finite(result.action) || !result.walk_next || !finite(*result.walk_next) ||
         (config_.rl.supermimic_jump && !SuperMimicJump::valid_phase(pending_input_, *result.walk_next)) ||
         now - input.requested_ns >= 10000000)) {
        ++rejected_results_;
        rl_failed_ = true;
        return false;
    }
    if (!result.valid || !finite(result.action)) {
        ++rejected_results_;
        // 推理失败不发布动作，撤销已持有候选，再按独立的持续不可用期限处理。
        action_ready_ = action_unused_ = false;
        held_ = {};
        if (ready_lost_ns_ < 0)
            ready_lost_ns_ = now;
        return false;
    }
    for (unsigned i = 0; i < action_size; ++i)
        action_[i] = clip(result.action[i], config_.rl.action_clip);
    action_ns_ = input.requested_ns;
    action_profile_ = input.profile;
    accepted_policy_ = result;
    policy_accepted_ns_ = now;
    result_accepted_ = true;
    action_ready_ = action_unused_ = true;
    ready_lost_ns_ = -1;
    return true;
}

void ChassisControl::run_rl(const FeedbackFrame& in,
                            const EstimatedFeedback& state,
                            const ControlRequest& request,
                            TickResult& out) {
    // 1. 检查终止姿态和推理时序，按 PD 节拍采样反馈。
    if (state.imu.gravity[2] > config_.rl.terminal_gravity_z) {
        if (fallen_since_ns_ < 0)
            fallen_since_ns_ = in.now_ns;
        rl_failed_ |= in.now_ns - fallen_since_ns_ >= config_.rl.terminal_timeout_ns;
    } else
        fallen_since_ns_ = -1;
    const bool policy_due = tick_ % ChassisConfig::policy_divisor == 0;
    if (pending_ && pending_input_.walk_memory &&
        (policy_due || in.now_ns - pending_input_.requested_ns >= 10000000))
        rl_failed_ = true;
    if (rl_failed_) {
        held_ = {};
        pending_ = action_ready_ = false;
        out.dispatch = true;
        out.status = Status::RlFailed;
        return;
    }
    const bool pd_due = tick_ % ChassisConfig::rl_divisor == 0;
    if (pending_ && in.now_ns - pending_input_.requested_ns >= config_.rl.action_timeout_ns)
        pending_ = false;
    if (pd_due && !rl_.sample(in, state)) {
        held_ = {};
        out.dispatch = true;
        out.status = Status::CalculationFailed;
        return;
    }
    // 2. 使用连续历史选择策略，发布异步推理请求。
    const bool request_due = policy_due && !pending_ && (!rl_.warmup_started() || rl_.warmed());
    const bool manual_notch = config_.rl.walk_roll_notch != WalkNotch::Off && config_.rl.recurrent_walk &&
                              request.step_walk_switch && !request.alt_walk && !out.step_handback &&
                              !request.step_standby && !request.step_selected && !request.jump_policy_standby &&
                              !request.down_observe && !request.height_capture.active;
    if (!manual_notch)
        roll_notch_ = {};
    const bool embedded = config_.rl.supermimic_jump;
    if (!request.jump_policy_standby)
        sm_jump_.reset();
    bool jumping = false;
    if (request_due && !embedded) {
        const auto& process = lqr_.diagnostics();
        const float force = 0.5f * (process.support_force[0] + process.support_force[1]);
        const uint32_t flags = (request.jump_policy_standby ? 1u : 0u) | (request.jump ? 2u : 0u) |
                               (process.air_valid ? 4u : 0u);
        const float low = config_.walk_leg_min();
        const bool legs_ready = jump_switch_.phase == JumpPolicySwitch::Crouch &&
            std::all_of(state.legs.begin(), state.legs.end(), [low](const auto& leg) {
                return leg.valid && std::abs(leg.length - low) <= JumpPolicyConfig::crouch_tolerance_m;
            }) && std::all_of(in.motor_received_ns.begin(), in.motor_received_ns.begin()+4,
                [&](int64_t ns) { return in.now_ns - ns <= config_.hip_poll_after_ns; });
        jumping = jump_switch_.update(flags, uint32_t(generation_),
            uint64_t(in.now_ns / 1000), force, legs_ready, config_.rl.step_model_available);
    }
    // 只在蓄力期间覆盖 CH5，保证 Walk 当前帧、历史和中间 PD 拍记录一致。
    if (!embedded && request.jump_policy_standby && jump_switch_.phase == JumpPolicySwitch::Crouch) {
        out.command.jump_crouching = true;
        out.command.leg_length = config_.walk_leg_min();
    }
    if (request_due) {
        const bool warmup = !rl_.warmup_started();
        if (!rl_.build(out.command, pending_input_)) {
            held_ = {};
            out.dispatch = true;
            out.status = Status::CalculationFailed;
            return;
        }
        JumpPolicyInput jump_input{};
        if (!embedded) {
            JumpPolicyInput flat{};
            std::copy(pending_input_.observation.begin(), pending_input_.observation.end(), flat.begin());
            std::copy(pending_input_.history.begin(), pending_input_.history.end(), flat.begin() + observation_size);
            jump_input = jump_switch_.input(flat);
        }
        // 到达接近指令后锁定 Down。降速、摇杆回中和中间落地都不切换模型。
        if (config_.rl.down_model_available && request.down_observe && request.down_target_ready &&
            !jumping && !warmup)
            down_selected_ = true;
        pending_input_.profile = walk_step_profile(request);
        if (pending_input_.profile == PolicyProfile::Walk) {
            if (down_selected_)
                pending_input_.profile = PolicyProfile::Down;
            else if (jumping)
                pending_input_.profile = PolicyProfile::Jump;
        }
        if (jump_switch_.phase == JumpPolicySwitch::Fault ||
            ((jumping || out.command.jump_crouching) && !config_.rl.jump_model_available) ||
            (request.step_selected && !config_.rl.step_model_available)) {
            out.status =
                jump_switch_.phase == JumpPolicySwitch::Fault ? Status::RlFailed : Status::PolicyUnavailable;
            held_ = {};
            out.dispatch = true;
            return;
        }
        if (jumping) {
            std::copy_n(jump_input.begin(), observation_size, pending_input_.observation.begin());
            std::copy_n(jump_input.begin() + observation_size, history_size, pending_input_.history.begin());
        }
        pending_input_.walk_memory.reset();
        const bool jump_slot = embedded && request.jump_policy_standby;
        if ((config_.rl.recurrent_walk || jump_slot) && pending_input_.profile == PolicyProfile::Walk) {
            // 同一 Walk 内跨档延续。首拍、跨代及从其他模型返回均从全零开始。
            auto& memory = pending_input_.walk_memory.emplace();
            const auto& last = accepted_policy_;
            if (last.valid && last.input.generation == generation_ && last.input.sequence == sequence_ &&
                uses_walk_memory(last.input.profile) && last.walk_next)
                memory = *last.walk_next;
            if (embedded && !warmup) {
                const auto& process = lqr_.diagnostics();
                const float force = .5f * (process.support_force[0] + process.support_force[1]);
                if (!sm_jump_.prepare(pending_input_, request, process.air_valid && std::isfinite(force),
                                      force > config_.rl.jump_policy.force_threshold)) {
                    out.status = Status::RlFailed;
                    held_ = {};
                    out.dispatch = true;
                    return;
                }
                out.command.jump_crouching = pending_input_.profile == PolicyProfile::SuperMimicJump &&
                                             memory[SuperMimicJump::phase_index] < SuperMimicJump::preload_end;
            }
            // 待定与动作结束时仍用 8300。仅 4500 跳跃相位携带 139 维记忆。
            if (!config_.rl.recurrent_walk && pending_input_.profile == PolicyProfile::Walk)
                pending_input_.walk_memory.reset();
        }
        if (warmup) {
            action_ = {};
            rl_.action_adopted(action_);
            action_ns_ = in.now_ns;
            action_ready_ = true;
        } else {
            // 只改模型当前观测。history 末帧、保护和实体 PD 保留原值；15、18 是轮速。
            if (manual_notch && pending_input_.profile == PolicyProfile::Walk) {
                static_assert(ChassisConfig::policy_divisor == 10 && ChassisConfig::dt == .001f);
                constexpr std::array<unsigned, 5> channels{0, 13, 14, 16, 17};
                const auto count = config_.rl.walk_roll_notch == WalkNotch::GyroAndHips ? channels.size() : 1u;
                for (unsigned i = 0; i < count; ++i) {
                    auto& value = pending_input_.observation[channels[i]];
                    value = roll_notch_[i].step(value);
                }
            } else {
                roll_notch_ = {};
            }
            pending_input_.generation = generation_;
            pending_input_.sequence = ++sequence_;
            pending_input_.requested_ns = in.now_ns;
            pending_input_.step_prepare_ns = step_prepare_ns_;
            pending_input_.step_standby = request.step_standby;
            pending_ = out.policy_requested = true;
            out.policy = pending_input_;
        }
    }
    // 3. 检查动作就绪与有效期，再按 PD 节拍计算并保持力矩。
    if (!action_ready_) {
        if (ready_lost_ns_ < 0)
            ready_lost_ns_ = in.now_ns;
        out.dispatch = true;
        held_ = {};
        out.permit = false;
        out.status = in.now_ns - ready_lost_ns_ >= config_.rl.ready_timeout_ns ? Status::PolicyTimeout
                                                                               : Status::WaitingPolicy;
        return;
    }
    ready_lost_ns_ = -1;
    if (in.now_ns - action_ns_ >= config_.rl.action_timeout_ns) {
        out.dispatch = pd_due || held_.valid;
        held_ = {};
        out.status = Status::PolicyTimeout;
        return;
    }
    if (pd_due) {
        auto& capture = out.capture;
        capture.pd_tick = true;
        capture.applied = accepted_policy_;
        capture.applied_valid = accepted_policy_.valid;
        capture.accepted_ns = policy_accepted_ns_;
        capture.action_used = action_;
        capture.body_gyro = state.imu.gyro;
        capture.body_acc_g = state.imu.acceleration;
        capture.pd_begin_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();
        held_ = rl_.torque(action_, action_profile_);
        capture.pd_end_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
        const auto& pd = rl_.pd_state();
        capture.pd_position = pd.position;
        capture.pd_velocity = pd.velocity;
        const auto& height = request.height_capture;
        if (height.active && !height.transitioning && capture.applied_valid &&
            std::abs(capture.applied.input.observation[8] / 5.f - height.target_m) < 1e-6f) {
            if (capture_hold_begin_ns_ < 0 || capture_hold_stage_ != height.stage) {
                capture_hold_begin_ns_ = in.now_ns;
                capture_hold_stage_ = height.stage;
            }
            capture.height_pd_hold_ns = in.now_ns - capture_hold_begin_ns_;
        } else
            capture_hold_begin_ns_ = -1;
        capture.target = pd.target;
        capture.target_unclipped = pd.target_unclipped;
        capture.torque_unclipped = pd.torque_unclipped;
        capture.torque_clipped = pd.model_torque;
        if (!held_.valid)
            out.status = Status::CalculationFailed;
        else if (action_unused_) {
            rl_.action_adopted(action_);
            action_unused_ = false;
        }
        out.dispatch = true;
    }
    // 恢复预热只推进历史，首个新策略结果到达 PD 拍之前保持零输出。
    if (need_recovery_action_ && out.status == Status::Running) {
        if (pd_due && accepted_policy_.valid && held_.valid) {
            need_recovery_action_ = false;
        } else {
            out.permit = false;
            out.status = Status::WaitingPolicy;
            held_ = {};
        }
    }
    out.candidate = held_;
    out.policy_profile = action_profile_;
}

// 过程控制器在本拍选路并生成唯一候选，含自起完成的首个正常平衡拍。
TickResult ChassisControl::tick(const FeedbackFrame& in, const ControlRequest& request) {
    // 1. 记录本拍请求，更新反馈估计。
    TickResult out{};
    out.now_ns = in.now_ns;
    out.mode = request.mode;
    out.command = request;
    const auto captured = [&]() {
        out.capture.latest_requested_sequence = sequence_;
        out.capture.rejected_results = rejected_results_;
        out.capture.returned = returned_policy_;
        out.capture.result_received_ns = policy_received_ns_;
        out.capture.result_event = result_event_;
        out.capture.result_accepted = result_accepted_;
        result_event_ = false;
        return out;
    };
    const bool had_output = held_.valid;
    const bool time_ok = in.now_ns >= 0 && (last_ns_ < 0 || in.now_ns > last_ns_);
    last_ns_ = in.now_ns;
    const auto& state = estimator_.update(in);
    // 2. 检查时间、操作目标及安全许可。
    const bool request_ok = std::isfinite(request.velocity) && std::isfinite(request.yaw_rate) &&
                            std::isfinite(request.leg_length) &&
                            request.leg_length >= config_.min_leg_length &&
                            request.leg_length <= config_.max_leg_length &&
                            (request.mode == Mode::Idle || request.mode == Mode::Lqr ||
                             request.mode == Mode::Rl || request.mode == Mode::Compensation);
    Status failure = Status::Running;
    if (!time_ok)
        failure = Status::TimeDiscontinuity;
    else if (!request_ok ||
             (request.alt_walk &&
              (!config_.rl.alt_walk_model_available || request.mode != Mode::Rl || request.step_selected ||
               request.step_standby || request.down_observe || request.jump_policy_standby || request.jump ||
               request.spin || request.height_capture.active)) ||
             (config_.rl.step_vision_max_age_ns > 0 && request.step_selected) ||
             (request.step_standby &&
             (!config_.rl.step_model_available || config_.rl.step_vision_max_age_ns <= 0 || request.step_selected)) ||
             ((request.step_selected || request.step_standby) &&
             (request.mode != Mode::Rl || request.down_observe || request.jump_policy_standby ||
              request.jump || request.spin || request.height_capture.active || request.step_walk_switch)))
        failure = Status::InvalidRequest;
    else if (request.mode == Mode::Rl && request.operator_enabled && need_recovery_action_ &&
             state.imu.valid && state.imu.gravity[2] > config_.rl.terminal_gravity_z)
        failure = Status::RlFailed;
    else if (request.mode == Mode::Lqr && request.operator_enabled && request.output_permitted &&
             !request.normal_balance && !config_.ground_recovery)
        failure = Status::PostureRequired;
    SafetyDecision safety{};
    if (failure != Status::Running) {
        safety_.trip(failure, in.now_ns);
        safety = safety_.decision();
    } else
        safety = safety_.evaluate(in, request, state.imu.valid);
    if (safety.permit && (!state.motor_valid || (request.mode != Mode::Rl && !state.valid))) {
        safety_.trip(Status::InvalidFeedback);
        safety = safety_.decision();
    }
    // 在 clear_session 前识别连续出力的 RL 回切。撤力、故障、等待策略时没有有效保持指令。
    const bool rl_handover = active_ == Mode::Rl && had_output && request.mode == Mode::Lqr && safety.permit;
    // 恢复阶段仍更新过程观测，只有本拍安全许可通过才允许直接交接。
    lqr_.observe(in, state, request, time_ok && request.output_permitted, rl_handover);
    out.process = lqr_.diagnostics();
    if (!safety.permit) {
        if (safety.fault_latched)
            need_recovery_action_ = true;
        if (active_ != Mode::Idle)
            clear_session();
        // 单独使能时沿用 H7 的零力矩轮询，让 DM 继续反馈。
        out.dispatch = had_output || safety.withdraw || safety.status == Status::ArmedNoTorque;
        out.disable_requested = safety.withdraw;
        out.enable_requested = safety.enable_requested;
        out.status = safety.status;
        out.fault_latched = safety.fault_latched;
        out.generation = generation_;
        return captured();
    }
    // 3. 处理模式切换，计算 LQR、RL 或独立补偿的候选输出。
    if (active_ != request.mode) {
        clear_session();
        active_ = request.mode;
    }
    out.tick = tick_;
    out.generation = generation_;
    out.status = Status::Running;
    out.permit = true;
    if (request.mode == Mode::Lqr || request.mode == Mode::Compensation) {
        need_recovery_action_ = false;
        held_ = lqr_.step(in, state, request);
        out.process = lqr_.diagnostics();
        out.leg_length_reset = lqr_.take_length_reset();
        out.candidate = held_;
        out.dispatch = true;
        if (!held_.valid) {
            out.status = lqr_.waiting() ? Status::WaitingObservation : Status::CalculationFailed;
            if (lqr_.waiting())
                out.permit = false;
        }
    } else {
        // 人工退出 Down 后先发零速，防止仍推杆时直接恢复普通 Walk 高速上限。
        if (down_selected_ && !request.down_observe) {
            down_selected_ = false;
            walk_wait_center_ = true;
        }
        if (walk_wait_center_) {
            out.command.velocity = out.command.yaw_rate = 0.f;
            out.command.forward_stick = 0.f;
            out.step_wait_center = request.step_standby;
            out.command.down_target_ready = false;
            if (request.velocity == 0.f && request.yaw_rate == 0.f)
                walk_wait_center_ = false;
        }
        down_ramp_.apply(out);
        if (config_.rl.step_model_available) {
            // 在原有拨杆防抖期间开始区分新旧图像，不改变遥控确认时序。
            if (in.remote_valid && in.remote_s1 == 1 && in.remote_s2 == 1) {
                if (!step_prepare_ns_)
                    step_prepare_ns_ = in.now_ns;
            } else if (!request.step_selected && !request.step_standby) {
                step_prepare_ns_ = 0;
            }
            const bool due = tick_ % ChassisConfig::policy_divisor == 0 && !pending_ && rl_.warmed();
            const auto* latest = action_ready_ && accepted_policy_.input.sequence == sequence_
                                     ? &accepted_policy_ : nullptr;
            step_.select_visual(out, config_, latest, due, in);
            step_.apply(out, config_.rl.step_forward_limit);
            if (out.step_completed) {
                walk_wait_center_ = request.velocity != 0.f || request.yaw_rate != 0.f;
                out.step_wait_center = walk_wait_center_;
            }
        }
        // Step 回切期间保持 Walk 和原高度斜坡，不把切档时已前推的左杆当作跳跃沿。
        if (out.step_handback)
            out.command.jump = out.command.jump_policy_standby = false;
        // Jump 档从待定开始独立限速，蓄力时仍由 Walk 推理。Step 和 Down 保留各自处理。
        if (!out.command.step_selected && !out.command.down_observe) {
            const auto& cfg = config_.rl;
            const float limit = out.command.jump_policy_standby ? cfg.jump_forward_limit : cfg.walk_forward_limit;
            out.command.velocity = std::min(out.command.velocity, limit);
        }
        run_rl(in, state, out.command, out);
        down_ramp_.observe(out, in);
    }
    // 4. 计算或策略失败时撤销本拍动作，下次从新代次开始。
    if (out.status == Status::CalculationFailed || out.status == Status::RlFailed ||
        out.status == Status::PolicyTimeout || out.status == Status::PolicyUnavailable) {
        safety_.trip(out.status);
        const auto fault = safety_.decision();
        clear_session();
        out.candidate = {};
        out.permit = false;
        out.dispatch = fault.withdraw || had_output;
        out.disable_requested = fault.withdraw;
        out.fault_latched = true;
        out.policy_requested = false;
        out.generation = generation_;
        return captured();
    }
    ++tick_;
    return captured();
}
}
