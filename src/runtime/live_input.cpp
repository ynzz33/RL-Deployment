// 将新接收事件转换为带有效期的控制输入。
#include "live_input.hpp"
#include "control/math.hpp"
#include "feedback_deadlines.hpp"

namespace direct::control {
namespace {
float axis(int value, int deadband) {
    return std::abs(value) > deadband ? float(value) / 660.0f : 0.0f;
}

// 返回 CH5 档位对应的腿长（m）。RL 在可达机高范围内取中点，再沿用原观测换算。
float ch5_leg_length(int wheel, Mode mode, const ChassisConfig& config) {
    const float low = mode == Mode::Rl ? config.walk_leg_min() : config.min_leg_length;
    const float high = mode == Mode::Rl ? config.walk_leg_max() : config.max_leg_length;
    return wheel < 0 ? low : wheel > 0 ? high : (low + high) * 0.5f;
}
}

LiveInput::LiveInput(const ChassisConfig& config)
    : config_(config), motors_(
                           [&] {
                               auto p = old_car_h7_profile();
                               for (auto& w : p.wheels)
                                   w.gear_ratio = config.wheel_reduction;
                               return p;
                           }(),
                           0,
                           1),
      leg_length_(config.rc.len_init) {
}

void LiveInput::remember_motor_faults(int64_t now_ns) {
    for (unsigned i = 0; i < 4; ++i) {
        const auto& hip = motors_.hips()[i];
        if (hip.fault_confirmed(now_ns)) {
            fault_after_[i] = std::max(fault_after_[i], hip.received_ns);
            motor_fault_event_ = true;
        }
    }
}

void LiveInput::motor(const DmCanFrame& frame) {
    if (frame.channel != 0 || frame.extended || frame.remote || frame.length != 8)
        return;
    if (frame.device_index == 1 && frame.can_fd)
        return; // C620 反馈使用经典 CAN 帧。
    if (frame.device_index == 0)
        for (unsigned i = 0; i < 4; ++i) {
            if ((frame.id == ChassisCalibration::hip_control_id[i] ||
                 frame.id == ChassisCalibration::hip_feedback_id[i]) &&
                (frame.host_monotonic_ns < enable_since_[i] ||
                 frame.host_monotonic_ns <= recovery_[i].first_poll))
                return;
        }
    // 同批先异常后正常也要上报一次。解除故障只认该轴更新的正常反馈。
    remember_motor_faults(frame.host_monotonic_ns);
    if (!motors_.feed(frame))
        return;
    ++motor_frames_;
    remember_motor_faults(frame.host_monotonic_ns);
    for (unsigned i = 0; i < 4; ++i) {
        const auto& hip = motors_.hips()[i];
        if (hip.seen && hip.received_ns > fault_after_[i] && hip.status_raw <= 1)
            fault_after_[i] = -1;
    }
}

void LiveInput::hip_enable_requested(uint32_t control_id, int64_t requested_ns) {
    for (unsigned i = 0; i < 4; ++i) {
        if (ChassisCalibration::hip_control_id[i] == control_id) {
            motors_.reset_hip(i);
            recovery_[i] = {};
            enable_since_[i] = requested_ns;
            return;
        }
    }
}

void LiveInput::prepare_active_hip(unsigned axis, int64_t now, MotorFrame& frame, SubmissionKind& kind) {
    auto& retry = recovery_[axis];
    const auto& hip = motors_.hips()[axis];
    if (source_fresh(now, hip.received_ns, config_.hip_poll_after_ns) &&
        (retry.first_poll < 0 || hip.status_raw == 1)) {
        retry = {};
        return;
    }
    // 首次先按原 MIT 格式请求零力矩，下一发送拍仍未收到新回包才尝试重新使能。
    // 保留最后有效时间和角度连续性，不能复用冷启动时清空解码器的流程。
    if (retry.first_poll < 0) {
        retry.first_poll = now;
    } else if (retry.last_enable < 0 || now - retry.last_enable >= config_.hip_recovery_retry_ns) {
        retry.last_enable = now;
        kind = SubmissionKind::HipReenable;
        frame.data.fill(0xff);
        frame.data[7] = 0xfc;
        return;
    }
    kind = SubmissionKind::HipPoll;
    frame = MotorOutput::encode({})[axis];
}

bool LiveInput::imu(const ImuSample& sample, int64_t received) {
    if (received < 0 || received < imu_ns_ || !finite(sample.quaternion) || !finite(sample.euler_deg) ||
        !finite(sample.gyro_deg_s) || !finite(sample.acc_g))
        return false;
    float norm = 0;
    for (float q : sample.quaternion)
        norm += q * q;
    if (!std::isfinite(norm) || norm < 1e-6f)
        return false;
    // 重复传感器包不能刷新旧姿态的有效时间。
    if (imu_counter_fault_)
        return false;
    if (imu_counter_seen_) {
        const uint32_t advance = sample.sensor_ms - imu_.sensor_ms;
        if (!advance) {
            ++imu_duplicates_;
            return false;
        }
        // 允许正常 32 位计数回绕，不把旧包/计数复位猜成新样本；重启后重建基线。
        if (advance >= 0x80000000u) {
            ++imu_backwards_;
            imu_counter_fault_ = true;
            imu_valid_ = false;
            return false;
        }
        if (sample.sensor_ms < imu_.sensor_ms)
            ++imu_wraps_;
    }
    imu_counter_seen_ = true;
    imu_ = sample;
    imu_ns_ = received;
    imu_valid_ = true;
    return true;
}

void LiveInput::update_height_dial(int wheel, int64_t received, bool reset) {
    constexpr int press = 200, neutral = 80;
    constexpr int64_t press_ns = 12'000'000, center_ns = 42'000'000;
    if (reset) {
        dial_armed_ = false;
        dial_since_ns_ = -1;
        dial_direction_ = 0;
        return;
    }
    if (!dial_armed_) {
        if (std::abs(wheel) > neutral)
            dial_since_ns_ = -1;
        else if (dial_since_ns_ < 0)
            dial_since_ns_ = received;
        else if (received - dial_since_ns_ >= center_ns) {
            dial_armed_ = true;
            dial_since_ns_ = -1;
        }
        return;
    }
    const int direction = (wheel >= press) - (wheel <= -press);
    if (!direction || direction != dial_direction_) {
        dial_direction_ = direction;
        dial_since_ns_ = received;
    } else if (received - dial_since_ns_ >= press_ns) {
        height_level_ = std::clamp(height_level_ + direction, -1, 1);
        dial_armed_ = false;
        dial_since_ns_ = -1;
        dial_direction_ = 0;
    }
}

bool LiveInput::remote(const Dr16Sample& sample, int64_t received) {
    if (received < 0 || received < remote_ns_ || sample.s1 < 1 || sample.s1 > 3 || sample.s2 < 1 ||
        sample.s2 > 3 || std::abs(sample.wheel) > 660)
        return false;
    for (int channel : sample.channels)
        if (std::abs(channel) > 660)
            return false;
    const bool new_session = !remote_valid_ || received - remote_ns_ > config_.serial_timeout_ns;
    if (new_session) {
        left_switch_ = {};
        right_switch_ = {};
        ch5_confirmed_ = false;
    }
    // 两个开关独立计时，同时变化时一起确认，避免经过未选中的组合。
    // 左下停机只看左开关。原始帧仍保存在 remote_，不延迟摇杆或刷新失联期限。
    const bool left_ready = left_switch_.ready(sample.s1, received, config_.rc_switch_hold_ns);
    const bool right_ready = right_switch_.ready(sample.s2, received, config_.rc_switch_hold_ns);
    if (left_ready && (right_ready || sample.s1 == 2)) {
        if (sample.s1 == 2 && left_switch_.confirmed != 2)
            reset_motor_session();
        left_switch_.confirmed = sample.s1;
        if (right_ready)
            right_switch_.confirmed = sample.s2;
    }
    // 左中右上只选动作。进出该组合和重连后先等拨轮回中，避免沿用旧手势。
    const bool action = (sample.s1 == 3 && sample.s2 == 1) ||
                        (left_switch_.confirmed == 3 && right_switch_.confirmed == 1);
    update_height_dial(sample.wheel, received, new_session || action);
    // 原有动作选择保持独立，回中不改变已选腿长。
    const int level = (sample.wheel > 0) - (sample.wheel < 0);
    if (new_session || level != ch5_candidate_) {
        ch5_candidate_ = level;
        ch5_since_ns_ = received;
    } else if (received - ch5_since_ns_ > ch5_hold_ns) {
        ch5_level_ = level;
        ch5_confirmed_ = true;
    }
    remote_ = sample;
    remote_ns_ = received;
    remote_valid_ = true;
    return true;
}

void LiveInput::invalidate_transport() {
    transport_valid_ = false;
    motors_.mark_discontinuity();
}

void LiveInput::invalidate_imu() {
    imu_valid_ = false;
}

void LiveInput::invalidate_remote() {
    remote_valid_ = false;
}

FeedbackFrame LiveInput::snapshot(int64_t now) const {
    auto frame = decoded_feedback(
        now, motors_.hips(), motors_.wheels(), imu_, imu_ns_, imu_valid_, remote_ns_, remote_valid_);
    frame.motors_valid &= transport_valid_;
    frame.transport_fault = !transport_valid_;
    frame.remote_channels = remote_.channels;
    frame.remote_wheel = remote_.wheel;
    frame.remote_height_level = height_level_;
    frame.remote_s1 = remote_.s1;
    frame.remote_s2 = remote_.s2;
    frame.hip_fault_confirmed |= motor_fault_event_ ||
        std::any_of(fault_after_.begin(), fault_after_.end(), [](int64_t t) { return t >= 0; });
    frame.imu_sensor_counter_fault = imu_counter_fault_;
    frame.imu_duplicate_packets = imu_duplicates_;
    frame.imu_counter_backwards = imu_backwards_;
    frame.imu_counter_wraps = imu_wraps_;
    frame.imu_valid &= !imu_counter_fault_;
    return frame;
}

Status LiveInput::output_status(int64_t now, bool enable_request) const {
    const auto frame = snapshot(now);
    const auto deadline = feedback_deadline_status(frame, config_, !enable_request);
    if (deadline != Status::Running)
        return deadline;
    if (frame.hip_fault_confirmed)
        return Status::MotorFault;
    if (!enable_request && !frame.hips_enabled)
        return Status::EnableLost;
    if (!enable_request && !frame.motors_valid)
        return Status::InvalidFeedback;
    return Status::Running;
}

ControlRequest LiveInput::request(int64_t now, bool rc_verified, bool normal_confirmed) {
    ControlRequest command{};
    command.leg_length = leg_length_;
    command.normal_balance = normal_confirmed;
    const bool online = remote_valid_ && now >= remote_ns_ && now - remote_ns_ <= config_.serial_timeout_ns;
    if (!rc_verified || !online) {
        height_capture_.reset();
        return command;
    }
    auto rc = remote_;
    rc.s1 = left_switch_.confirmed;
    rc.s2 = right_switch_.confirmed;
    command.confirmed_stop = stop_confirmed();
    // 左中右上按 CH5 选动作，右中纯行进，右下独立补偿。首次确认 CH5 前不启动自旋。
    if (rc.s1 == 3) {
        const bool select_action = rc.s2 == 1;
        command.mode = rc.s2 == 2 ? Mode::Compensation : Mode::Lqr;
        command.operator_enabled = !select_action || ch5_confirmed_;
        command.prearm_only = transport_valid_ && !command.operator_enabled;
        if (select_action && ch5_confirmed_ && remote_ns_ - ch5_since_ns_ > ch5_hold_ns) {
            command.lqr_action = ch5_level_ < 0 ? LqrAction::JumpStandby
                                 : ch5_level_ > 0 ? LqrAction::Stair
                                                  : LqrAction::Spin;
        }
    } else if (rc.s1 == 1) {
        command.mode = Mode::Rl;
        command.operator_enabled = true;
        // 双上档只选择视觉待定；非视觉旧引擎仍直接选择 Step。
        const bool step_jump = config_.rl.step_model_available &&
                               (config_.rl.jump_model_available || config_.rl.supermimic_jump);
        command.alt_walk = rc.s2 == 2 && config_.rl.alt_walk_model_available;
        command.spin = rc.s2 == 2 && !step_jump && !command.alt_walk;
        command.down_observe = rc.s2 == 1 && config_.down_observe;
        const bool step_up = rc.s2 == 1 && config_.rl.step_model_available;
        command.step_standby = step_up && config_.rl.step_vision_max_age_ns > 0;
        command.step_selected = step_up && !command.step_standby;
        command.step_walk_switch = (rc.s2 == 3 || command.alt_walk) && config_.rl.step_model_available;
        command.jump_policy_standby = step_jump ? rc.s2 == 2 && !command.alt_walk :
                                      rc.s2 == 1 && !command.down_observe && !step_up;
    }
    // 传统低档只标记待定，暂不触发跳跃。RL 仍按原手势触发。
    const bool left_forward = rc.channels[3] >= 330;
    command.jump = left_forward && command.jump_policy_standby;
    command.output_permitted = transport_valid_ && command.operator_enabled;
    const float vx = axis(rc.channels[1], config_.rc.deadband_vel);
    // 只改左上右中的普通行走。待定、蓄力、视觉回切沿用专用参数。
    const bool manual_walk = (config_.rl.recurrent_walk || config_.rl.walk8300) &&
                             command.mode == Mode::Rl && rc.s2 == 3 &&
                             !config_.static_height_capture;
    const float vmax = vx >= 0 ? config_.rc.vel_max : config_.rc.vel_max_rev;
    command.velocity = vx * (manual_walk ? 2.5f : vmax);
    command.yaw_rate = -axis(rc.channels[2], config_.rc.deadband_yaw) * (manual_walk ? 1.5f : config_.rc.yaw_max);
    command.operator_vx_unclipped = command.velocity;
    command.operator_yaw_unclipped = command.yaw_rate;
    command.forward_stick = vx;
    if (config_.static_height_capture && rc.s1 == 1 && rc.s2 == 3) {
        command.height_capture = height_capture_.update(
            now,
            rc.channels[3],
            std::clamp(leg_length_ + (0.06f - 0.02352f), config_.rl.min_height, config_.rl.max_height));
        command.velocity = command.yaw_rate = 0;
        command.jump = command.jump_policy_standby = command.spin = false;
        leg_length_ = command.height_capture.command_m - (0.06f - 0.02352f);
        command.leg_length = leg_length_;
        return command;
    }
    height_capture_.reset();
    if (command.spin) {
        command.velocity = 0;
        command.yaw_rate = 15;
    } else if (command.lqr_action == LqrAction::Spin) {
        // LQR 小陀螺初版只做原地自旋，保留原转向预算。
        command.velocity = 0.f;
        command.yaw_rate = std::min(2.f, config_.rc.yaw_max);
    }
    // 根据确认后的档位映射到当前模式的可达腿长（m）。
    leg_length_ = command.operator_enabled ? ch5_leg_length(height_level_, command.mode, config_)
                                          : config_.rc.len_init;
    if (config_.rl.walk8300 && (manual_walk || command.jump_policy_standby)) {
        const float height = height_level_ < 0 ? .26f : height_level_ > 0 ? .30f : .28f;
        leg_length_ = height - MACHINE_RL_LEG_TO_HEIGHT;
    } else if (manual_walk) {
        // CH5 中档为 30 cm，不是两端的平均值。
        const float height = height_level_ < 0 ? .26f : height_level_ > 0 ? .35f : .30f;
        leg_length_ = height - MACHINE_RL_LEG_TO_HEIGHT;
    }
    command.leg_length = leg_length_;
    if (command.down_observe) {
        // 只限制前进目标，保留原始摇杆值。指令就绪不依赖实测轮速或实测腿长。
        command.velocity = std::min(command.velocity, 1.8f);
        command.down_height_command = std::clamp(command.leg_length + (0.06f - 0.02352f),
                                                  config_.rl.min_height, config_.rl.max_height);
        command.down_target_ready = command.velocity >= 1.5f &&
                                    command.down_height_command >= .30f - 1e-6f &&
                                    command.down_height_command <= .35f + 1e-6f;
    }
    return command;
}
}
