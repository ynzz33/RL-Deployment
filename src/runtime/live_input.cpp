// 将新接收事件转换为带有效期的控制输入。
#include "live_input.hpp"
#include "control/math.hpp"
#include "feedback_deadlines.hpp"

namespace direct::control {
namespace {
float axis(int value, int deadband) {
    return std::abs(value) > deadband ? float(value) / 660.0f : 0.0f;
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

void LiveInput::motor(const DmCanFrame& frame) {
    if (frame.channel != 0 || frame.extended || frame.remote || frame.length != 8)
        return;
    if (frame.device_index == 1 && frame.can_fd)
        return; // C620 反馈使用经典 CAN 帧。
    if (frame.device_index == 0)
        for (unsigned i = 0; i < 4; ++i) {
            if ((frame.id == ChassisCalibration::hip_control_id[i] ||
                 frame.id == ChassisCalibration::hip_feedback_id[i]) &&
                frame.host_monotonic_ns < enable_since_[i])
                return;
        }
    const auto confirmed_fault = [&](const auto& hips) {
        return std::any_of(hips.begin(), hips.end(), [&](const HipFeedback& hip) {
            return hip.fault_confirmed(frame.host_monotonic_ns);
        });
    };
    // 消费有效帧前后均检查；同批后续健康反馈不能抹掉已持续足够时间的故障。
    const bool previous_fault = confirmed_fault(motors_.hips());
    if (motors_.feed(frame)) {
        ++motor_frames_;
        motor_fault_latched_ |= previous_fault || confirmed_fault(motors_.hips());
    }
}

void LiveInput::hip_enable_requested(uint32_t control_id, int64_t requested_ns) {
    for (unsigned i = 0; i < 4; ++i) {
        if (ChassisCalibration::hip_control_id[i] == control_id) {
            motors_.reset_hip(i);
            enable_since_[i] = requested_ns;
            return;
        }
    }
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

bool LiveInput::remote(const Dr16Sample& sample, int64_t received) {
    if (received < 0 || received < remote_ns_ || sample.s1 < 1 || sample.s1 > 3 || sample.s2 < 1 ||
        sample.s2 > 3 || std::abs(sample.wheel) > 660)
        return false;
    for (int channel : sample.channels)
        if (std::abs(channel) > 660)
            return false;
    // 停止沿重置连续角基线，保留轮组最后一帧真实反馈时间。
    if (sample.s1 == 2 && (!remote_valid_ || remote_.s1 != 2)) {
        reset_motor_session();
        motor_fault_latched_ = false;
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
    frame.remote_s1 = remote_.s1;
    frame.remote_s2 = remote_.s2;
    frame.hip_fault_confirmed |= motor_fault_latched_;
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
    float dt = 0;
    if (request_ns_ >= 0 && now > request_ns_)
        dt = float(now - request_ns_) * 1e-9f;
    request_ns_ = now;
    if (!rc_verified || !online) {
        height_capture_.reset();
        return command;
    }
    const auto& rc = remote_;
    // 左中右上恢复独立补偿，右中投入LQR，右下仅使能。
    if (rc.s1 == 3) {
        command.mode = rc.s2 == 1 ? Mode::Compensation : Mode::Lqr;
        command.operator_enabled = rc.s2 != 2;
        command.prearm_only = transport_valid_ && rc.s2 == 2;
    } else if (rc.s1 == 1) {
        command.mode = Mode::Rl;
        command.operator_enabled = true;
        command.spin = rc.s2 == 2;
        command.down_observe = rc.s2 == 1 && config_.down_observe;
        command.jump_policy_standby = rc.s2 == 1 && !command.down_observe;
    }
    command.jump = command.mode != Mode::Compensation && rc.channels[3] >= 330 && rc.channels[0] <= -330;
    if (command.down_observe)
        command.jump = false;
    command.output_permitted = transport_valid_ && command.operator_enabled;
    const float vx = axis(rc.channels[1], config_.rc.deadband_vel);
    command.velocity = vx * (vx >= 0 ? config_.rc.vel_max : config_.rc.vel_max_rev);
    command.yaw_rate = -axis(rc.channels[2], config_.rc.deadband_yaw) * config_.rc.yaw_max;
    command.operator_vx_unclipped = command.velocity;
    command.operator_yaw_unclipped = command.yaw_rate;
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
    }
    leg_length_ =
        std::clamp(leg_length_ + axis(rc.wheel, config_.rc.deadband_len) * config_.rc.len_rate * dt * 0.3f,
                   config_.min_leg_length,
                   config_.max_leg_length);
    if (!command.operator_enabled)
        leg_length_ = config_.rc.len_init;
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
