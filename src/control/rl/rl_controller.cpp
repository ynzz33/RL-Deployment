// 按训练契约构建观测历史，并将策略动作转换为关节力矩。
#include "rl_controller.hpp"
#include "control/math.hpp"

namespace direct::control {
namespace {
constexpr std::array<unsigned, action_size> action_index{0, 1, 3, 4, 2, 5};
}

RlController::RlController(const ChassisConfig& config) : config_(config) {
}

void RlController::reset() {
    pd_ = {};
    position_offset_ = {};
    gyro_ = gravity_ = {};
    last_action_ = {};
    history_ = {};
    walk_velocity_ = 0.f;
    warmup_steps_ = 0;
    mapped_ = sampled_ = initialized_ = history_seeded_ = false;
}

bool RlController::sample(const FeedbackFrame& input, const EstimatedFeedback& estimated) {
    if (!estimated.motor_valid) {
        sampled_ = false;
        return false;
    }
    const auto& config = config_.rl;
    for (unsigned i = 0; i < 4; ++i) {
        const float position = float(config.signs[i]) * (input.hip_position[i] - config.zero[i]);
        if (!mapped_)
            position_offset_[i] =
                config_.hip_position_period *
                std::floor((position - config.reference[i]) / config_.hip_position_period + 0.5f);
        pd_.position[i] = position - position_offset_[i];
        pd_.velocity[i] = float(config.signs[i]) * input.hip_velocity[i];
    }
    for (unsigned i = 0; i < 2; ++i)
        pd_.velocity[i + 4] = float(config.signs[i + 4]) * input.wheel_velocity[i];
    gyro_ = estimated.imu.gyro;
    gravity_ = estimated.imu.gravity;
    sampled_ = finite(pd_.position) && finite(pd_.velocity) && finite(gravity_) && finite(gyro_);
    mapped_ |= sampled_;
    return sampled_;
}

bool RlController::build(const ControlRequest& command, PolicyInput& input) {
    if (!sampled_)
        return false;
    const auto& cfg = config_.rl;
    auto& obs = input.observation;
    input.mask_step_depth = cfg.aa_v20_direct && command.step_selected &&
                            std::abs(command.velocity) < 1e-4f && std::abs(command.yaw_rate) < 1e-4f;
    obs = {};
    for (unsigned i = 0; i < 3; ++i)
        obs[i] = gyro_[i] * cfg.gyro_scale;
    const float s = std::sin(cfg.pitch_target), c = std::cos(cfg.pitch_target);
    obs[3] = c * gravity_[0] + s * gravity_[2];
    obs[4] = gravity_[1];
    obs[5] = c * gravity_[2] - s * gravity_[0];
    obs[6] = clip(command.velocity, cfg.velocity_limit) * cfg.velocity_scale;
    if (cfg.walk8300) {
        // 仅在 Walk 策略拍更新。Step 独立取杆量，回切从零开始。
        if (command.step_selected || !initialized_) {
            walk_velocity_ = 0.f;
        } else {
            const float target = clip(command.velocity, 2.5f);
            walk_velocity_ += clip(target - walk_velocity_, .04f);
            obs[6] = walk_velocity_ * cfg.velocity_scale;
        }
    }
    obs[7] = (command.spin ? command.yaw_rate : clip(command.yaw_rate, cfg.yaw_limit)) * cfg.gyro_scale;
    const float max_height = cfg.recurrent_walk ? .35f : cfg.max_height;
    obs[8] = std::clamp(command.leg_length + MACHINE_RL_LEG_TO_HEIGHT, cfg.min_height, max_height) *
             cfg.height_scale;
    // Step 与手动交接的专用机高仍由原状态机决定。
    if (config_.rl.step_model_available && command.step_model_height > 0.f)
        obs[8] = command.step_model_height * cfg.height_scale;
    for (unsigned i = 0; i < 4; ++i)
        obs[9 + i] = pd_.position[i] - cfg.nominal[i];
    for (unsigned i = 0; i < action_size; ++i) {
        obs[13 + action_index[i]] = pd_.velocity[i] * cfg.joint_velocity_scale;
        obs[19 + i] = last_action_[i];
    }
    if (!finite(obs))
        return false;
    for (float& value : obs)
        value = clip(value, cfg.observation_clip);
    if (!history_seeded_) {
        for (unsigned frame = 0; frame < history_frames; ++frame)
            std::copy(obs.begin(), obs.end(), history_.begin() + frame * observation_size);
        history_seeded_ = initialized_;
        initialized_ = true;
    } else {
        std::move(history_.begin() + observation_size, history_.end(), history_.begin());
        std::copy(obs.begin(), obs.end(), history_.end() - observation_size);
    }
    input.history = history_;
    return finite(input.history);
}

TorqueCommand RlController::torque(const std::array<float, action_size>& action, PolicyProfile profile) {
    TorqueCommand out{};
    if (!sampled_ || !finite(action))
        return out;
    const auto& cfg = config_.rl;
    for (unsigned i = 0; i < 4; ++i) {
        pd_.target_unclipped[i] =
            cfg.nominal[i] + cfg.position_scale * clip(action[action_index[i]], cfg.action_clip);
        pd_.target[i] =
            std::clamp(cfg.nominal[i] + cfg.position_scale * clip(action[action_index[i]], cfg.action_clip),
                       cfg.reference[i] - cfg.position_limit,
                       cfg.reference[i] + cfg.position_limit);
        pd_.model_torque[i] =
            clip(cfg.kp[i] * (pd_.target[i] - pd_.position[i]) - cfg.kd[i] * pd_.velocity[i],
                 ChassisConfig::hip_torque_limit);
        out.hips[i] = float(cfg.signs[i]) * pd_.model_torque[i];
        pd_.torque_unclipped[i] = cfg.kp[i] * (pd_.target[i] - pd_.position[i]) - cfg.kd[i] * pd_.velocity[i];
    }
    for (unsigned i = 0; i < 2; ++i) {
        pd_.target_unclipped[i + 4] = cfg.wheel_scale * clip(action[action_index[i + 4]], cfg.action_clip);
        pd_.target[i + 4] =
            clip(cfg.wheel_scale * clip(action[action_index[i + 4]], cfg.action_clip), cfg.wheel_speed_limit);
        pd_.model_torque[i + 4] =
            clip(cfg.wheel_kp[i] * (pd_.target[i + 4] - pd_.velocity[i + 4]), cfg.wheel_torque_limit);
        out.wheels[i] = float(cfg.signs[i + 4]) * pd_.model_torque[i + 4];
        pd_.torque_unclipped[i + 4] = cfg.wheel_kp[i] * (pd_.target[i + 4] - pd_.velocity[i + 4]);
    }
    if (jump_output(profile)) {
        for (auto& torque : out.hips)
            torque *= JumpPolicyConfig::output_scale;
        for (auto& torque : out.wheels)
            torque *= JumpPolicyConfig::output_scale;
    }
    out.valid = finite(out.hips) && finite(out.wheels) && finite(pd_.target);
    if (out.valid && !warmed())
        ++warmup_steps_;
    return out;
}

void RlController::action_adopted(const std::array<float, action_size>& action) {
    for (unsigned i = 0; i < action_size; ++i)
        last_action_[i] = clip(action[i], config_.rl.action_clip);
}
}
