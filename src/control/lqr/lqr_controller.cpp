#include "lqr_controller.hpp"
#include "robot/config/control_data.hpp"
#include "robot/estimation/kinematics/portable_trig.hpp"
#include <limits>

namespace direct::control {
GainMatrix evaluate_gain(float left, float right) {
    GainMatrix result{};
    if (!std::isfinite(left) || !std::isfinite(right)) return result;
    left = std::clamp(left, 0.15f, 0.31f);
    right = std::clamp(right, 0.15f, 0.31f);
    const std::array<float, 10> basis{1, left, right, left * left, left * right, right * right,
        left * left * left, left * left * right, left * right * right, right * right * right};
    for (unsigned state = 0; state < 10; ++state) {
        for (unsigned output = 0; output < 4; ++output) {
            const auto& row = data::gain_polynomial[state * 4 + output];
            float sum = row[0];
            for (unsigned term = 1; term < basis.size(); ++term) sum += row[term] * basis[term];
            result[output][state] = sum;
        }
    }
    return result;
}
void VelocityObserver::correct(unsigned axis, float innovation, float noise) {
    const auto prior = covariance_;
    const float variance = prior[axis][axis] + noise;
    const std::array<float, 2> gain{prior[0][axis] / variance, prior[1][axis] / variance};
    for (unsigned i = 0; i < 2; ++i) state_[i] += gain[i] * innovation;
    const std::array<std::array<float, 2>, 2> a{{
        {{1 - (axis == 0 ? gain[0] : 0), axis == 1 ? -gain[0] : 0}},
        {{axis == 0 ? -gain[1] : 0, 1 - (axis == 1 ? gain[1] : 0)}}}};
    for (unsigned i = 0; i < 2; ++i) for (unsigned j = 0; j < 2; ++j) {
        float value = gain[i] * noise * gain[j];
        for (unsigned k = 0; k < 2; ++k) for (unsigned l = 0; l < 2; ++l) value += a[i][k] * prior[k][l] * a[j][l];
        covariance_[i][j] = value;
    }
    covariance_[0][1] = covariance_[1][0] = 0.5f * (covariance_[0][1] + covariance_[1][0]);
}
float VelocityObserver::update(float wheel_velocity, float acceleration) {
    if (!initialized_) {
        state_ = {wheel_velocity, acceleration};
        covariance_ = {{{{0.1f, 0}}, {{0, 0.25f}}}};
        initialized_ = true;
        return state_[0];
    }
    constexpr float dt = ChassisConfig::dt;
    const auto p = covariance_;
    state_[0] += state_[1] * dt;
    covariance_ = {{{{p[0][0] + dt * (p[0][1] + p[1][0]) + dt * dt * p[1][1] + 0.007f,
                      p[0][1] + dt * p[1][1]}},
                    {{p[1][0] + dt * p[1][1], p[1][1] + 0.01f}}}};
    correct(1, acceleration - state_[1], 0.25f);
    const float innovation = wheel_velocity - state_[0];
    const float limit = std::max(0.4f, 3 * std::sqrt(std::max(0.0f, covariance_[0][0] + 0.01f)));
    const float ratio = innovation / limit;
    correct(0, innovation, 0.01f * std::max(1.0f, ratio * ratio));
    return state_[0];
}
namespace {
void update_reference(float target, float speed, float acceleration, float& position, float& rate) {
    constexpr float dt = ChassisConfig::dt;
    const float error = target - position, dv = acceleration * dt;
    const float brake = std::sqrt(2 * acceleration * std::abs(error) + 0.25f * dv * dv) - 0.5f * dv;
    const float wanted = std::copysign(std::min(speed, brake), error);
    float next_rate = std::clamp(wanted, rate - dv, rate + dv);
    if (std::abs(error) <= dv * dt && std::abs(error / dt - rate) <= dv) {
        next_rate = error / dt;
        position = target;
    } else position += next_rate * dt;
    rate = next_rate;
}
float spring_force(float length) {
    length = std::clamp(length, 0.05f, 0.45f);
    const float theta = std::acos((0.1066f - length * length) / 0.105f);
    const float shifted = theta - 0.213803f;
    const float radius = std::sqrt(std::max(0.0f, 0.0473512858f - 0.0206288453f * arm_cos_f32(shifted)));
    return 150 * (0.0103144227f * arm_sin_f32(shifted) * length /
        std::max(1e-6f, 0.0525f * arm_sin_f32(theta) * radius));
}
float gravity_torque(float length, float angle) {
    const auto& nodes = data::gravity_nodes;
    length = std::clamp(length, nodes.front()[0], nodes.back()[0]);
    for (unsigned i = 1; i < nodes.size(); ++i) {
        if (length <= nodes[i][0]) {
            const float f = (length - nodes[i - 1][0]) / (nodes[i][0] - nodes[i - 1][0]);
            const float offset = nodes[i - 1][1] + f * (nodes[i][1] - nodes[i - 1][1]);
            const float radius = nodes[i - 1][2] + f * (nodes[i][2] - nodes[i - 1][2]);
            return 1.408f * 9.81f * radius * std::sin(wrap(angle) - offset);
        }
    }
    return 0;
}
}
void LqrController::reset() {
    state_ = {};
    velocity_.reset();
    pitch_rate_.reset(); yaw_rate_.reset(); roll_rate_.reset(); height_rate_.reset();
    evaluated_length_ = {-1, -1};
    reference_rate_ = {};
    position_ = heading_ = previous_velocity_target_ = yaw_limit_ = 0;
    initialized_ = position_armed_ = false;
}
TorqueCommand LqrController::step(const FeedbackFrame& input, const EstimatedFeedback& feedback,
                                   const ControlRequest& request) {
    TorqueCommand out{};
    state_.valid = false;
    if (!feedback.valid || !feedback.motor_valid) return out;
    constexpr float dt = ChassisConfig::dt;
    const auto& cfg = config_.lqr;
    const auto& imu = feedback.imu;
    auto& x = state_.state;
    auto& target = state_.target;
    const float pitch_rate = pitch_rate_.update(imu.gyro[1], cfg.pitch_yaw_filter);
    x[2] = imu.yaw;
    x[3] = yaw_rate_.update(imu.gyro[2], cfg.pitch_yaw_filter);
    x[8] = imu.pitch;
    x[9] = pitch_rate;
    std::array<float, 2> cos_leg{}, sin_leg{}, lengths{};
    float speed = 0, projection = 0, projection_rate = 0;
    for (unsigned side = 0; side < 2; ++side) {
        const auto& leg = feedback.legs[side];
        const unsigned angle = 4 + 2 * side;
        lengths[side] = leg.length;
        x[angle] = leg.angle - imu.pitch;
        x[angle + 1] = leg.angle_rate - pitch_rate;
        cos_leg[side] = std::cos(x[angle]);
        sin_leg[side] = std::sin(x[angle]);
        const float wheel_speed = input.wheel_velocity[side] - leg.angle_rate - pitch_rate;
        speed += wheel_speed * cfg.wheel_radius - leg.length * x[angle + 1] * cos_leg[side] - leg.length_rate * sin_leg[side];
        projection += leg.length * cos_leg[side];
        projection_rate += leg.length_rate * cos_leg[side] - leg.length * sin_leg[side] * x[angle + 1];
    }
    x[1] = velocity_.update(speed * 0.5f, imu.forward_acceleration);
    const bool legs_ready = std::abs(wrap(x[4])) <= cfg.leg_tolerance && std::abs(wrap(x[6])) <= cfg.leg_tolerance;
    if (previous_velocity_target_ != 0 || std::abs(position_) >= cfg.position_reset) {
        position_ = 0; position_armed_ = false;
    } else if (legs_ready) {
        if (!position_armed_ && std::abs(x[1]) < cfg.position_arm_speed) { position_ = 0; position_armed_ = true; }
        if (position_armed_) position_ += x[1] * dt;
    }
    if (!initialized_) {
        heading_ = x[2]; position_ = 0; position_armed_ = false;
        state_.length_reference = lengths;
    }
    x[0] = position_;
    target = {};
    target[0] = request.velocity == 0 && position_armed_ ? cfg.position_target : 0;
    target[1] = request.velocity;
    if (request.yaw_rate != 0) heading_ = x[2];
    target[2] = heading_;
    target[3] = request.yaw_rate;
    target[4] = 0.500f * std::clamp(lengths[0], 0.15f, 0.31f) - 0.1045f;
    target[6] = 0.627f * std::clamp(lengths[1], 0.15f, 0.31f) - 0.1208f;
    previous_velocity_target_ = request.velocity;
    bool refresh_gain = false;
    for (unsigned side = 0; side < 2; ++side)
        refresh_gain |= std::abs(std::clamp(lengths[side], 0.15f, 0.31f) - evaluated_length_[side]) > 0.0005f;
    if (refresh_gain) {
        state_.gain = evaluate_gain(lengths[0], lengths[1]);
        for (unsigned side = 0; side < 2; ++side) evaluated_length_[side] = std::clamp(lengths[side], 0.15f, 0.31f);
    }
    const float heading_error = wrap(target[2] - x[2]);
    const float heading_ratio = (state_.gain[0][2] - state_.gain[1][2]) / (state_.gain[0][3] - state_.gain[1][3]);
    const float height = std::max({lengths[0], lengths[1], request.leg_length}) + cfg.height_offset;
    const float budget = 9.81f * cfg.track * cfg.yaw_budget / (2 * height);
    const float yaw_limit = std::min(cfg.yaw_max, budget / std::max(std::abs(x[1]), 0.05f));
    yaw_limit_ = initialized_ ? std::min(yaw_limit, yaw_limit_ + cfg.yaw_release_rate * dt) : yaw_limit;
    const float equivalent_yaw = request.yaw_rate + heading_ratio * heading_error;
    const float scale = std::abs(equivalent_yaw) > yaw_limit_ ? yaw_limit_ / std::abs(equivalent_yaw) : 1;
    if (!std::isfinite(heading_ratio) || !std::isfinite(scale)) return out;
    for (unsigned row = 0; row < 4; ++row) {
        float value = 0;
        for (unsigned col = 0; col < 10; ++col) {
            float error = target[col] - x[col];
            if (col == 2) error = scale * heading_error;
            if (col == 3) error = scale * target[3] - x[3];
            value += state_.gain[row][col] * error;
        }
        state_.output[row] = clip(value, row < 2 ? config_.wheel_torque_limit : ChassisConfig::hip_torque_limit);
    }
    if (initialized_) {
        for (unsigned side = 0; side < 2; ++side)
            update_reference(request.leg_length, cfg.length_rate, cfg.length_acceleration,
                             state_.length_reference[side], reference_rate_[side]);
    }
    const float roll_cos = std::cos(imu.roll);
    const float measured_height = 0.5f * roll_cos * projection;
    const float measured_height_rate = 0.5f * (roll_cos * projection_rate - std::sin(imu.roll) * imu.gyro[0] * projection);
    const std::array<float, 4> height_state{imu.roll, roll_rate_.update(imu.gyro[0], cfg.roll_filter),
        measured_height, height_rate_.update(measured_height_rate, cfg.height_rate_filter)};
    const std::array<float, 4> height_target{0, 0,
        0.5f * (state_.length_reference[0] * std::cos(target[4]) + state_.length_reference[1] * std::cos(target[6])),
        0.5f * (reference_rate_[0] * std::cos(target[4]) + reference_rate_[1] * std::cos(target[6]))};
    const float turn_force = cfg.turn_feedforward * cfg.mass *
        (0.5f * (lengths[0] + lengths[1]) + cfg.height_offset) * x[1] * x[3] / cfg.track;
    const float trim_fraction = std::clamp((height_target[2] - 0.14f) / 0.19f, 0.0f, 1.0f);
    const float base_force = cfg.mass * 9.81f * 0.5f + cfg.height_trim_low + trim_fraction * (cfg.height_trim_high - cfg.height_trim_low);
    for (unsigned side = 0; side < 2; ++side) {
        float force = base_force + (side == 0 ? -turn_force : turn_force);
        for (unsigned col = 0; col < 4; ++col) force -= data::height_gain[side][col] * (height_state[col] - height_target[col]);
        state_.axial_force[side] = force;
    }
    if (*std::min_element(state_.axial_force.begin(), state_.axial_force.end()) < cfg.minimum_force) {
        const float difference = 0.5f * (state_.axial_force[0] - state_.axial_force[1]);
        const float common = std::max(0.5f * (state_.axial_force[0] + state_.axial_force[1]), cfg.minimum_force + std::abs(difference));
        state_.axial_force = {common + difference, common - difference};
    }
    for (unsigned side = 0; side < 2; ++side) {
        const auto& leg = feedback.legs[side];
        const auto base = leg.torques(state_.axial_force[side], -state_.output[side + 2]);
        const auto spring = leg.torques(cfg.spring_compensation ? -spring_force(leg.length) : 0, 0);
        const auto gravity = leg.torques(0, cfg.gravity_compensation ? gravity_torque(leg.length, x[4 + 2 * side]) : 0);
        for (unsigned joint = 0; joint < 2; ++joint)
            out.hips[side * 2 + joint] = clip(base[joint] + spring[joint] + gravity[joint], ChassisConfig::hip_torque_limit);
        out.wheels[side] = state_.output[side];
    }
    out.valid = finite(out.hips) && finite(out.wheels) && finite(x) && finite(state_.axial_force);
    state_.valid = out.valid;
    initialized_ = out.valid;
    return out;
}
}
