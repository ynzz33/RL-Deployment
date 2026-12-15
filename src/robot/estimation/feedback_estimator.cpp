// 映射 IMU 坐标并计算双腿几何，输出控制使用的反馈状态。
#include "feedback_estimator.hpp"
#include "control/math.hpp"
#include "kinematics/leg_solver.h"

namespace direct::control {
namespace {
ImuState transform_imu(const ImuSample& raw, const ChassisConfig& config) {
    ImuState out{};
    if (!finite(raw.quaternion) || !finite(raw.euler_deg) || !finite(raw.gyro_deg_s) || !finite(raw.acc_g))
        return out;
    out.quaternion[0] = raw.quaternion[0];
    for (unsigned i = 0; i < 3; ++i) {
        out.quaternion[i + 1] = float(config.imu.quat_sign[i]) * raw.quaternion[config.imu.quat_src[i] + 1];
        out.gyro[i] = float(config.imu.gyr_sign[i]) * raw.gyro_deg_s[config.imu.gyr_src[i]] * (pi / 180);
        out.acceleration[i] = float(config.imu.acc_sign[i]) * raw.acc_g[config.imu.acc_src[i]];
    }
    float norm = 0;
    for (float q : out.quaternion)
        norm += q * q;
    if (!std::isfinite(norm) || norm < 1e-6f)
        return out;
    norm = std::sqrt(norm);
    for (float& q : out.quaternion)
        q /= norm;
    const auto& q = out.quaternion;
    out.gravity = {2 * (q[0] * q[2] - q[1] * q[3]),
                   -2 * (q[0] * q[1] + q[2] * q[3]),
                   2 * (q[1] * q[1] + q[2] * q[2]) - 1};
    // 原枚举 1 对应物理俯仰，枚举 0 对应物理横滚。
    out.pitch = float(config.imu.eul_sign[1]) * raw.euler_deg[config.imu.eul_src[1]] * (pi / 180);
    out.roll = float(config.imu.eul_sign[0]) * raw.euler_deg[config.imu.eul_src[0]] * (pi / 180);
    out.yaw = float(config.imu.eul_sign[2]) * raw.euler_deg[config.imu.eul_src[2]] * (pi / 180);
    const float r00 = 1 - 2 * (q[2] * q[2] + q[3] * q[3]);
    const float r01 = 2 * (q[1] * q[2] - q[0] * q[3]);
    const float r02 = 2 * (q[1] * q[3] + q[0] * q[2]);
    const float r10 = 2 * (q[1] * q[2] + q[0] * q[3]);
    const float r11 = 1 - 2 * (q[1] * q[1] + q[3] * q[3]);
    const float r12 = 2 * (q[2] * q[3] - q[0] * q[1]);
    const auto& a = out.acceleration;
    const float heading_norm = std::hypot(r00, r10);
    if (heading_norm >= 1e-3f) {
        const float wx = r00 * a[0] - r01 * a[1] - r02 * a[2];
        const float wy = r10 * a[0] - r11 * a[1] - r12 * a[2];
        out.forward_acceleration = (wx * r00 + wy * r10) / heading_norm * 9.81f;
    }
    out.valid = finite(out.gravity) && std::isfinite(out.forward_acceleration);
    return out;
}
}

LegState solve_leg(
    float front, float rear, float front_rate, float rear_rate, float upper, float lower, float offset) {
    LegState out{};
    if (!finite(std::array<float, 7>{front, rear, front_rate, rear_rate, upper, lower, offset}) ||
        upper <= 0 || lower <= 0)
        return out;
    leg_state_t numeric{};
    Leg_Init(&numeric);
    numeric.config = {upper, lower, offset};
    numeric.input = {front, rear, front_rate, rear_rate};
    if (!Leg_Solve(&numeric))
        return out;
    out.length = numeric.output.virtual_leg_length;
    out.angle = numeric.output.virtual_leg_angle;
    out.length_rate = numeric.output.d_virtual_leg_length;
    out.angle_rate = numeric.output.d_virtual_leg_angle;
    for (unsigned row = 0; row < 2; ++row)
        for (unsigned col = 0; col < 2; ++col)
            out.jacobian[row][col] = numeric.output.leg_jac[row][col];
    out.valid = numeric.output.valid && numeric.output.force_valid;
    return out;
}

std::array<float, 2> LegState::torques(float force, float swing) const {
    return {jacobian[0][0] * force + jacobian[1][0] * swing, jacobian[0][1] * force + jacobian[1][1] * swing};
}

FeedbackFrame decoded_feedback(int64_t now,
                               const std::array<HipFeedback, 4>& hips,
                               const std::array<WheelFeedback, 2>& wheels,
                               const ImuSample& imu,
                               int64_t imu_time,
                               bool imu_online,
                               int64_t remote_time,
                               bool remote_online) {
    FeedbackFrame out{};
    out.now_ns = now;
    out.imu = imu;
    out.imu_received_ns = imu_time;
    out.imu_valid = imu_online;
    out.remote_received_ns = remote_time;
    out.remote_valid = remote_online;
    out.motors_valid = out.hips_enabled = true;
    for (unsigned i = 0; i < 4; ++i) {
        out.hip_position[i] = hips[i].continuous_rad;
        out.hip_velocity[i] = hips[i].velocity_rad_s;
        out.hip_torque[i] = hips[i].torque_nm;
        out.hip_status[i] = hips[i].status_raw;
        out.hip_mos_temperature[i] = hips[i].temp_mos;
        out.hip_rotor_temperature[i] = hips[i].temp_rotor;
        out.feedback_can_id[i] = hips[i].received_can_id;
        out.feedback_source_timestamp_raw[i] = hips[i].source_timestamp_raw;
        out.feedback_valid[i] = hips[i].seen && hips[i].continuity_valid;
        out.feedback_payload[i] = hips[i].received_payload;
        out.motor_received_ns[i] = hips[i].received_ns;
        out.motors_valid &= hips[i].seen && hips[i].continuity_valid;
        out.hip_fault_confirmed |= hips[i].fault_confirmed(now);
        out.hips_enabled &=
            hips[i].seen &&
            (hips[i].status_raw == 1 ||
             (hips[i].fault_pending && !hips[i].fault_confirmed(now) && hips[i].last_confirmed_enabled));
    }
    for (unsigned i = 0; i < 2; ++i) {
        out.wheel_velocity[i] = wheels[i].velocity_rad_s;
        out.wheel_position[i] = wheels[i].continuous_rad;
        out.wheel_current_raw[i] = wheels[i].current_raw;
        out.wheel_hardware_current_raw[i] = wheels[i].hardware_current_raw;
        out.wheel_hardware_rpm[i] = wheels[i].hardware_rpm;
        out.wheel_hardware_encoder[i] = wheels[i].hardware_encoder;
        out.wheel_temperature[i] = wheels[i].temperature;
        out.feedback_can_id[i + 4] = wheels[i].received_can_id;
        out.feedback_source_timestamp_raw[i + 4] = wheels[i].source_timestamp_raw;
        out.feedback_valid[i + 4] = wheels[i].seen && wheels[i].continuity_valid;
        out.feedback_payload[i + 4] = wheels[i].received_payload;
        out.motor_received_ns[i + 4] = wheels[i].received_ns;
        out.motors_valid &= wheels[i].seen && wheels[i].continuity_valid;
    }
    return out;
}

const EstimatedFeedback& FeedbackEstimator::update(const FeedbackFrame& in) {
    state_.motor_valid = state_.valid = false;
    if (!in.imu_valid || in.imu_received_ns < 0 || in.imu_received_ns > in.now_ns ||
        in.imu_received_ns < last_imu_ns_) {
        state_.imu = {};
        last_imu_ns_ = -1;
        return state_;
    }
    if (in.imu_received_ns != last_imu_ns_ || !state_.imu.valid) {
        state_.imu = transform_imu(in.imu, config_);
        last_imu_ns_ = in.imu_received_ns;
    }
    if (!state_.imu.valid || !in.motors_valid || !in.hips_enabled || !finite(in.hip_position) ||
        !finite(in.hip_velocity) || !finite(in.hip_torque) || !finite(in.wheel_velocity))
        return state_;
    for (auto t : in.motor_received_ns)
        if (t < 0 || t > in.now_ns)
            return state_;
    state_.motor_valid = true;
    for (unsigned side = 0; side < 2; ++side) {
        const unsigned i = side * 2;
        state_.legs[side] = solve_leg(in.hip_position[i] + pi,
                                      in.hip_position[i + 1],
                                      in.hip_velocity[i],
                                      in.hip_velocity[i + 1],
                                      config_.upper_length,
                                      config_.lower_length,
                                      config_.leg_angle_offset[side]);
    }
    state_.valid = state_.legs[0].valid && state_.legs[1].valid;
    return state_;
}
}
