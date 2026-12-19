// 从实测腿几何生成平滑目标，再计算任务空间 PD 和关节力矩。
#include "leg_geometry_controller.hpp"
#include "runtime/feedback_deadlines.hpp"
#include "control/math.hpp"

namespace direct::control {
std::array<LegState, 2> LegGeometryController::measure(const FeedbackFrame& in) const {
    std::array<LegState, 2> out{};
    if (!finite(in.hip_position) || !finite(in.hip_velocity))
        return out;
    for (unsigned side = 0; side < 2; ++side) {
        const unsigned i = 2 * side;
        if (!source_fresh(in.now_ns, in.motor_received_ns[i], config_.active_dm_timeout_ns) ||
            !source_fresh(in.now_ns, in.motor_received_ns[i + 1], config_.active_dm_timeout_ns))
            continue;
        out[side] = solve_leg(in.hip_position[i] + pi,
                              in.hip_position[i + 1],
                              in.hip_velocity[i],
                              in.hip_velocity[i + 1],
                              config_.upper_length,
                              config_.lower_length,
                              config_.leg_angle_offset[side]);
    }
    return out;
}

bool LegGeometryController::start(const FeedbackFrame& in, float length, float angle, int64_t ramp) {
    start_ns_ = -1;
    const auto& p = config_.geometry_pd;
    if (!std::isfinite(length) || !std::isfinite(angle) || length < p.target_length_min ||
        length > p.target_length_max || !p.contains_angle(angle) || ramp < 0)
        return false;
    initial_ = measure(in);
    if (!initial_[0].valid || !initial_[1].valid)
        return false;
    // 实测初始腿长可超出目标区间；从实测值平滑过渡，不据此否定几何解或阶跃给定。
    length_ = length;
    angle_ = angle;
    ramp_ns_ = ramp;
    start_ns_ = in.now_ns;
    for (unsigned i = 0; i < 2; ++i) {
        last_length_reference_[i] = initial_[i].length;
        last_angle_reference_[i] = initial_[i].angle;
    }
    return true;
}

bool LegGeometryController::retarget(const FeedbackFrame& in, float length, float angle, int64_t ramp) {
    const auto& p = config_.geometry_pd;
    if (start_ns_ < 0 || !std::isfinite(length) || !std::isfinite(angle) || length < p.target_length_min ||
        length > p.target_length_max || !p.contains_angle(angle) || ramp < 0)
        return false;
    for (unsigned i = 0; i < 2; ++i) {
        initial_[i].length = last_length_reference_[i];
        initial_[i].angle = last_angle_reference_[i];
    }
    length_ = length;
    angle_ = angle;
    ramp_ns_ = ramp;
    start_ns_ = in.now_ns;
    return true;
}

GeometryLegResult LegGeometryController::step(const FeedbackFrame& in) {
    GeometryLegResult out;
    out.measured = measure(in);
    if (start_ns_ < 0 || in.now_ns < start_ns_ || !in.hips_enabled || !in.motors_valid ||
        in.transport_fault || in.hip_fault_confirmed || !out.measured[0].valid || !out.measured[1].valid)
        return out;
    const float u = ramp_ns_ ? std::clamp(float(in.now_ns - start_ns_) / float(ramp_ns_), 0.0f, 1.0f) : 1.0f;
    const float blend = u * u * (3.0f - 2.0f * u);
    for (unsigned side = 0; side < 2; ++side) {
        const auto& leg = out.measured[side];
        out.length_reference[side] = initial_[side].length + (length_ - initial_[side].length) * blend;
        out.angle_reference[side] = wrap(initial_[side].angle + wrap(angle_ - initial_[side].angle) * blend);
        // 沿用原腿长 PD：D 项取实测速度阻尼，不使用误差差分或参考速度前馈。
        const auto& length_pd = config_.lqr.pd.leg_len[side];
        const auto& angle_pd = config_.jump.process;
        out.force[side] = clip(length_pd.kp * (out.length_reference[side] - leg.length) -
                                   length_pd.kd * MACHINE_LQR_DT * leg.length_rate,
                               length_pd.max_output);
        out.swing[side] = clip(angle_pd.angle_kp * wrap(out.angle_reference[side] - leg.angle) -
                                   angle_pd.angle_kd * leg.angle_rate,
                               angle_pd.angle_torque_max);
        const auto mapped = leg.torques(out.force[side], out.swing[side]);
        for (unsigned joint = 0; joint < 2; ++joint)
            out.torque.hips[2 * side + joint] = clip(mapped[joint], ChassisCalibration::hip_torque_limit);
    }
    out.torque.valid = finite(out.torque.hips) && finite(out.force) && finite(out.swing);
    last_length_reference_ = out.length_reference;
    last_angle_reference_ = out.angle_reference;
    return out;
}
}
