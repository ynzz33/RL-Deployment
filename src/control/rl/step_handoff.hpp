#pragma once
#include "control/control_types.hpp"
#include "control/rl/step_ascent.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control {
// 一轮只允许进入一次 Step。策略会话复位不会清除已完成标记。
class StepHandoff {
public:
    void interrupt() {
        if (selected_)
            blocked_ = true;
        selected_ = false;
        begin_ = -1;
        detector_ = {};
    }

    void apply(TickResult& t) {
        auto& cmd = t.command;
        t.step_switch_up = cmd.step_selected;
        if (cmd.step_walk_switch) {
            blocked_ = completed_ = false;
            detector_ = {};
        }
        cmd.step_selected = t.step_switch_up && !blocked_;
        t.step_completed = completed_;
        t.step_phase = unsigned(detector_.phase);
        t.step_support_ticks = detector_.support_ticks;
        t.step_rise_m = detector_.rise;
        t.step_travel_m = detector_.travel;
        t.step_rearmed = !blocked_ && !cmd.step_selected;
        cmd.step_model_height = 0.f;
        if (cmd.step_selected) {
            if (!selected_)
                detector_ = {};
            selected_ = true;
            begin_ = -1;
            cmd.velocity = std::clamp(cmd.velocity, 0.f, 1.5f);
            cmd.step_model_height = .35f;
            return;
        }
        if (selected_) {
            if (!cmd.step_walk_switch) {
                blocked_ = true;
                t.step_rearmed = false;
            }
            selected_ = false;
            begin_ = t.now_ns;
        }
        if (begin_ < 0)
            return;
        const auto elapsed = t.now_ns - begin_;
        const bool centered = cmd.velocity == 0.f && cmd.yaw_rate == 0.f && !cmd.spin;
        t.step_handback = true;
        t.step_wait_center = !centered;
        cmd.velocity = cmd.yaw_rate = 0.f;
        const float fraction = std::clamp(float(elapsed) / 500000000.f, 0.f, 1.f);
        cmd.step_model_height = .35f - .05f * fraction;
        if (elapsed >= 500000000) {
            // 回写斜坡终点。恢复普通遥控后，由 CH5 当前档位决定腿长。
            t.leg_length_reset = .30f - (.06f - .02352f);
            if (centered)
                begin_ = -1;
        }
    }

    // 在本拍策略选择前处理反馈，手动退出优先。主控已检查故障和出力许可。
    void observe(const TickResult& t, const FeedbackFrame& f, float pitch_rate, bool step_applied) {
        if (selected_ && t.command.step_selected) {
            const auto& p = t.process;
            const auto fresh = [&](int64_t ns) {
                return ns > 0 && ns <= t.now_ns && t.now_ns - ns <= 20000000;
            };
            const bool valid = step_applied && p.air_valid &&
                fresh(f.imu_received_ns) && fresh(f.remote_received_ns) &&
                std::all_of(f.motor_received_ns.begin(), f.motor_received_ns.end(), fresh);
            constexpr auto radius = ChassisCalibration::wheel_radius;
            detector_.observe({t.now_ns, t.command.velocity, radius*f.wheel_velocity[0],
                               radius*f.wheel_velocity[1], p.support_force[0], p.support_force[1],
                               pitch_rate, p.vertical_accel, p.geometry_height, valid}, t.tick);
            if (detector_.phase == StepAscent::Complete)
                completed_ = blocked_ = true;
        }
    }

private:
    StepAscent detector_{};
    bool selected_ = false, blocked_ = false, completed_ = false;
    int64_t begin_ = -1;
};

// 只有仿真或独立标定的外部真值可以提供此结构。十个物理步组成一拍。
struct StepContact {
    bool valid = false;
    float left_past_m = 0, right_past_m = 0;
    bool in_lane = false, left_top = false, right_top = false, wheel_side = false;
    float body_or_leg_n = 0;
};

class StepLanding {
public:
    bool observe(const StepContact& s) {
        const bool good = s.valid && s.in_lane && s.left_top && s.right_top && !s.wheel_side &&
                          std::isfinite(s.left_past_m) && std::isfinite(s.right_past_m) &&
                          s.left_past_m >= .15f && s.right_past_m >= .15f &&
                          s.body_or_leg_n >= 0 && s.body_or_leg_n <= 1.f;
        complete_ &= good;
        if (!good)
            ticks_ = 0;
        if (++samples_ != ChassisConfig::policy_divisor)
            return false;
        samples_ = 0;
        ticks_ = complete_ ? std::min(30u, ticks_ + 1) : 0;
        complete_ = true;
        return ticks_ == 30;
    }
    unsigned ticks() const { return ticks_; }

private:
    bool complete_ = true;
    unsigned ticks_ = 0, samples_ = 0;
};
}
