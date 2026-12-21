#pragma once
#include "control/control_types.hpp"
#include "control/rl/step_ascent.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control {
// 右上档按住前推接近，首次碰沿后推进 300 ms 再锁定 Step 零速，切档才退出。
class StepHandoff {
public:
    void interrupt() {
        if (selected_ || standby_)
            blocked_ = true;
        selected_ = standby_ = false;
        vision_ = {};
        ready_ = running_ = false;
        begin_ = -1;
        detector_ = {};
    }

    // 只在下一个策略请求点采纳已接受的待定 Walk 结果。锁存后由原 Step 接管。
    void select_visual(TickResult& t, const ChassisConfig& cfg, const PolicyResult* accepted, bool due) {
        auto& cmd = t.command;
        if (!cmd.step_standby || blocked_ || begin_ >= 0) {
            if (standby_)
                ready_ = false;
            standby_ = false;
            vision_ = {};
            return;
        }
        if (selected_) {
            cmd.step_selected = true;
            cmd.step_standby = false;
            return;
        }
        const auto& rl = cfg.rl;
        if (!standby_) {
            standby_ = true;
            vision_.arm(t.now_ns);
        }
        if (accepted && accepted->valid && accepted->input.step_standby &&
            accepted->input.profile == PolicyProfile::Walk)
            t.step_depth = accepted->step_depth;
        const bool trigger = due && vision_.update(t.step_depth, t.now_ns, rl.step_vision_max_age_ns,
                                                   rl.step_confirm_frames);
        t.step_confirmed_frames = vision_.consecutive;
        if (trigger) {
            standby_ = false;
            cmd.step_standby = false;
            cmd.step_selected = true;
            t.step_visual_trigger = true;
            // 继承待定期间持续的前推，不要求在台前再次回中。
            ready_ = true;
        } else {
            cmd.leg_length = cfg.walk_leg_max();
            cmd.velocity = std::min(cmd.velocity, rl.step_forward_limit);
        }
    }

    void apply(TickResult& t, float forward_limit = 1.4f) {
        auto& cmd = t.command;
        t.step_switch_up = cmd.step_selected || cmd.step_standby;
        if (cmd.step_walk_switch) {
            blocked_ = false;
            detector_ = {};
        }
        cmd.step_selected = cmd.step_selected && !blocked_;
        cmd.step_standby = cmd.step_standby && !blocked_ && begin_ < 0;
        t.step_completed = false; // 保留旧日志列，不用碰沿推断登台完成。
        t.step_aborted = false; // 兼容旧日志列，松杆不算接近超时。
        t.step_phase = unsigned(detector_.phase);
        t.step_zero_hold = cmd.step_selected && !running_ && detector_.phase == StepAscent::Impact;
        t.step_rearmed = !blocked_ && !t.step_switch_up;
        cmd.step_model_height = 0.f;
        if (cmd.step_selected) {
            if (!selected_)
                detector_ = {};
            selected_ = true;
            begin_ = -1;
            // 接近阶段必须持续满推。松杆清除本次碰沿历史，回中后可重新推进。
            if (detector_.phase == StepAscent::Approach) {
                if (!cmd.step_full_forward) {
                    if (running_)
                        detector_ = {};
                    running_ = false;
                    if (cmd.velocity == 0.f)
                        ready_ = true;
                } else if (ready_) {
                    running_ = true;
                    ready_ = false;
                    impact_ns_ = -1;
                }
            }
            t.step_ready = ready_;
            t.step_auto = running_;
            cmd.velocity = running_ ? forward_limit : 0.f;
            previous_velocity_ = cmd.velocity;
            cmd.yaw_rate = 0.f;
            cmd.step_model_height = .35f;
            return;
        }
        if (selected_) {
            ready_ = running_ = false;
            if (!cmd.step_walk_switch) {
                blocked_ = true;
                t.step_rearmed = false;
            }
            selected_ = false;
            begin_ = t.now_ns;
        }
        if (begin_ < 0) {
            // 非 Walk 退出和会话中断共用重入锁，确认 Walk 档后才恢复速度。
            if (blocked_) {
                cmd.velocity = 0.f;
                cmd.yaw_rate = 0.f;
            }
            return;
        }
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
        if (running_ && t.command.step_selected) {
            // 尚未锁存碰沿时，优先响应本拍松杆，避免把减速误判为碰沿。
            if (detector_.phase == StepAscent::Approach && !t.command.step_full_forward)
                return;
            const auto& p = t.process;
            const auto fresh = [&](int64_t ns) {
                return ns > 0 && ns <= t.now_ns && t.now_ns - ns <= 20000000;
            };
            const bool valid = step_applied && p.air_valid &&
                fresh(f.imu_received_ns) && fresh(f.remote_received_ns) &&
                std::all_of(f.motor_received_ns.begin(), f.motor_received_ns.end(), fresh);
            constexpr auto radius = ChassisCalibration::wheel_radius;
            detector_.observe({t.now_ns, previous_velocity_, radius*f.wheel_velocity[0],
                               radius*f.wheel_velocity[1], p.support_force[0], p.support_force[1],
                               pitch_rate, p.vertical_accel, p.geometry_height, valid}, t.tick);
            if (detector_.phase == StepAscent::Impact) {
                // 首次碰沿锁存，后续冲击不延长时间。
                if (impact_ns_ < 0)
                    impact_ns_ = t.now_ns;
                if (t.now_ns < impact_ns_ || t.now_ns - impact_ns_ >= 300000000LL)
                    running_ = false;
            }
        }
    }

private:
    StepVisionGate vision_{};
    bool standby_ = false;
    StepAscent detector_{};
    float previous_velocity_ = 0.f;
    bool ready_ = false, running_ = false;
    int64_t impact_ns_ = -1;
    bool selected_ = false, blocked_ = false;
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
