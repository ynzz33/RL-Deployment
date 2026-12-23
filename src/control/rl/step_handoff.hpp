#pragma once
#include "control/control_types.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control {
// 四髋动作按左右镜像合并。后摆达到高位并卸载后，以两侧较小的估计支撑力判断恢复。
struct StepRecovery {
    float peak = 0.f;
    bool unloaded = false, recovering = false;

    bool update(const std::array<float, action_size>& action, float support_n) {
        if (recovering)
            return support_n >= 60.f;
        const float swing = (action[0] + action[1] - action[3] - action[4]) * .25f;
        peak = std::max(peak, swing);
        if (peak >= 1.5f && support_n < 30.f)
            unloaded = true;
        if (unloaded && swing < peak && support_n >= 30.f)
            recovering = true;
        return false;
    }
};

// 最后一级恢复后，逐控制拍检查连续稳定时间，只在策略请求拍交给 Walk。
struct StepSettle {
    int64_t begin = -1, calm_since = -1;

    StepReturn update(TickResult& t, const FeedbackFrame& f) {
        const auto& force = t.process.support_force;
        const bool loaded = t.process.air_valid && force[0] > 35.f && force[1] > 35.f;
        const float pitch = std::abs(f.imu.euler_deg[1]);
        const float roll = std::abs(f.imu.euler_deg[0]);
        const float speed = .5f * ChassisCalibration::wheel_radius *
                            (std::abs(f.wheel_velocity[0]) + std::abs(f.wheel_velocity[1]));
        if (loaded && pitch <= 8.f && roll <= 8.f && speed <= .8f) {
            if (calm_since < 0)
                calm_since = t.now_ns;
        } else {
            calm_since = -1;
        }
        t.step_wait_ms = unsigned((t.now_ns - begin) / 1000000);
        t.step_calm_ms = calm_since < 0 ? 0u : unsigned((t.now_ns - calm_since) / 1000000);
        if (t.step_calm_ms >= 250)
            return StepReturn::Ready;
        if (t.step_wait_ms >= 1000 && loaded && pitch <= 12.f && speed <= 1.f)
            return StepReturn::Fallback;
        return StepReturn::None;
    }
};

class StepHandoff {
public:
    void interrupt() {
        if (selected_ || standby_)
            blocked_ = true;
        selected_ = standby_ = false;
        settle_ = {};
        manual_pending_ = false;
        levels_ = recoveries_ = 0;
        recovery_ = {};
        vision_ = {};
        begin_ = -1;
    }

    // 双上档：高位 Walk → 连续 Step → 高位 Walk。只在进入 Step 时确定级数。
    void select_visual(TickResult& t, const ChassisConfig& cfg, const PolicyResult* accepted, bool due,
                       const FeedbackFrame& feedback) {
        auto& cmd = t.command;
        if (!cmd.step_standby || blocked_ || begin_ >= 0) {
            if (selected_ && !cmd.step_selected) {
                manual_pending_ = true;
                if (settle_.begin >= 0)
                    settle_.update(t, feedback);
                manual_wait_ = t.step_wait_ms;
                manual_calm_ = t.step_calm_ms;
            }
            settle_ = {};
            standby_ = false;
            levels_ = recoveries_ = 0;
            recovery_ = {};
            vision_ = {};
            return;
        }
        if (selected_ && settle_.begin < 0 && due && accepted && accepted->valid && accepted->input.profile == PolicyProfile::Step &&
            t.process.air_valid) {
            const auto& force = t.process.support_force;
            if (recovery_.update(accepted->action, std::min(force[0], force[1]))) {
                ++recoveries_;
                recovery_ = {}; // 只重置承重判定，不切换中间模型，不重置策略状态。
                if (recoveries_ == levels_)
                    settle_.begin = t.now_ns;
            }
        }
        t.step_levels = levels_;
        t.step_recoveries = recoveries_;
        if (settle_.begin >= 0) {
            const auto reason = settle_.update(t, feedback);
            if (due && reason != StepReturn::None)
                t.step_return = reason;
        }
        t.step_completed = t.step_return != StepReturn::None;
        t.step_phase = t.step_completed ? 2u : settle_.begin >= 0 ? 3u : recovery_.recovering ? 1u : 0u;
        if (t.step_completed) {
            selected_ = false;
            settle_ = {};
            // 这一拍记录完成并请求 Walk。下一拍重新等待新图，无需拨回右中。
            levels_ = recoveries_ = 0;
            standby_ = false;
            cmd.step_standby = false;
            cmd.leg_length = cfg.walk_leg_max();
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
            levels_ = t.step_depth.second_score >= 10 ? 2u : 1u;
            t.step_levels = levels_;
            standby_ = false;
            cmd.step_standby = false;
            cmd.step_selected = true;
            t.step_visual_trigger = true;
        } else {
            cmd.leg_length = cfg.walk_leg_max();
        }
    }

    void apply(TickResult& t, float forward_limit = 1.0f) {
        auto& cmd = t.command;
        t.step_switch_up = cmd.step_selected || cmd.step_standby || t.step_completed;
        if (cmd.step_walk_switch)
            blocked_ = false;
        cmd.step_selected = cmd.step_selected && !blocked_;
        cmd.step_standby = cmd.step_standby && !blocked_ && begin_ < 0;
        t.step_aborted = false; // 兼容旧日志列，松杆不算接近超时。
        t.step_zero_hold = settle_.begin >= 0;
        if (manual_pending_) {
            t.step_return = StepReturn::Manual;
            t.step_wait_ms = manual_wait_;
            t.step_calm_ms = manual_calm_;
            if (t.tick % ChassisConfig::rl_divisor == 0)
                manual_pending_ = false;
        }
        t.step_rearmed = !blocked_ && !t.step_switch_up;
        cmd.step_model_height = 0.f;
        // 双上档按本拍模型缩放，包含自动回切 Walk 的第一拍。
        const bool step = walk_step_profile(cmd) == PolicyProfile::Step;
        if (cmd.step_selected || cmd.step_standby || t.step_completed) {
            constexpr float high_walk_limit = 1.4f;
            const float limit = step ? forward_limit : high_walk_limit;
            const float target = cmd.forward_stick ? *cmd.forward_stick * limit : cmd.velocity;
            cmd.velocity = std::clamp(target, -limit, limit);
        }
        if (t.step_zero_hold || t.step_completed)
            cmd.velocity = cmd.yaw_rate = 0.f;
        if (step) {
            selected_ = true;
            begin_ = -1;
            cmd.velocity = std::max(0.f, cmd.velocity);
            t.step_ready = cmd.velocity == 0.f;
            t.step_auto = cmd.velocity > 0.f; // 兼容旧日志列，仅表示手动前进。
            cmd.yaw_rate = 0.f;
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

private:
    StepSettle settle_{};
    bool manual_pending_ = false;
    unsigned manual_wait_ = 0, manual_calm_ = 0;
    StepRecovery recovery_{};
    unsigned levels_ = 0, recoveries_ = 0;
    StepVisionGate vision_{};
    bool standby_ = false;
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
