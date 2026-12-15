#pragma once
#include "control/control_types.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control {
// 实时控制与日志各持有独立状态，复用同一越沿候选判据。
class DownDetector {
public:
    enum class Phase {
        Baseline,
        Approach,
        FirstGap,
        Middle,
        SecondGap,
        Settling,
        Complete,
        Invalid
    };
    const char* step(const TickResult& t, const FeedbackFrame& f, uint64_t sequence, bool output_ok) {
        const auto& p = t.process;
        const auto now = t.now_ns;
        if (!t.command.down_observe) {
            *this = {};
            return "exit";
        }
        if (!running_ || generation_ != t.generation) {
            *this = {};
            generation_ = t.generation;
            running_ = true;
        }
        if (phase_ == Phase::Invalid || phase_ == Phase::Complete)
            return "";
        const bool gap =
            last_ >= 0 && (now <= last_ || now - last_ > 5 * ms || sequence != sequence_ + 1);
        last_ = now;
        sequence_ = sequence;
        if (gap)
            return invalidate("record_gap");
        if (t.mode != Mode::Rl || t.status != Status::Running || !t.permit ||
            (t.policy_profile != PolicyProfile::Walk && t.policy_profile != PolicyProfile::Down) ||
            t.fault_latched || f.transport_fault ||
            !output_ok) {
            if (phase_ == Phase::Baseline) {
                since_ = -1;
                return "waiting";
            }
            return invalidate("control_invalid");
        }
        const auto fresh = [now](int64_t ns) {
            return ns >= 0 && ns <= now && now - ns <= 20 * ms;
        };
        if (!p.air_valid || !p.geometry_height_valid || !f.imu_valid || !f.motors_valid ||
            !fresh(f.imu_received_ns) ||
            !std::all_of(f.motor_received_ns.begin(), f.motor_received_ns.end(), fresh) ||
            !std::isfinite(p.support_force[0]) || !std::isfinite(p.support_force[1]) ||
            !std::isfinite(p.body_pitch) || !std::isfinite(p.body_roll) || !std::isfinite(p.yaw_rate) ||
            !std::isfinite(f.wheel_position[0]) || !std::isfinite(f.wheel_position[1]) ||
            !std::isfinite(speed(f))) {
            if (phase_ == Phase::Baseline) {
                since_ = -1;
                return "waiting_feedback";
            }
            return invalidate("feedback_invalid");
        }
        // 双侧估力只提供卸载线索。训练的 15 mm 是轮心位置，不能由持续时间直接换算。
        const bool loaded = p.support_force[0] > 35 && p.support_force[1] > 35;
        const bool unloaded = p.support_force[0] < 35 && p.support_force[1] < 35;
        if (first_ >= 0 && now - first_ > 8000 * ms)
            return invalidate("timeout");
        switch (phase_) {
        case Phase::Baseline:
            if (held(loaded, now, 50))
                return enter(Phase::Approach, "armed");
            break;
        case Phase::Approach:
            // 记录卸载起点时的目标就绪状态，避免空中推杆把既有卸载误标为新越沿。
            if (unloaded && since_ < 0) {
                ready_at_unload_ = t.command.down_target_ready;
                early_reported_ = false;
            }
            // 第一沿只检查卸载起点的目标就绪与双侧持续低载，不使用腿摆角。
            if (held(unloaded, now, edge_ms) && ready_at_unload_) {
                first_ = now;
                return enter(Phase::FirstGap, "first_edge_candidate");
            }
            // 提前标记一次，保留原候选时刻供对照。短暂失载不改变阶段。
            if (unloaded && ready_at_unload_ && !early_reported_ && now - since_ >= early_ms * ms) {
                early_reported_ = true;
                return "unload_15ms";
            }
            break;
        case Phase::FirstGap:
            if (held(loaded, now, 80)) {
                middle_position_ = f.wheel_position;
                return enter(Phase::Middle, "middle_touch");
            }
            break;
        case Phase::Middle:
            // 只在中间承重期间更新较慢一轮的有符号滚动距离，防止原地回弹被算作第二沿。
            if (loaded)
                travel_ =
                    ChassisCalibration::wheel_radius * std::min(f.wheel_position[0] - middle_position_[0],
                                                                f.wheel_position[1] - middle_position_[1]);
            if (held(unloaded, now, 30)) {
                if (travel_ < 0.12f)
                    return invalidate("ambiguous_rebound");
                return enter(Phase::SecondGap, "second_edge_candidate");
            }
            break;
        case Phase::SecondGap:
            if (held(loaded, now, 50))
                return enter(Phase::Settling, "second_touch");
            break;
        case Phase::Settling: {
            // 以实际策略请求计拍，整个拍内的失载均保留。缺少最终地面和独立地速，绝不放行。
            if (last_policy_ >= 0 && now - last_policy_ > 15 * ms)
                return invalidate("policy_gap");
            if (t.policy_requested)
                last_policy_ = now;
            if (held(unloaded, now, 30))
                return invalidate("support_lost_again");
            if (std::max(std::abs(p.body_pitch), std::abs(p.body_roll)) > 5.f * pi / 180.f) {
                stable_ = soft_ = 0;
                clean_ = false;
                return "attitude_reset";
            }
            clean_ &= loaded && std::abs(p.yaw_rate) <= .25f && std::abs(speed(f)) <= .55f;
            if (!t.policy_requested)
                break;
            const bool clean = clean_;
            clean_ = true;
            if (!clean) {
                if (++soft_ > 2) {
                    stable_ = 0;
                    return "stability_reset";
                }
                return "pause";
            }
            soft_ = 0;
            if (++stable_ >= 50)
                return enter(Phase::Complete, "walk_candidate");
            break;
        }
        default:
            break;
        }
        return "";
    }

    Phase phase() const {
        return phase_;
    }

protected:
    static constexpr int64_t ms = 1000000;
    static constexpr int early_ms = 15, edge_ms = 30;
    bool early_reported_ = false;
    Phase phase_ = Phase::Baseline;
    bool running_ = false, clean_ = true, ready_at_unload_ = false;
    int64_t last_ = -1, since_ = -1, first_ = -1, last_policy_ = -1;
    uint64_t generation_ = 0, sequence_ = 0;
    unsigned stable_ = 0, soft_ = 0;
    std::array<float, 2> middle_position_{};
    float travel_ = 0;

    static float speed(const FeedbackFrame& f) {
        return .5f * ChassisCalibration::wheel_radius *
               (f.wheel_velocity[0] + f.wheel_velocity[1]);
    }

    bool held(bool condition, int64_t now, int duration_ms) {
        if (!condition)
            since_ = -1;
        else if (since_ < 0)
            since_ = now;
        return condition && now - since_ >= duration_ms * ms;
    }

    const char* enter(Phase phase, const char* event) {
        phase_ = phase;
        since_ = -1;
        return event;
    }

    const char* invalidate(const char* reason) {
        stable_ = soft_ = 0;
        return enter(Phase::Invalid, reason);
    }

    const char* name() const {
        static constexpr const char* names[] = {
            "baseline", "approach", "first_gap", "middle", "second_gap", "settling", "complete", "invalid"};
        return names[unsigned(phase_)];
    }
};

// 第一沿筛选通过后，限制送入策略的正向速度。减速不抬高操作者给出的更低指令。
class DownRamp {
public:
    void apply(TickResult& t) {
        if (!t.command.down_observe) {
            *this = {};
            return;
        }
        if (start_ns_ < 0)
            return;
        const float elapsed = float(std::max<int64_t>(0, t.now_ns - start_ns_)) * 1e-9f;
        t.down_ramp_active = true;
        t.down_ramp_cap = std::max(.30f, start_speed_ - 1.f * elapsed);
        t.command.velocity = std::min(t.command.velocity, t.down_ramp_cap);
    }

    void observe(const TickResult& t, const FeedbackFrame& f) {
        if (!t.command.down_observe || start_ns_ >= 0)
            return;
        detector_.step(t, f, t.tick, true);
        if (detector_.phase() == DownDetector::Phase::FirstGap) {
            start_ns_ = t.now_ns;
            start_speed_ = std::clamp(t.command.velocity, .30f, 1.8f);
        }
    }

private:
    DownDetector detector_{};
    int64_t start_ns_ = -1;
    float start_speed_ = 0.f;
};
}
