#pragma once
#include "control/control_types.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control {
using JumpPolicyInput = std::array<float, 150>;

/* 阶段只选择模型，统一安全链拥有最终出力许可。 */
class JumpPolicySwitch {
public:
    explicit JumpPolicySwitch(const JumpPolicyConfig& config = {}) : config_(config) {
    }

    enum Phase {
        Walk,
        Armed,
        Crouch,
        Takeoff,
        Flight,
        Landing,
        Fault
    };

    Phase phase = Walk;

private:
    JumpPolicyConfig config_;
    bool at_top_ = true;
    uint64_t begin_ = 0, landed_ = 0, last_ = 0, off_ = 0, on_ = 0;
    uint32_t reset_ = 0;
    bool seeded_ = false;
    std::array<float, 125> history_{};

public:
    bool update(uint32_t flags, uint32_t reset, uint64_t now, float force,
                bool legs_ready, bool require_fresh_push = false) {
        const bool selected = flags & 1u, top = flags & 2u;
        const bool valid = (flags & 4u) && std::isfinite(force);
        const bool unloaded = force < config_.force_threshold, loaded = force > config_.force_threshold;
        if (!seeded_ || reset != reset_ || now <= last_ || now - last_ > config_.feedback_gap_us) {
            phase = selected ? Armed : Walk;
            at_top_ = top;
            seeded_ = false;
            begin_ = landed_ = off_ = on_ = 0;
        }
        reset_ = reset;
        last_ = now;
        if (!selected) {
            phase = Walk;
            at_top_ = top;
            off_ = on_ = 0;
            return false;
        }
        if (phase == Walk) {
            if (require_fresh_push)
                at_top_ = top;
            phase = Armed;
        }
        // 触发拍先由 Walk 请求最低腿长。后续策略拍两腿均到位且仍承重才起跳。
        if (phase == Armed && top && !at_top_ && valid && loaded) {
            phase = Crouch;
        } else if (phase == Crouch && legs_ready && valid && loaded) {
            // 前推沿已锁存，松杆不取消。退出档位或重置会话时在上方清除。
            phase = Takeoff;
            begin_ = now;
            off_ = on_ = 0;
        }
        at_top_ = top;
        // 支持力估计由H7发布；跳跃计时独立于传统AIR的200ms离地判据。
        if (phase == Takeoff) {
            if (valid && unloaded) {
                if (!off_)
                    off_ = now;
                if (now - off_ >= config_.takeoff_confirm_us) {
                    phase = Flight;
                    on_ = 0;
                }
            } else
                off_ = 0;
        } else if (phase == Flight) {
            // 有效支持力连续超过阈值后才确认落地。
            if (valid && loaded) {
                if (!on_)
                    on_ = now;
                if (now - on_ >= config_.landing_confirm_us) {
                    phase = Landing;
                    landed_ = now;
                }
            } else {
                on_ = 0;
            }
        } else if (phase == Landing) {
            if (!valid) {
                phase = Fault;
            } else if (!loaded) {
                phase = Flight;
                on_ = landed_ = 0;
            } else if (now - landed_ >= config_.landing_buffer_us) {
                phase = Armed;
            }
        }
        // 5 s 期限从请求 Jump 开始，覆盖起跳、飞行和落地缓冲。
        if (phase >= Takeoff && phase <= Landing && now - begin_ >= config_.total_timeout_us)
            phase = Fault;
        if (phase >= Takeoff && phase <= Landing && !valid)
            phase = Fault;
        return phase == Takeoff || phase == Flight || phase == Landing;
    }

    JumpPolicyInput input(const JumpPolicyInput& walk) {
        std::array<float, 25> raw{};
        std::copy_n(walk.begin(), 25, raw.begin());
        raw[6] *= config_.velocity_scale_ratio; // WALK前进命令乘2，Jump乘3。
        raw[8] = config_.height_target * config_.height_scale;
        if (!seeded_) {
            for (unsigned i = 0; i < 5; i++)
                std::copy(raw.begin(), raw.end(), history_.begin() + 25 * i);
            seeded_ = true;
        } else {
            std::move(history_.begin() + 25, history_.end(), history_.begin());
            std::copy(raw.begin(), raw.end(), history_.begin() + 100);
        }
        JumpPolicyInput result{};
        std::copy(raw.begin(), raw.end(), result.begin());
        std::copy(history_.begin(), history_.end(), result.begin() + 25);
        return result;
    }
};
}
