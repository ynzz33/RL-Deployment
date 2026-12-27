#pragma once
#include "control/control_types.hpp"
#include <cmath>

namespace direct::control {
// SM4500_AUTO_Jetson_FP32：只有已验收的 memory_out[131] 决定下一拍相位。
// 0.56 是训练侧定义的单拍事件编码，只写入模型输入，不作为实体腿长或控制目标。
class SuperMimicJump {
public:
    static constexpr unsigned phase_index = 131;
    static constexpr float preload_end = 140.f, last_phase = 262.f;
    static constexpr float pulse = .56f * 5.f;

    void reset() {
        released_ = false;
    }

    bool prepare(PolicyInput& input, const ControlRequest& cmd, bool support_valid, bool loaded) {
        auto& memory = *input.walk_memory;
        const float phase = memory[phase_index];
        if (!cmd.jump_policy_standby) {
            reset();
            if (phase > 0.f)
                memory = {}; // 退出右下后不得继续未完成的预压或蹬伸。
            return true;
        }
        // 进入待定时已前推、持续顶杆、动作中再次前推，均不产生第二次触发。
        const bool rising = released_ && cmd.jump;
        released_ = !cmd.jump;
        if (phase == 0.f) {
            if (!rising || !support_valid || !loaded)
                return true;
            input.observation[8] = pulse;
        } else {
            if (!support_valid)
                return false;
            if (phase == last_phase)
                return true; // 本次返回相位 0，恢复普通倍率。
            if (phase == preload_end && !loaded) {
                memory = {}; // 蹬伸前失去承重，取消本次动作，须重新触发。
                return true;
            }
        }
        input.profile = PolicyProfile::SuperMimicJump;
        return true;
    }

    static bool valid_phase(const PolicyInput& request, const WalkMemory& next) {
        const float previous = (*request.walk_memory)[phase_index];
        const float expected = request.profile == PolicyProfile::SuperMimicJump ? previous + 1.f : 0.f;
        return next[phase_index] == expected && expected <= last_phase;
    }

private:
    bool released_ = false;
};
}
