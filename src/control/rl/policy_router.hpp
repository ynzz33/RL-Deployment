#pragma once
#include "control/rl/tensorrt_policy.hpp"
#include <stdexcept>

namespace direct::control {
// 实机和无动力验收共享同一分发，缺少指定引擎时禁止回退到其他模型。
struct PolicyRouter {
    TensorRtPolicy& walk;
    TensorRtPolicy* jump;
    TensorRtPolicy* down;
    TensorRtPolicy* step = nullptr;
    TensorRtPolicy* alt_walk = nullptr;

    std::array<float, action_size> operator()(const PolicyInput& input) const {
        switch (input.profile) {
        case PolicyProfile::Walk:
            return walk.run(input);
        case PolicyProfile::SuperMimicJump:
            return jump ? jump->run(input) : walk.run(input);
        case PolicyProfile::WalkAlt:
            if (alt_walk)
                return alt_walk->run(input);
            break;
        case PolicyProfile::Jump:
            if (jump)
                return jump->run(input);
            break;
        case PolicyProfile::Down:
            if (down)
                return down->run(input);
            break;
        case PolicyProfile::Step:
            if (step)
                return step->run(input);
            break;
        }
        throw std::runtime_error("Requested policy engine unavailable");
    }
};
}
