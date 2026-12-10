#pragma once
#include "control/control_types.hpp"
#include <memory>
#include <string>

namespace direct::control {
class TensorRtPolicy {
public:
    // 加载 engine_path，校验 expected_sha256 并完成预热；失败抛出异常。
    TensorRtPolicy(const std::string& engine_path, const std::string& expected_sha256);
    ~TensorRtPolicy();
    TensorRtPolicy(const TensorRtPolicy&) = delete;
    TensorRtPolicy& operator=(const TensorRtPolicy&) = delete;
    // input 为训练契约定义的观测，返回模型顺序的动作。
    std::array<float, action_size> run(const PolicyInput& input);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
