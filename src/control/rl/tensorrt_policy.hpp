#pragma once
#include "control/control_types.hpp"
#include <memory>
#include <string>

namespace direct::control {
class TensorRtPolicy {
public:
    TensorRtPolicy(const std::string& engine_path,const std::string& expected_sha256);
    ~TensorRtPolicy();
    TensorRtPolicy(const TensorRtPolicy&)=delete;
    TensorRtPolicy& operator=(const TensorRtPolicy&)=delete;
    std::array<float,action_size> run(const PolicyInput& input);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
