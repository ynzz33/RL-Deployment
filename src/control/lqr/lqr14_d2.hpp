#pragma once
#include "lqr14_shadow.hpp"

namespace direct::control::lqr14 {

// 当前拍双支撑模型的 M(q)^-1 G(q)。行顺序为 s、yaw、左摆、右摆、pitch、roll、H，
// 列顺序与 Prediction::raw 相同。只表示输入变化引起的广义加速度变化。
using D2Response = std::array<std::array<double, 6>, 7>;

struct D2Result {
    enum class Status { Direct, Allocated, Fallback };
    Status status = Status::Direct;
    unsigned iterations = 0;
    double cost = 0.;
};

// 输入为同一拍 Shadow 联合反馈及反馈所用的实测映射。仅在力矩冲突时更新六路分配和四髋。
// alternate 可提供与实测两腿投影相容的第二工作点，防止依赖单一接地假设。
// 不改 raw、驻车状态或请求冲突标志。求解异常保留已逐通道限矩的输出，不引入撤力条件。
D2Result allocateD2(const Input& input, const D2Response& response, double wheelLimit,
                    double hipLimit, Prediction& command, const D2Response* alternate = nullptr) noexcept;

// 60 mm 名义模型。分别以 IMU 横滚/高度及实测腿长投影展开。原状态和力映射保持不变。
bool d2Responses(const Input& input, D2Response& measured, D2Response& geometry) noexcept;

// NORMAL 入口。传入同拍联合控制解，原本可行时无需计算动力学。
D2Result allocateD2(const Input& input, double wheelLimit, double hipLimit, Prediction& command) noexcept;

} // namespace direct::control::lqr14
