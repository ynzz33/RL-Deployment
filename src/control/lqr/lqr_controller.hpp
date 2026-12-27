#pragma once
#include "robot/estimation/feedback_estimator.hpp"
#include "control/math.hpp"
#include <memory>

namespace direct::control {
using GainMatrix = std::array<std::array<float, 10>, 4>;
// 按左右腿长（m）求值增益多项式，输出 4×10 增益矩阵。
GainMatrix evaluate_gain(float left_length, float right_length);

struct LqrState {
    std::array<float, 10> state{}, target{};
    std::array<float, 4> output{};
    std::array<float, 2> axial_force{}, length_reference{};
    GainMatrix gain{};
    bool valid = false;
};

class VelocityObserver {
public:
    // 融合轮速（m/s）和前向加速度（m/s²），返回速度估计。
    float update(float wheel_velocity, float acceleration);

    void reset() {
        *this = {};
    }

private:
    void correct(unsigned axis, float innovation, float noise);
    std::array<float, 2> state_{};
    std::array<std::array<float, 2>, 2> covariance_{};
    bool initialized_ = false;
};
namespace lqr14 {
struct Input;
}
class BoardController;
struct BoardDiagnostics;
struct OutputRecord;

class LqrController {
public:
    explicit LqrController(const ChassisConfig& config = {});
    ~LqrController();
    // 由反馈、估计状态和操作请求推进一拍过程控制，返回关节力矩。
    TorqueCommand step(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&);
    void reset();
    const LqrState& state() const;
    // 只复制本拍 NORMAL 所用的测量、斜坡和力映射，不推进控制状态。
    bool read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept;
    const BoardDiagnostics& diagnostics() const;
    bool waiting() const;
    // 更新过程观测。rl_handover 仅在连续出力的 RL 直接切入 LQR 首拍有效。
    void observe(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&,
                 bool drive_permitted, bool rl_handover = false);
    // 回传实际输出记录，供过程控制器确认使能与撤出进度。
    void submission(const OutputRecord&);
    // 取走一次性腿长目标重置请求，单位 m。
    std::optional<float> take_length_reset();

private:
    std::unique_ptr<BoardController> implementation_;
};
}
