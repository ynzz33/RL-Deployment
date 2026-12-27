#pragma once
#include "control/lqr/lqr14_normal.hpp"
#include "robot/estimation/feedback_estimator.hpp"
#include "process_status.hpp"
#include <memory>
#include "manual_bench_permit.hpp"

namespace direct::control {
class BoardController {
public:
    // NORMAL 由完整联合十四态控制。表的生命周期须覆盖控制器。
    explicit BoardController(const ChassisConfig&, const lqr14::Bank& bank = lqr14::Bank::installed());
    ~BoardController();
    // 清空实例内部的过程历史与控制状态。
    void reset();
    // 更新检测器。rl_handover 只影响本拍低高度初判，不替代驱动许可。
    void observe(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&,
                 bool drive_permitted, bool rl_handover = false);
    // 按当前过程推进一拍，返回关节力矩。
    TorqueCommand step(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&);
    // 独立的限时台架入口；正式控制仍要求真实遥控。
    TorqueCommand step_manual_bench(const FeedbackFrame&,
                                    const EstimatedFeedback&,
                                    const ControlRequest&,
                                    const ManualBenchPermit&);
    // 只读本拍正常平衡快照，不重新推进观测器或驻车历史。
    bool read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept;
    const lqr14::NormalFrame* normal14() const noexcept;
    const BoardDiagnostics& diagnostics() const;
    bool waiting() const;
    // 取走一次性腿长目标重置请求，单位 m。
    std::optional<float> take_length_reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
