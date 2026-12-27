#pragma once
#include "control/lqr/lqr_controller.hpp"
#include <memory>
#include "manual_bench_permit.hpp"

namespace direct::control {
struct OutputRecord;

class BoardController {
public:
    explicit BoardController(const ChassisConfig&);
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
    const LqrState& state() const;
    // 时间戳必须与已完成的正常平衡拍相符。只在原输出处理之后使用。
    bool read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept;
    const BoardDiagnostics& diagnostics() const;
    bool waiting() const;
    // 消费实际发送记录，确认过程输出的提交结果。
    void submission(const OutputRecord&);
    // 取走一次性腿长目标重置请求，单位 m。
    std::optional<float> take_length_reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
