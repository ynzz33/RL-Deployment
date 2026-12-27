#pragma once
#include <cstdint>
#include <memory>
#include <string>

namespace direct::control {
class ChassisControl;
struct FeedbackFrame;
struct TickResult;
struct OutputRecord;

namespace lqr14 {
class Bank;
struct Stats {
    uint32_t bankId = 0;
    uint64_t attempted = 0, dropped = 0, written = 0, segments = 0, invalid = 0, outsideGrid = 0;
    uint64_t writeErrors = 0, maxStepNs = 0;
};

// 必须在启动控制循环前构造。单一生产者在发送处理结束后调用，不返回任何力矩。
class Recorder {
public:
    Recorder(const std::string& bankPath, const std::string& newCsv);
    ~Recorder();
    const Bank& bank() const noexcept;

    // slot 包含跳过的调度拍。缺拍、模式退出及代次变化都切断积分历史。
    void observe(const ChassisControl&,
                 const FeedbackFrame&,
                 const TickResult&,
                 const OutputRecord&,
                 uint64_t slot) noexcept;
    // 仅生产者停止后调用。先排空记录再返回统计，不参与原输出的成功判定。
    Stats finish();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace lqr14
} // namespace direct::control
