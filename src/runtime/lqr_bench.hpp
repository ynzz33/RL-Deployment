#pragma once
#include "control/process/board_controller.hpp"
#include "motor_output.hpp"
#include "control_loop.hpp"
#include <atomic>
#include "lqr_bench_program.hpp"

namespace direct::control {
class LqrBenchIo : public MotorSender {
public:
    virtual FeedbackFrame poll() = 0;
    virtual int64_t now() const noexcept = 0;
    virtual void wait_until(int64_t) noexcept = 0;
    virtual void deadline(int64_t) noexcept = 0;
    virtual bool record(const FeedbackFrame&, const TickResult&, const OutputRecord&) noexcept = 0;

    virtual bool record_timed(const FeedbackFrame& f,
                              const TickResult& t,
                              const OutputRecord& o,
                              const ControlRecord::Timing&) noexcept {
        return record(f, t, o);
    }

    virtual bool disabled_confirmed() const noexcept = 0;
};

struct LqrBenchResult {
    Status reason = Status::Idle;
    unsigned enables = 0, updates = 0, zeros = 0, disables = 0;
    unsigned valid_updates = 0, normal_updates = 0;
    unsigned late_cycles = 0;
    int64_t maximum_lateness_ns = 0, maximum_cycle_ns = 0;
    bool deadline_guard_triggered = false;
    bool confirmed = false, disabled = false;
};

// 台架许可来自命令行单轮固定授权，不代表遥控新鲜；保留设备超时、最终门控与故障撤出。
// 以 now（单调纳秒）检查反馈健康；include_dm 决定是否检查髋反馈期限。
Status lqr_bench_health(const FeedbackFrame&, const ChassisConfig&, int64_t now, bool include_dm);
// length 单位 m、duration_ns 为授权时长；通过 I/O 执行、记录，停止或故障时撤出。
LqrBenchResult run_lqr_bench(LqrBenchIo&,
                             const ChassisConfig&,
                             float length,
                             int64_t duration_ns,
                             const std::atomic<bool>&,
                             const LqrBenchProgramConfig* program = nullptr);
}
