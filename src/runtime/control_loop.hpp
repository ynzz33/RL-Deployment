#pragma once
#include "chassis_control.hpp"
#include "motor_output.hpp"
#include "policy_worker.hpp"
#include "io/receive_epoch.hpp"
#include <atomic>
#include <functional>

namespace direct::control {
namespace lqr14 {
class Recorder;
}
struct ControlInput {
    FeedbackFrame feedback{};
    ControlRequest request{};
    bool retry_withdrawal = false;
};

class FeedbackProvider {
public:
    virtual ~FeedbackProvider() = default;
    // 控制线程读取 input；now_ns 为单调纳秒，返回 false 结束运行。
    virtual bool read(int64_t now_ns, ControlInput& input) = 0;

    virtual void reset_leg_length(float) {
    }
};

struct LoopScheduling {
    int cpu = -1;          // -1 保持当前线程亲和性。
    int fifo_priority = 0; // 0 保持当前调度策略；实时优先级须显式启用。
};

struct LoopStats {
    uint64_t iterations = 0, late_cycles = 0, missed_slots = 0;
    int64_t maximum_lateness_ns = 0;
    unsigned exit_zero_attempts = 0, exit_zero_accepted = 0;
    unsigned exit_disable_attempts = 0, exit_disable_accepted = 0;
    uint64_t record_errors = 0;
};

struct TransportCounters {
    bool valid = false;
    uint64_t can_callbacks = 0, can_invalid = 0, can_errors = 0, can_queue_drops = 0;
    uint64_t imu_frames = 0, imu_crc_errors = 0, imu_invalid = 0;
    uint64_t foreign_control_frames = 0, format_rejected = 0, serial_errors = 0;
};

struct ControlRecord {
    FeedbackFrame feedback{};
    TickResult control{};
    OutputRecord output{};
    TransportCounters transport{};
    LiveDeviceDiagnostics receiver{};

    struct Timing {
        bool valid = false;
        int64_t input_begin_ns = 0, input_end_ns = 0, compute_begin_ns = 0, compute_end_ns = 0,
                output_begin_ns = 0, output_end_ns = 0;
        int64_t enqueue_begin_ns = 0, enqueued_ns = 0, dequeued_ns = 0;
    } timing{};

    uint64_t log_sequence = 0, log_dropped_before = 0;
};

class ControlLoop {
public:
    using RecordSink = std::function<void(const ControlRecord&)>;

    explicit ControlLoop(const ChassisConfig& config = {}, const lqr14::Bank& bank = lqr14::Bank::installed())
        : core_(config, bank), motors_(config) {
    }

    // 仅由控制线程在 run 返回且故障原因解除后调用。
    void reset_output_fault() {
        motors_.reset_fault();
    }

    bool output_fault_latched() const {
        return motors_.fault_latched();
    }

    // 串联输入、控制、输出与可选记录。shadow 默认空，只在本拍输出处理后取样。
    LoopStats run(FeedbackProvider&,
                  MotorSender&,
                  std::atomic<bool>& stop,
                  PolicyWorker* policy = nullptr,
                  const RecordSink& record = {},
                  LoopScheduling scheduling = {},
                  lqr14::Recorder* shadow = nullptr);

private:
    ChassisControl core_;
    MotorOutput motors_;
};
}
