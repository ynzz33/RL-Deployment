#pragma once
#include "chassis_control.hpp"
#include "motor_output.hpp"
#include "policy_worker.hpp"
#include <atomic>
#include <functional>

namespace direct::control {
struct ControlInput { FeedbackFrame feedback{}; ControlRequest request{}; };
class FeedbackProvider {
public:
    virtual ~FeedbackProvider() = default;
    // Called by the control owner. false ends the run; timestamps are monotonic ns.
    virtual bool read(int64_t now_ns, ControlInput& input) = 0;
    virtual void reset_leg_length(float) {}
};
struct LoopScheduling {
    int cpu = -1;          // -1 retains the calling thread's affinity.
    int fifo_priority = 0; // 0 retains its current policy. Explicitly opt in on Linux.
};
struct LoopStats {
    uint64_t iterations = 0, late_cycles = 0, missed_slots = 0;
    int64_t maximum_lateness_ns = 0;
    unsigned exit_zero_attempts = 0, exit_zero_accepted = 0;
    unsigned exit_disable_attempts = 0, exit_disable_accepted = 0;
    uint64_t record_errors = 0;
};
struct TransportCounters {
    bool valid=false;
    uint64_t can_callbacks=0,can_invalid=0,can_errors=0,can_queue_drops=0;
    uint64_t imu_frames=0,imu_crc_errors=0,imu_invalid=0;
    uint64_t foreign_control_frames=0,format_rejected=0,serial_errors=0;
};
struct ControlRecord {
    FeedbackFrame feedback{};
    TickResult control{};
    OutputRecord output{};
    TransportCounters transport{};
};
class ControlLoop {
public:
    using RecordSink = std::function<void(const ControlRecord&)>;
    explicit ControlLoop(const ChassisConfig& config = {}) : core_(config), motors_(config) {}
    // Owner thread only, after run has returned and the fault cause is resolved.
    void reset_output_fault() { motors_.reset_fault(); }
    bool output_fault_latched() const { return motors_.fault_latched(); }
    LoopStats run(FeedbackProvider&, MotorSender&, std::atomic<bool>& stop,
                  PolicyWorker* policy = nullptr, const RecordSink& record = {}, LoopScheduling scheduling = {});
private:
    ChassisControl core_;
    MotorOutput motors_;
};
}
