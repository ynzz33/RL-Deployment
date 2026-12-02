#pragma once
#include "control/control_types.hpp"

namespace direct::control {
struct SafetyDecision {
    Status status = Status::Idle;
    bool permit = false, enable_requested = false, withdraw = false, fault_latched = false;
};
class SafetySupervisor {
public:
    explicit SafetySupervisor(const ChassisConfig& config = {}) : config_(config) {}
    SafetyDecision evaluate(const FeedbackFrame&, const ControlRequest&, bool imu_numerically_valid);
    void trip(Status reason, int64_t now_ns = -1);
    SafetyDecision decision();
    // Numerical restart never acknowledges a safety fault.
    void restart_session();
    Status fault() const { return fault_; }
private:
    Status base_health(const FeedbackFrame&, bool imu_numerically_valid) const;
    bool fresh(int64_t now, int64_t received, int64_t timeout) const;
    ChassisConfig config_;
    Status fault_ = Status::Idle, status_ = Status::Idle;
    int64_t arming_since_ = -1, active_since_ = -1;
    int64_t last_now_ns_ = -1, fault_since_ns_ = -1, release_received_ns_ = -1;
    bool release_seen_ = false, pending_withdraw_ = false, enable_sent_ = false;
    bool enable_requested_ = false;
};
}
