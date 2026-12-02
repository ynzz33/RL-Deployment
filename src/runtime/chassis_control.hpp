#pragma once
#include "control/lqr/lqr_controller.hpp"
#include "control/rl/rl_controller.hpp"
#include "safety_supervisor.hpp"

namespace direct::control {
// One owner thread per instance; all histories belong to that instance.
class ChassisControl {
public:
    explicit ChassisControl(const ChassisConfig& config = {});
    TickResult tick(const FeedbackFrame& feedback, const ControlRequest& request);
    bool accept_policy(const PolicyResult& result, int64_t now_ns);
    void reset();
    void notify_transport_fault();
    void notify_stop();
    Status fault_reason() const { return safety_.fault(); }
    const LqrState& lqr_state() const { return lqr_.state(); }
    const RlPdState& rl_pd() const { return rl_.pd_state(); }
    const ChassisConfig& config() const { return config_; }
private:
    void clear_session();
    void run_rl(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&, TickResult&);
    ChassisConfig config_;
    FeedbackEstimator estimator_;
    LqrController lqr_;
    RlController rl_;
    SafetySupervisor safety_;
    Mode active_ = Mode::Idle;
    uint64_t generation_ = 0, sequence_ = 0, tick_ = 0;
    int64_t last_ns_ = -1, action_ns_ = 0;
    PolicyInput pending_input_{};
    std::array<float, action_size> action_{};
    TorqueCommand held_{};
    unsigned fallen_ticks_ = 0;
    bool pending_ = false, action_ready_ = false, action_unused_ = false, rl_failed_ = false;
};
}
