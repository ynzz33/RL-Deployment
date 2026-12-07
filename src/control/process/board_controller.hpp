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
    void reset();
    void observe(const FeedbackFrame&,const EstimatedFeedback&,const ControlRequest&,bool drive_permitted);
    TorqueCommand step(const FeedbackFrame&,const EstimatedFeedback&,const ControlRequest&);
    // Separate finite bench path; formal ChassisControl still requires real RC.
    TorqueCommand step_manual_bench(const FeedbackFrame&,const EstimatedFeedback&,const ControlRequest&,const ManualBenchPermit&);
    const LqrState& state()const;
    const BoardDiagnostics& diagnostics()const;
    bool waiting()const;
    void submission(const OutputRecord&);
    std::optional<float> take_length_reset();
private:
    struct Impl;std::unique_ptr<Impl> impl_;
};
}
