#pragma once
#include "robot/estimation/feedback_estimator.hpp"
#include "control/math.hpp"
#include <memory>

namespace direct::control {
using GainMatrix = std::array<std::array<float, 10>, 4>;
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
    float update(float wheel_velocity, float acceleration);
    void reset() { *this = {}; }
private:
    void correct(unsigned axis, float innovation, float noise);
    std::array<float, 2> state_{};
    std::array<std::array<float, 2>, 2> covariance_{};
    bool initialized_ = false;
};
class BoardController;struct BoardDiagnostics;struct OutputRecord;
class LqrController {
public:
    explicit LqrController(const ChassisConfig& config = {});
    ~LqrController();
    TorqueCommand step(const FeedbackFrame&, const EstimatedFeedback&, const ControlRequest&);
    void reset();
    const LqrState& state() const;
    const BoardDiagnostics& diagnostics()const;
    bool waiting()const;
    void observe(const FeedbackFrame&,const EstimatedFeedback&,const ControlRequest&,bool drive_permitted);
    void submission(const OutputRecord&);
    std::optional<float> take_length_reset();
private:
    std::unique_ptr<BoardController> implementation_;
};
}
