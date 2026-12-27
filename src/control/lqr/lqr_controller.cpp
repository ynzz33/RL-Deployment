// LQR 增益求值、速度观测和板端控制器适配。
#include "lqr_controller.hpp"
#include "control/process/board_controller.hpp"
#include "robot/config/control_data.hpp"
#include "robot/estimation/kinematics/portable_trig.hpp"
#include <limits>

namespace direct::control {
GainMatrix evaluate_gain(float left, float right) {
    GainMatrix result{};
    if (!std::isfinite(left) || !std::isfinite(right))
        return result;
    left = std::clamp(left, 0.15f, 0.31f);
    right = std::clamp(right, 0.15f, 0.31f);
    const std::array<float, 10> basis{1,
                                      left,
                                      right,
                                      left * left,
                                      left * right,
                                      right * right,
                                      left * left * left,
                                      left * left * right,
                                      left * right * right,
                                      right * right * right};
    for (unsigned state = 0; state < 10; ++state) {
        for (unsigned output = 0; output < 4; ++output) {
            const auto& row = data::gain_polynomial[state * 4 + output];
            float sum = row[0];
            for (unsigned term = 1; term < basis.size(); ++term)
                sum += row[term] * basis[term];
            result[output][state] = sum;
        }
    }
    return result;
}

void VelocityObserver::correct(unsigned axis, float innovation, float noise) {
    const auto prior = covariance_;
    const float variance = prior[axis][axis] + noise;
    const std::array<float, 2> gain{prior[0][axis] / variance, prior[1][axis] / variance};
    for (unsigned i = 0; i < 2; ++i)
        state_[i] += gain[i] * innovation;
    const std::array<std::array<float, 2>, 2> a{
        {{{1 - (axis == 0 ? gain[0] : 0), axis == 1 ? -gain[0] : 0}},
         {{axis == 0 ? -gain[1] : 0, 1 - (axis == 1 ? gain[1] : 0)}}}};
    for (unsigned i = 0; i < 2; ++i)
        for (unsigned j = 0; j < 2; ++j) {
            float value = gain[i] * noise * gain[j];
            for (unsigned k = 0; k < 2; ++k)
                for (unsigned l = 0; l < 2; ++l)
                    value += a[i][k] * prior[k][l] * a[j][l];
            covariance_[i][j] = value;
        }
    covariance_[0][1] = covariance_[1][0] = 0.5f * (covariance_[0][1] + covariance_[1][0]);
}

float VelocityObserver::update(float wheel_velocity, float acceleration) {
    if (!initialized_) {
        state_ = {wheel_velocity, acceleration};
        covariance_ = {{{{0.1f, 0}}, {{0, 0.25f}}}};
        initialized_ = true;
        return state_[0];
    }
    constexpr float dt = ChassisConfig::dt;
    const auto p = covariance_;
    state_[0] += state_[1] * dt;
    covariance_ = {
        {{{p[0][0] + dt * (p[0][1] + p[1][0]) + dt * dt * p[1][1] + 0.007f, p[0][1] + dt * p[1][1]}},
         {{p[1][0] + dt * p[1][1], p[1][1] + 0.01f}}}};
    correct(1, acceleration - state_[1], 0.25f);
    const float innovation = wheel_velocity - state_[0];
    const float limit = std::max(0.4f, 3 * std::sqrt(std::max(0.0f, covariance_[0][0] + 0.01f)));
    const float ratio = innovation / limit;
    correct(0, innovation, 0.01f * std::max(1.0f, ratio * ratio));
    return state_[0];
}

LqrController::LqrController(const ChassisConfig& config)
    : implementation_(std::make_unique<BoardController>(config)) {
}

LqrController::~LqrController() = default;

void LqrController::reset() {
    implementation_->reset();
}

void LqrController::observe(const FeedbackFrame& f,
                            const EstimatedFeedback& s,
                            const ControlRequest& r,
                            bool permit,
                            bool rl_handover) {
    implementation_->observe(f, s, r, permit, rl_handover);
}

TorqueCommand LqrController::step(const FeedbackFrame& f,
                                  const EstimatedFeedback& s,
                                  const ControlRequest& r) {
    return implementation_->step(f, s, r);
}

const LqrState& LqrController::state() const {
    return implementation_->state();
}

bool LqrController::read_shadow_input(int64_t now_ns, lqr14::Input& input) const noexcept {
    return implementation_->read_shadow_input(now_ns, input);
}

const BoardDiagnostics& LqrController::diagnostics() const {
    return implementation_->diagnostics();
}

bool LqrController::waiting() const {
    return implementation_->waiting();
}

void LqrController::submission(const OutputRecord& r) {
    implementation_->submission(r);
}

std::optional<float> LqrController::take_length_reset() {
    return implementation_->take_length_reset();
}
}
