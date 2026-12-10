// 验证腿几何、雅可比和目标过渡的数值边界。
#include "control/geometry/leg_geometry_controller.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace direct::control;

namespace {
void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}

FeedbackFrame input(int64_t t = 1000000000) {
    FeedbackFrame f;
    f.now_ns = t;
    f.motor_received_ns.fill(t);
    f.hip_position = {-0.81516f, 0.683004f, -0.858495f, 0.633245f};
    f.motors_valid = f.hips_enabled = true;
    return f;
}

float energy(const std::array<LegState, 2>& legs, float length, float angle) {
    float value = 0;
    for (const auto& l : legs) {
        const float a = angle - l.angle, d = length - l.length;
        value += 0.5f * 2200 * d * d + 0.5f * 20 * a * a;
    }
    return value;
}
}

int main() {
    try {
        ChassisConfig cfg;
        check(cfg.lqr.pd.leg_len[0].kp == 2200 &&
                  std::abs(cfg.lqr.pd.leg_len[0].kd * MACHINE_LQR_DT - 25) < 1e-4f &&
                  cfg.jump.process.angle_kp == 20 && cfg.jump.process.angle_kd == 1.5f,
              "source PD config");
        for (float length : {0.18f, 0.23f, 0.28f})
            for (float angle : {-10 * pi / 180, 0.0f, 10 * pi / 180}) {
                LegGeometryController controller;
                auto f = input();
                auto measured = controller.measure(f);
                check(measured[0].valid && measured[1].valid && measured[0].length > 0.33f,
                      "measured geometry must not be rejected by target limit");
                check(controller.start(f, length, angle, 3000000000LL), "valid targets rejected");
                auto first = controller.step(f);
                check(first.torque.valid, "geometry control incorrectly requires IMU/RC");
                for (float v : first.torque.hips)
                    check(std::abs(v) < 1e-5f, "initial reference not seeded from measurement");
                f.now_ns += 3000000000LL;
                f.motor_received_ns.fill(f.now_ns);
                auto end = controller.step(f);
                check(end.torque.valid, "endpoint computation");
                for (unsigned side = 0; side < 2; ++side) {
                    check(std::abs(end.length_reference[side] - length) < 1e-6f &&
                              std::abs(end.angle_reference[side] - angle) < 1e-6f,
                          "both legs must reach the same target");
                }
                for (float v : end.torque.hips)
                    check(std::isfinite(v) && std::abs(v) <= 40, "hip torque bound");
                check(end.torque.wheels[0] == 0 && end.torque.wheels[1] == 0,
                      "geometry controller drives wheels");
                auto moved = f;
                for (unsigned i = 0; i < 4; ++i)
                    moved.hip_position[i] += 1e-5f * end.torque.hips[i];
                check(energy(controller.measure(moved), length, angle) < energy(end.measured, length, angle),
                      "Jacobian mapped torque increases target error");
                for (unsigned i = 0; i < 4; ++i) {
                    auto stale = f;
                    stale.motor_received_ns[i] -= 200000001;
                    check(!controller.step(stale).torque.valid, "individual hip timeout ignored");
                }
                auto fault = f;
                fault.hip_fault_confirmed = true;
                check(!controller.step(fault).torque.valid, "confirmed fault ignored");
            }
        LegGeometryController invalid;
        check(!invalid.start(input(), 0.29f, 0, 0) && !invalid.start(input(), 0.23f, 11 * pi / 180, 0),
              "target bounds");
        auto legs = LegGeometryController{}.measure(input());
        std::cout << "Initial measured left=" << legs[0].length << "m/" << legs[0].angle * 180 / pi
                  << "deg right=" << legs[1].length << "m/" << legs[1].angle * 180 / pi << "deg\n";
        std::cout
            << "PASS geometric PD source config, shared solver/Jacobian, seed, target bounds, physical gradient, no IMU/RC and per-hip deadline\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
