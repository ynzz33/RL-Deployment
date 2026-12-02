#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include "runtime/policy_worker.hpp"
#include "runtime/control_loop.hpp"
#include "diagnostics/async_recorder.hpp"
#include "control_reference_vectors.hpp"
#include "robot/estimation/kinematics/leg_solver.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace direct::control;
namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
FeedbackFrame feedback(int tick) {
    FeedbackFrame in{};
    in.now_ns = int64_t(tick + 1) * 1000000;
    in.hip_position = {-0.4f, 0.4f, -0.4f, 0.4f};
    in.motor_received_ns.fill(in.now_ns);
    in.imu_received_ns = in.now_ns;
    in.remote_received_ns = in.now_ns;
    in.remote_valid = true;
    in.imu.quaternion = {1, 0, 0, 0};
    in.imu.acc_g = {0, 0, 1};
    in.motors_valid = in.hips_enabled = in.imu_valid = true;
    return in;
}
ControlRequest request(Mode mode) {
    ControlRequest out{};
    out.mode = mode;
    out.leg_length = ChassisConfig{}.initial_leg_length;
    out.operator_enabled = out.output_permitted = out.normal_balance = true;
    return out;
}
struct Sender : MotorSender {
    std::vector<MotorFrame> sent;
    int fail_index = -1;
    bool send(const MotorFrame& frame) noexcept override {
        sent.push_back(frame);
        return int(sent.size()) - 1 != fail_index;
    }
};
int raw(const MotorFrame& frame, unsigned slot) {
    const unsigned code = unsigned(frame.data[slot * 2]) * 256 + frame.data[slot * 2 + 1];
    return code < 32768 ? int(code) : int(code) - 65536;
}
unsigned dm_code(const MotorFrame& frame) { return (unsigned(frame.data[6] & 15) << 8) | frame.data[7]; }
void kinematics() {
    for (int sample = 0; sample < 50; ++sample) {
        const float front = 2.4f + float(sample) * 0.008f;
        const float rear = 0.3f + float(sample) * 0.006f;
        const auto state = solve_leg(front, rear, 0.2f, -0.1f, 0.21f, 0.25f);
        require(state.valid, "reachable five-bar pose");
        constexpr float delta = 0.0005f;
        const auto plus = solve_leg(front + delta, rear, 0, 0, 0.21f, 0.25f);
        const auto minus = solve_leg(front - delta, rear, 0, 0, 0.21f, 0.25f);
        const float length_derivative = (plus.length - minus.length) / (2 * delta);
        const float angle_derivative = std::remainder(plus.angle - minus.angle, 2 * pi) / (2 * delta);
        require(std::abs(state.jacobian[0][0] - length_derivative) < 0.002f, "lookup kinematics length derivative consistency");
        require(std::abs(state.jacobian[1][0] - angle_derivative) < 0.008f, "lookup kinematics angle derivative consistency");
        leg_state_t reference{};
        Leg_Init(&reference);
        reference.config = {0.21f, 0.25f, 0};
        reference.input = {front, rear, 0.2f, -0.1f};
        require(Leg_Solve(&reference) && state.length == reference.output.virtual_leg_length &&
                state.jacobian[1][0] == reference.output.leg_jac[1][0], "C++ adapter preserves existing pure-math result");
        const auto torque = state.torques(50, 3);
        const float joint_power = torque[0] * 0.2f + torque[1] * -0.1f;
        require(std::abs(joint_power - 50 * state.length_rate - 3 * state.angle_rate) < 0.0001f, "virtual work consistency");
    }
    require(!solve_leg(0, 0, 0, 0, 0.21f, 0.25f).valid, "coincident centers invalid");
}
void encoding() {
    TorqueCommand torque{};
    torque.valid = true;
    torque.hips = {1000, -1000, 1000, -1000};
    torque.wheels[0] = 0.4f;
    auto frames = MotorOutput::encode(torque);
    require(dm_code(frames[0]) == 4095 && dm_code(frames[1]) == 0 &&
            dm_code(frames[2]) == 0 && dm_code(frames[3]) == 4095, "40Nm limits and physical output signs");
    require(frames[0].id == 1 && frames[1].id == 3 && frames[2].id == 2 && frames[3].id == 4, "hip ID mapping");
    require(raw(frames[4], 1) == -1367 && raw(frames[4], 0) == 0 && raw(frames[4], 2) == 0 && raw(frames[4], 3) == 0,
            "C620 0.4Nm conversion, left slot and unused slots");
    torque.hips[0] = std::numeric_limits<float>::quiet_NaN();
    frames = MotorOutput::encode(torque);
    require(dm_code(frames[0]) == 2047 && raw(frames[4], 1) == 0, "nonfinite candidate withdraws all channels");
    TickResult tick{};
    tick.permit = tick.dispatch = tick.candidate.valid = true;
    tick.candidate.hips[0] = 1;
    Sender sender;
    sender.fail_index = 2;
    MotorOutput output;
    auto record = output.apply(tick, sender);
    require(record.fault_latched && record.zero_attempts == 5 && record.zero_accepted == 5, "partial submit triggers per-bus zero attempts");
    sender.fail_index = -1;
    require(!output.apply(tick, sender).applied.valid, "recovered sender does not auto-clear output latch");
    output.reset_fault();
    require(output.apply(tick, sender).applied.valid, "explicit latch reset");
    sender.sent.clear(); tick.dispatch = false;
    output.apply(tick, sender);
    require(sender.sent.empty(), "non-dispatch tick does not send");
}
void lqr_lifecycle() {
    ChassisControl first, independent;
    require(first.tick(feedback(0), {}).status == Status::Idle, "default request remains idle");
    first.reset();
    const auto command = request(Mode::Lqr);
    auto tick = first.tick(feedback(0), command);
    require(tick.candidate.valid && tick.dispatch, "native LQR complete normal path");
    const auto initial = tick.candidate;
    for (int i = 1; i < 80; ++i) require(first.tick(feedback(i), command).candidate.valid, "LQR consecutive iterations");
    const auto another = independent.tick(feedback(0), command);
    require(another.candidate.hips == initial.hips && another.candidate.wheels == initial.wheels, "controller instances have independent state");
    first.reset();
    require(first.tick(feedback(0), command).candidate.hips == initial.hips, "LQR reset deterministic");
    auto bad = feedback(1);
    bad.imu.quaternion = {};
    tick = first.tick(bad, command);
    require(!tick.permit && !tick.candidate.valid && tick.dispatch, "invalid quaternion withdraws LQR");
}
void rl_lifecycle() {
    ChassisControl core;
    const auto command = request(Mode::Rl);
    PolicyResult action{};
    TickResult tick{};
    for (int i = 0; i <= 10; ++i) {
        tick = core.tick(feedback(i), command);
        require(tick.candidate.valid && tick.dispatch == (i % 5 == 0), "RL warmup and 200Hz cadence");
        if (tick.policy_requested) action.input = tick.policy;
    }
    require(action.input.sequence == 1, "100Hz request after two zero-action warmup substeps");
    for (unsigned i = 0; i < observation_size; ++i)
        require(action.input.observation[i] == action.input.history[(history_frames - 1) * observation_size + i], "history newest frame");
    action.action = {0.1f, -0.2f, 0.3f, 0.4f, -0.5f, -0.6f};
    action.valid = true;
    require(core.accept_policy(action, feedback(11).now_ns), "valid policy result accepted");
    require(!core.accept_policy(action, feedback(11).now_ns), "duplicate policy result rejected");
    for (int i = 11; i <= 15; ++i) tick = core.tick(feedback(i), command);
    require(std::abs(tick.candidate.wheels[0] - 0.3f) < 1e-6f && std::abs(tick.candidate.wheels[1] - 0.6f) < 1e-6f,
            "network wheel slots 2/5, velocity P and model signs");
    const auto held = tick.candidate;
    tick = core.tick(feedback(16), command);
    require(!tick.dispatch && tick.candidate.hips == held.hips, "non-PD tick retains candidate");
    auto bad = feedback(17); bad.motors_valid = false;
    tick = core.tick(bad, command);
    require(tick.dispatch && !tick.permit && !tick.candidate.valid, "withdrawal even on non-PD tick");
    require(!core.accept_policy(action, feedback(18).now_ns), "old generation action rejected");
    ChassisControl timeout;
    for (int i = 0; i <= 105; ++i) tick = timeout.tick(feedback(i), command);
    require(tick.status == Status::PolicyTimeout && tick.fault_latched && !tick.candidate.valid,
            "policy timeout latches instead of automatically recovering");
    tick = timeout.tick(feedback(105), command);
    require(!tick.candidate.valid && tick.fault_latched, "bad time cannot clear an existing safety fault");
}
void worker() {
    PolicyWorker thread([](const PolicyInput& input) {
        std::array<float, action_size> action{};
        action[0] = float(input.sequence);
        return action;
    });
    PolicyInput input{}; input.sequence = 7; input.generation = 4;
    thread.submit(input);
    std::optional<PolicyResult> result;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!result && std::chrono::steady_clock::now() < deadline) {
        result = thread.take_result();
        std::this_thread::yield();
    }
    require(result && result->valid && result->action[0] == 7 && result->input.generation == 4, "complete cross-thread policy handoff");
}
void scheduled_loop() {
    struct Source : FeedbackProvider {
        unsigned count = 0;
        bool read(int64_t now, ControlInput& input) override {
            if (count++ == 10) return false;
            input.feedback = feedback(0);
            input.feedback.now_ns = input.feedback.imu_received_ns = now;
            input.feedback.remote_received_ns = now;
            input.feedback.motor_received_ns.fill(now);
            input.request = request(Mode::Lqr);
            return true;
        }
    } source;
    std::atomic<bool> stop{false};
    std::atomic<unsigned> records{0};
    AsyncRecorder recorder([&](const ControlRecord& record) {
        require(record.control.candidate.valid || record.control.status == Status::WaitingEnable || record.control.disable_requested,
                "background log receives normal/enable-confirmation records");
        ++records;
    });
    Sender sender;
    ControlLoop loop;
    const auto stats = loop.run(source, sender, stop, nullptr,
        [&](const ControlRecord& record) { recorder.enqueue(record); });
    recorder.stop();
    require(stats.iterations == 10 && records == 11 && recorder.dropped() == 0 && recorder.write_errors() == 0 &&
            stats.exit_zero_accepted == 5 && stats.exit_disable_accepted == 4,
            "scheduled control and asynchronous recorder drain");
    require(sender.sent.size() == 58 && dm_code(sender.sent[sender.sent.size() - 9]) == 2047 &&
            raw(sender.sent[sender.sent.size() - 5], 0) == 0 &&
            raw(sender.sent[sender.sent.size() - 5], 1) == 0 && sender.sent.back().data[7] == 0xfd,
            "source end submits six-motor zero and four DM disable requests");
}
void numerical_reference() {
    FeedbackEstimator estimator;
    LqrController controller;
    unsigned next = 0;
    for (int i = 0; i < 400; ++i) {
        auto in = feedback(i);
        in.hip_velocity = {0.01f, -0.02f, 0.03f, -0.01f};
        in.wheel_velocity = {0.1f, 0.12f};
        in.imu.gyro_deg_s = {0.1f, -0.2f, 0.3f};
        in.imu.euler_deg = {0.2f, 0.3f, 1.0f};
        auto command = request(Mode::Lqr);
        command.leg_length = 0.22f;
        command.velocity = i < 80 ? 0 : 0.1f;
        command.yaw_rate = i < 180 ? 0 : 0.1f;
        const auto torque = controller.step(in, estimator.update(in), command);
        require(torque.valid, "normal LQR numerical reference run");
        if (next < reference::normal.size() && reference::normal[next].tick == i) {
            const auto& expected = reference::normal[next++].torque;
            for (unsigned j = 0; j < 4; ++j)
                require(std::abs(torque.hips[j] - expected[j]) < 0.0001f, "hip output vs stored 99ca4bd numerical reference");
            for (unsigned j = 0; j < 2; ++j)
                require(std::abs(torque.wheels[j] - expected[j + 4]) < 0.0001f, "wheel output vs stored 99ca4bd numerical reference");
        }
    }
    require(next == reference::normal.size(), "all reference checkpoints consumed");
}
}
int main() {
    try {
        kinematics(); std::cout << "PASS reused kinematics, adapter mapping and virtual work\n";
        encoding(); std::cout << "PASS torque encoding and transport lifecycle\n";
        lqr_lifecycle(); std::cout << "PASS independent LQR instances and reset\n";
        rl_lifecycle(); std::cout << "PASS RL observation/history/PD scheduling and withdrawal\n";
        worker(); std::cout << "PASS asynchronous inference handoff\n";
        scheduled_loop(); std::cout << "PASS scheduled loop and background recorder\n";
        numerical_reference(); std::cout << "PASS 400-tick stored numerical reference\n";
    } catch (const std::exception& error) { std::cerr << "FAIL " << error.what() << '\n'; return 1; }
}
