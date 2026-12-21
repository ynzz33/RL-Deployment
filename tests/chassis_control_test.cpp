// 离线验证底盘单拍调度、模式切换和策略时序。
#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include "runtime/policy_worker.hpp"
#include "runtime/control_loop.hpp"
#include "diagnostics/async_recorder.hpp"
#include "robot/estimation/kinematics/leg_solver.h"
#include <algorithm>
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
    if (!condition)
        throw std::runtime_error(message);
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
    out.leg_length = ChassisConfig{}.rc.len_init;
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

unsigned dm_code(const MotorFrame& frame) {
    return (unsigned(frame.data[6] & 15) << 8) | frame.data[7];
}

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
        require(std::abs(state.jacobian[0][0] - length_derivative) < 0.002f,
                "lookup kinematics length derivative consistency");
        require(std::abs(state.jacobian[1][0] - angle_derivative) < 0.008f,
                "lookup kinematics angle derivative consistency");
        leg_state_t reference{};
        Leg_Init(&reference);
        reference.config = {0.21f, 0.25f, 0};
        reference.input = {front, rear, 0.2f, -0.1f};
        require(Leg_Solve(&reference) && state.length == reference.output.virtual_leg_length &&
                    state.jacobian[1][0] == reference.output.leg_jac[1][0],
                "C++ adapter preserves existing pure-math result");
        const auto torque = state.torques(50, 3);
        const float joint_power = torque[0] * 0.2f + torque[1] * -0.1f;
        require(std::abs(joint_power - 50 * state.length_rate - 3 * state.angle_rate) < 0.0001f,
                "virtual work consistency");
    }
    require(!solve_leg(0, 0, 0, 0, 0.21f, 0.25f).valid, "coincident centers invalid");
}

void encoding() {
    TorqueCommand torque{};
    torque.valid = true;
    torque.hips = {1000, -1000, 1000, -1000};
    torque.wheels[0] = 0.4f;
    auto frames = MotorOutput::encode(torque);
    require(dm_code(frames[0]) == 3564 && dm_code(frames[1]) == 531 && dm_code(frames[2]) == 531 &&
                dm_code(frames[3]) == 3564,
            "40 Nm limit inside 54 Nm MIT range with physical signs");
    const ChassisConfig config{};
    for (const auto profile : {PolicyProfile::Walk, PolicyProfile::Jump}) {
        const float limit = profile == PolicyProfile::Jump
                                ? 40.f * JumpPolicyConfig::output_scale
                                : 40.f;
        for (int i = -540; i <= 540; ++i) {
            const float requested = i / 10.f;
            torque.hips.fill(requested);
            const auto encoded = MotorOutput::encode(torque, config, profile);
            for (int hip = 0; hip < 4; ++hip) {
                const float decoded = (float(dm_code(encoded[hip])) * 108.f / 4095.f - 54.f) *
                                      (hip < 2 ? 1.f : -1.f);
                require(std::abs(decoded) <= limit &&
                            std::abs(decoded - std::clamp(requested, -limit, limit)) <= 108.f / 4095.f + 1e-5f,
                        "MIT torque round trip within one code and inside the software limit");
            }
        }
    }
    require(frames[0].id == 1 && frames[1].id == 3 && frames[2].id == 2 && frames[3].id == 4,
            "hip ID mapping");
    require(raw(frames[4], 1) == -1367 && raw(frames[4], 0) == 0 && raw(frames[4], 2) == 0 &&
                raw(frames[4], 3) == 0,
            "C620 0.4Nm conversion, left slot and unused slots");
    torque.hips[0] = std::numeric_limits<float>::quiet_NaN();
    frames = MotorOutput::encode(torque);
    require(dm_code(frames[0]) == 2047 && raw(frames[4], 1) == 0,
            "nonfinite candidate withdraws all channels");
    TickResult tick{};
    tick.permit = tick.dispatch = tick.candidate.valid = true;
    tick.candidate.hips[0] = 1;
    Sender sender;
    sender.fail_index = 2;
    MotorOutput output;
    auto record = output.apply(tick, sender);
    require(record.fault_latched && record.zero_attempts == 5 && record.zero_accepted == 5,
            "partial submit triggers per-bus zero attempts");
    sender.fail_index = -1;
    require(!output.apply(tick, sender).applied.valid, "recovered sender does not auto-clear output latch");
    output.reset_fault();
    require(output.apply(tick, sender).applied.valid, "explicit latch reset");
    sender.sent.clear();
    tick.dispatch = false;
    output.apply(tick, sender);
    require(sender.sent.empty(), "non-dispatch tick does not send");
}

void lqr_lifecycle() {
    ChassisControl first, independent;
    const auto command = request(Mode::Lqr);
    TickResult initial{}, another{};
    for (int i = 0; i < 50; ++i) {
        initial = first.tick(feedback(i), command);
        another = independent.tick(feedback(i), command);
        if (i < 49)
            require(initial.status == Status::WaitingObservation && !initial.candidate.valid &&
                        !initial.fault_latched,
                    "initial public support confirmation");
    }
    require(initial.candidate.valid && initial.dispatch, "full board normal path after observation");
    require(another.candidate.hips == initial.candidate.hips &&
                another.candidate.wheels == initial.candidate.wheels,
            "independent model states");
    for (int i = 50; i < 80; ++i)
        require(first.tick(feedback(i), command).candidate.valid, "LQR consecutive iterations");
    first.reset();
    require(first.tick(feedback(0), command).candidate.hips == initial.candidate.hips,
            "LQR numerical reset deterministic");
    auto bad = feedback(1);
    bad.imu.quaternion = {};
    const auto result = first.tick(bad, command);
    require(!result.permit && !result.candidate.valid && result.dispatch, "invalid quaternion withdraws LQR");
}

void walk_and_jump_deployment() {
    ChassisConfig config;
    RlController rl(config);
    auto in = feedback(0);
    EstimatedFeedback estimated{};
    estimated.motor_valid = true;
    estimated.imu.gravity = {0, 0, -1};
    require(rl.sample(in, estimated), "initial RL observation");
    estimated.imu.gyro[0] = 8;
    require(rl.sample(in, estimated), "second RL observation");
    PolicyInput obs{};
    require(rl.build(request(Mode::Rl), obs) && obs.observation[0] == 8 * config.rl.gyro_scale,
            "gyro X uses current sample without lowpass");

    in.hip_velocity.fill(-200.0f);
    require(rl.sample(in, estimated), "RL saturation test feedback");
    std::array<float, action_size> action{};
    action.fill(8);
    const auto walk = rl.torque(action, PolicyProfile::Walk);
    const auto jump = rl.torque(action, PolicyProfile::Jump);
    require(walk.valid && jump.valid, "both deployed profiles produce finite torques");
    require(std::abs(walk.hips[0]) == ChassisConfig::hip_torque_limit &&
                std::abs(walk.wheels[0]) == config.rl.wheel_torque_limit,
            "exercise the original hip and wheel limits");
    constexpr float jump_scale = JumpPolicyConfig::output_scale;
    for (unsigned i = 0; i < jump.wheels.size(); ++i)
        require(jump.wheels[i] == jump_scale * walk.wheels[i] &&
                    std::abs(std::abs(jump.wheels[i]) - jump_scale * config.rl.wheel_torque_limit) < 1e-5f,
                "Jump scales the clipped wheel torque once");
    for (int sign : {-1, 1}) {
        in.hip_velocity.fill(float(-sign * 200));
        require(rl.sample(in, estimated), "signed saturation feedback");
        const auto limited = rl.torque(action, PolicyProfile::Jump);
        const auto frames = MotorOutput::encode(limited, config, PolicyProfile::Jump);
        for (unsigned i = 0; i < 4; ++i) {
            require(limited.hips[i] == sign * 40.f * jump_scale &&
                        std::abs(rl.pd_state().model_torque[i]) == 40.f,
                    "Jump scales the clipped hip torque once");
            const float decoded = float(dm_code(frames[i])) * 108.f / 4095.f - 54.f;
            require(decoded * sign * config.hip_output_sign[i] > 40.f * jump_scale - .03f &&
                        std::abs(decoded) <= 40.f * jump_scale,
                    "Jump MIT code within signed limit");
        }
    }
    const auto down = rl.torque(action, PolicyProfile::Down);
    require(down.hips == walk.hips && down.wheels == walk.wheels, "Down and Walk remain unscaled");
    in.hip_velocity.fill(0.f);
    in.wheel_velocity.fill(0.f);
    require(rl.sample(in, estimated), "Jump partial torque feedback");
    action = {.1f, -.2f, .3f, -.1f, .2f, -.4f};
    const auto walk_partial = rl.torque(action, PolicyProfile::Walk);
    const auto jump_partial = rl.torque(action, PolicyProfile::Jump);
    for (unsigned i = 0; i < jump_partial.hips.size(); ++i)
        require(jump_partial.hips[i] == jump_scale * walk_partial.hips[i],
                "Jump unsaturated hips scaled once");
    for (unsigned i = 0; i < jump_partial.wheels.size(); ++i)
        require(jump_partial.wheels[i] == jump_scale * walk_partial.wheels[i],
                "Jump unsaturated wheels scaled once");
    const auto step = rl.torque(action, PolicyProfile::Step);
    require(step.hips == walk_partial.hips && step.wheels == walk_partial.wheels,
            "Step must not inherit Jump scaling");
}

void rl_lifecycle() {
    ChassisControl core;
    const auto command = request(Mode::Rl);
    PolicyResult action{};
    TickResult tick{};
    for (int i = 0; i <= 10; ++i) {
        tick = core.tick(feedback(i), command);
        require(tick.candidate.valid && tick.dispatch == (i % 5 == 0), "RL warmup and 200Hz cadence");
        if (tick.policy_requested)
            action.input = tick.policy;
    }
    require(action.input.sequence == 1, "100Hz request after two zero-action warmup substeps");
    for (unsigned i = 0; i < observation_size; ++i)
        require(action.input.observation[i] ==
                    action.input.history[(history_frames - 1) * observation_size + i],
                "history newest frame");
    action.action = {0.1f, -0.2f, 0.3f, 0.4f, -0.5f, -0.6f};
    action.valid = true;
    require(core.accept_policy(action, feedback(11).now_ns), "valid policy result accepted");
    require(!core.accept_policy(action, feedback(11).now_ns), "duplicate policy result rejected");
    for (int i = 11; i <= 15; ++i)
        tick = core.tick(feedback(i), command);
    require(std::abs(tick.candidate.wheels[0] - 0.3f) < 1e-6f &&
                std::abs(tick.candidate.wheels[1] - 0.6f) < 1e-6f,
            "network wheel slots 2/5, velocity P and model signs");
    const auto held = tick.candidate;
    tick = core.tick(feedback(16), command);
    require(!tick.dispatch && tick.candidate.hips == held.hips, "non-PD tick retains candidate");
    auto bad = feedback(17);
    bad.motors_valid = false;
    tick = core.tick(bad, command);
    require(tick.dispatch && !tick.permit && !tick.candidate.valid, "withdrawal even on non-PD tick");
    require(!core.accept_policy(action, feedback(18).now_ns), "old generation action rejected");
    ChassisControl timeout;
    PolicyInput old{};
    for (int i = 0; i <= 100; ++i) {
        tick = timeout.tick(feedback(i), command);
        if (tick.policy_requested)
            old = tick.policy;
    }
    require(tick.status == Status::PolicyTimeout && tick.disable_requested && !tick.candidate.valid,
            "expired action withdraws");
    tick = timeout.tick(feedback(101), command);
    require(tick.enable_requested && !tick.permit, "policy timeout must automatically request enable");
    require(!timeout.accept_policy({old, {}, true}, feedback(102).now_ns), "stale action after timeout");
    for (int i = 102; i <= 112; ++i) {
        tick = timeout.tick(feedback(i), command);
        require(!tick.permit && !tick.candidate.valid, "no warmup torque during recovery");
    }
    require(tick.policy_requested && tick.policy.generation != old.generation, "new policy request");
    require(timeout.accept_policy({tick.policy, {.1f}, true}, feedback(113).now_ns), "fresh policy");
    for (int i = 113; i <= 117; ++i)
        tick = timeout.tick(feedback(i), command);
    require(tick.permit && tick.candidate.valid && tick.capture.applied_valid, "fresh policy restores RL");
}

void worker() {
    PolicyWorker thread([](const PolicyInput& input) {
        std::array<float, action_size> action{};
        action[0] = float(input.sequence);
        return action;
    });
    PolicyInput input{};
    input.sequence = 7;
    input.generation = 4;
    thread.submit(input);
    std::optional<PolicyResult> result;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!result && std::chrono::steady_clock::now() < deadline) {
        result = thread.take_result();
        std::this_thread::yield();
    }
    require(result && result->valid && result->action[0] == 7 && result->input.generation == 4,
            "complete cross-thread policy handoff");
}

void scheduled_loop() {
    struct Source : FeedbackProvider {
        unsigned count = 0;

        bool read(int64_t now, ControlInput& input) override {
            if (count++ == 10)
                return false;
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
        if (record.timing.valid) {
            const auto& t = record.timing;
            require(t.input_begin_ns <= t.input_end_ns && t.input_end_ns <= t.compute_begin_ns &&
                        t.compute_begin_ns <= t.compute_end_ns && t.compute_end_ns <= t.output_begin_ns &&
                        t.output_begin_ns <= t.output_end_ns && t.output_end_ns <= t.enqueue_begin_ns &&
                        t.enqueue_begin_ns <= t.enqueued_ns && t.enqueued_ns <= t.dequeued_ns,
                    "per-cycle input/control/output/log timestamps must preserve actual order");
        }
        require(record.log_sequence == records.load() + 1,
                "recorder did not preserve control record sequence");
        require(record.control.candidate.valid || record.control.status == Status::WaitingEnable ||
                    record.control.status == Status::WaitingObservation || record.control.disable_requested,
                "background log receives normal/enable-confirmation records");
        ++records;
    });
    Sender sender;
    ControlLoop loop;
    const auto stats = loop.run(source, sender, stop, nullptr, [&](const ControlRecord& record) {
        recorder.enqueue(record);
    });
    recorder.stop();
    require(stats.iterations == 10 && records == 11 && recorder.dropped() == 0 &&
                recorder.write_errors() == 0 && stats.exit_zero_accepted == 5 &&
                stats.exit_disable_accepted == 4,
            "scheduled control and asynchronous recorder drain");
    require(sender.sent.size() == 58 && dm_code(sender.sent[sender.sent.size() - 9]) == 2047 &&
                raw(sender.sent[sender.sent.size() - 5], 0) == 0 &&
                raw(sender.sent[sender.sent.size() - 5], 1) == 0 && sender.sent.back().data[7] == 0xfd,
            "source end submits six-motor zero and four DM disable requests");
}

// 与当前板端源码的精确数值对照见 board_parity_test.cpp。

}

int main() {
    try {
        kinematics();
        std::cout << "PASS reused kinematics, adapter mapping and virtual work\n";
        encoding();
        std::cout << "PASS torque encoding and transport lifecycle\n";
        lqr_lifecycle();
        std::cout << "PASS independent LQR instances and reset\n";
        rl_lifecycle();
        std::cout << "PASS RL observation/history/PD scheduling and withdrawal\n";
        walk_and_jump_deployment();
        worker();
        std::cout << "PASS asynchronous inference handoff\n";
        scheduled_loop();
        std::cout << "PASS scheduled loop and background recorder\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
