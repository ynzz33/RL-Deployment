#include "runtime/control_loop.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace direct::control;
namespace {
constexpr int64_t start = 1000000000, deadline = 200000000;
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
FeedbackFrame feedback(int64_t now) {
    FeedbackFrame in{};
    in.now_ns = in.imu_received_ns = in.remote_received_ns = now;
    in.motor_received_ns.fill(now);
    in.hip_position = {-0.4f, 0.4f, -0.4f, 0.4f};
    in.imu.quaternion = {1, 0, 0, 0};
    in.imu.acc_g = {0, 0, 1};
    in.motors_valid = in.hips_enabled = in.imu_valid = in.remote_valid = true;
    return in;
}
ControlRequest request(Mode mode = Mode::Lqr) {
    ControlRequest command{};
    command.mode = mode;
    command.operator_enabled = command.output_permitted = command.normal_balance = true;
    return command;
}
bool special(const MotorFrame& frame, uint8_t code) {
    return frame.bus == BusRole::Hips && frame.data[7] == code &&
        std::all_of(frame.data.begin(), frame.data.begin() + 7, [](uint8_t b) { return b == 0xff; });
}
bool nonzero(const MotorFrame& frame) {
    if (special(frame, 0xfc) || special(frame, 0xfd)) return false;
    if (frame.bus == BusRole::Hips) return (((unsigned(frame.data[6]) & 15) << 8) | frame.data[7]) != 2047;
    return std::any_of(frame.data.begin(), frame.data.end(), [](uint8_t b) { return b != 0; });
}
struct Sender : MotorSender {
    std::vector<MotorFrame> frames;
    int fail_at = -1, stop_at = -1;
    std::atomic<bool>* stop = nullptr;
    bool failed = false;
    unsigned nonzero_after_fault = 0, nonzero_after_stop = 0, enable_after_stop = 0;
    bool send(const MotorFrame& frame) noexcept override {
        if (failed && nonzero(frame)) ++nonzero_after_fault;
        if (stop && stop->load()) {
            if (nonzero(frame)) ++nonzero_after_stop;
            if (special(frame, 0xfc)) ++enable_after_stop;
        }
        const int index = int(frames.size());
        frames.push_back(frame);
        if (stop && index == stop_at) stop->store(true);
        if (index == fail_at) { failed = true; return false; }
        return true;
    }
};
void timeouts() {
    for (unsigned source = 0; source < 4; ++source) {
        ChassisControl core;
        check(core.tick(feedback(start), request()).permit, "initial control entry");
        for (int64_t age : {deadline - 1, deadline}) {
            auto in = feedback(start + age);
            if (source == 0) in.imu_received_ns = start;
            if (source == 1) in.remote_received_ns = start;
            if (source == 2) in.motor_received_ns[0] = start;
            if (source == 3) in.motor_received_ns[4] = start;
            check(core.tick(in, request()).permit, "confirmed deadline inclusive boundary");
        }
        auto in = feedback(start + deadline + 1);
        if (source == 0) in.imu_received_ns = start;
        if (source == 1) in.remote_received_ns = start;
        if (source == 2) in.motor_received_ns[0] = start;
        if (source == 3) in.motor_received_ns[4] = start;
        const auto result = core.tick(in, request());
        const Status expected[] = {Status::ImuTimeout, Status::RemoteTimeout, Status::DmTimeout, Status::DjiTimeout};
        check(result.status == expected[source] && result.fault_latched && !result.permit &&
              !result.candidate.valid && result.disable_requested, "over-deadline source withdraws even if online flag stayed true");
        check(!core.tick(feedback(start + deadline + 2), request()).permit, "fresh data alone cannot rearm");
    }
}
void dm_lifecycle() {
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    auto in = feedback(start);
    in.hips_enabled = in.motors_valid = false;
    for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = -1;
    auto off = request(Mode::Idle);
    off.operator_enabled = false;
    check(core.tick(in, off).status == Status::Idle, "DM standby has no unconditional feedback deadline");
    in = feedback(start + 1000000);
    in.hips_enabled = in.motors_valid = false;
    for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = -1;
    auto result = core.tick(in, request());
    check(result.status == Status::WaitingEnable && result.enable_requested && !result.permit, "explicit enable-confirmation phase");
    const auto enable = output.apply(result, sender);
    check(enable.enable_attempts == 4 && enable.enable_accepted == 4, "one enable request per hip");
    for (const auto& frame : sender.frames) check(special(frame, 0xfc), "arming sends state requests, never torque");
    for (int64_t time : {start + 300000000, start + 900000000}) {
        in = feedback(time);
        in.hips_enabled = in.motors_valid = false;
        for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = -1;
        result = core.tick(in, request());
        check(result.status == Status::WaitingEnable && !result.fault_latched && !result.enable_requested,
              "waiting for DM confirmation does not run active-control watchdog or auto-retry enable");
    }
    in = feedback(start + 901000000);
    for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = start;
    check(!core.tick(in, request()).permit, "old pre-request enabled cache cannot confirm arming");
    const int64_t active = start + 902000000;
    check(core.tick(feedback(active), request()).permit, "new enabled feedback activates control");
    in = feedback(active + deadline);
    for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = active;
    check(core.tick(in, request()).permit, "DM deadline starts only after control entry");
    in = feedback(active + deadline + 1);
    for (unsigned i = 0; i < 4; ++i) in.motor_received_ns[i] = active;
    check(core.tick(in, request()).status == Status::DmTimeout, "active DM no-response deadline");
}
void fault_rearm() {
    ChassisControl core;
    check(core.tick(feedback(start), request()).permit, "fault test entry");
    auto bad = feedback(start + 1000000);
    bad.motors_valid = false;
    check(core.tick(bad, request()).fault_latched, "invalid feedback latches");
    core.reset();
    check(!core.tick(feedback(start + 2000000), request()).permit, "numerical reset cannot acknowledge a fault");
    auto off = request(); off.operator_enabled = false;
    auto cached = feedback(start + 2500000);
    cached.remote_received_ns = start;
    core.tick(cached, off);
    check(!core.tick(feedback(start + 2700000), request()).permit,
          "cached pre-fault RC packet cannot acknowledge a fault");
    auto stale = feedback(start + 3000000); stale.remote_valid = false;
    core.tick(stale, off);
    check(!core.tick(feedback(start + 4000000), request()).permit, "offline RC appearing disabled is not operator acknowledgement");
    core.tick(feedback(start + 5000000), off);
    auto unchanged_packet = feedback(start + 5500000);
    unchanged_packet.remote_received_ns = start + 5000000;
    check(!core.tick(unchanged_packet, request()).permit, "same RC packet cannot represent off and new on");
    check(core.tick(feedback(start + 6000000), request()).permit, "fresh RC off/on and healthy inputs rearm explicitly");
    core.notify_transport_fault();
    check(!core.tick(feedback(start + 7000000), request()).permit, "transport fault cannot auto-recover");
}
void rl_terminal_latch() {
    ChassisControl core;
    TickResult result{};
    int64_t now = start;
    for (unsigned i = 0; i < core.config().rl.terminal_ticks; ++i, now += 1000000) {
        auto in = feedback(now); in.imu.quaternion = {0, 1, 0, 0};
        result = core.tick(in, request(Mode::Rl));
        if (result.policy_requested) check(core.accept_policy({result.policy, {}, true}, now), "keep inference current during terminal test");
    }
    check(result.status == Status::RlFailed && result.fault_latched, "real configured RL terminal condition latches");
    auto bad = feedback(now); bad.motors_valid = false;
    core.tick(bad, request(Mode::Rl));
    core.reset();
    result = core.tick(feedback(now + 1000000), request(Mode::Rl));
    check(result.status == Status::RlFailed && !result.candidate.valid, "bad sample and reset cannot bypass RL terminal latch");
}
void transport_and_stop() {
    TickResult tick{};
    tick.dispatch = tick.permit = tick.candidate.valid = true;
    tick.candidate.hips.fill(1); tick.candidate.wheels.fill(0.4f);
    for (int failure = 0; failure < 5; ++failure) {
        MotorOutput output;
        Sender sender; sender.fail_at = failure;
        const auto record = output.apply(tick, sender);
        check(record.fault_latched && sender.nonzero_after_fault == 0 && record.zero_attempts == 5 &&
              record.disable_attempts == 4, "first rejected frame ends all remaining nonzero submissions");
        for (int i = failure + 1; i < 5; ++i) check(!record.attempted[i], "unsent candidate frames marked unattempted");
    }
    std::atomic<bool> stop{false};
    Sender sender; sender.stop = &stop; sender.stop_at = 0;
    MotorOutput output;
    auto result = output.apply(tick, sender, &stop);
    check(result.interrupted && sender.nonzero_after_stop == 0 && result.zero_attempts == 5 &&
          result.disable_attempts == 4, "stop during submission preempts remaining frames");
    for (int failure = 0; failure < 4; ++failure) {
        MotorOutput enabling_output;
        Sender rejected; rejected.fail_at = failure;
        TickResult arming{}; arming.enable_requested = true;
        const auto record = enabling_output.apply(arming, rejected);
        check(record.enable_attempts == unsigned(failure + 1) && record.fault_latched &&
              record.zero_attempts == 5 && record.disable_attempts == 4,
              "failed enable submission aborts all later enables and withdraws");
    }
    MotorOutput withdrawing;
    Sender zero_failure; zero_failure.fail_at = 0;
    TickResult disabled{}; disabled.disable_requested = true;
    const auto failed_zero = withdrawing.apply(disabled, zero_failure);
    check(failed_zero.fault_latched && failed_zero.zero_accepted == 4 && failed_zero.disable_accepted == 4,
          "failed zero remains a fault while disable requests are still attempted");
    stop = false;
    Sender enabling; enabling.stop = &stop; enabling.stop_at = 0;
    TickResult arm{}; arm.enable_requested = true;
    result = output.apply(arm, enabling, &stop);
    check(result.interrupted && result.enable_attempts == 1 && enabling.enable_after_stop == 0 &&
          result.disable_attempts == 4, "stop during arming preempts remaining enables");
    struct Source : FeedbackProvider {
        std::atomic<bool>& stop;
        explicit Source(std::atomic<bool>& flag) : stop(flag) {}
        bool read(int64_t now, ControlInput& input) override {
            input.feedback = feedback(now); input.request = request(); stop = true; return true;
        }
    } source(stop);
    stop = false;
    Sender read_stop;
    ControlLoop loop;
    const auto stats = loop.run(source, read_stop, stop);
    check(stats.iterations == 0 && read_stop.frames.empty(), "stop during source read prevents the whole new dispatch");
}
}
int main() {
    try {
        timeouts(); std::cout << "PASS per-source 200ms boundaries and stale flags\n";
        dm_lifecycle(); std::cout << "PASS standby, enable confirmation and active-only DM watchdog\n";
        fault_rearm(); std::cout << "PASS explicit RC rearm and preserved faults\n";
        rl_terminal_latch(); std::cout << "PASS RL terminal latch cannot be bypassed\n";
        transport_and_stop(); std::cout << "PASS partial submission and stop preemption\n";
    } catch (const std::exception& error) { std::cerr << "FAIL " << error.what() << '\n'; return 1; }
}
