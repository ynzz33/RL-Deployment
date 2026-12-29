// 离线验证反馈失效、故障锁存和重新投入条件。
#include "runtime/control_loop.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace direct::control;

namespace {
constexpr int64_t start = 1000000000, deadline = 100000000;

void check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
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
           std::all_of(frame.data.begin(), frame.data.begin() + 7, [](uint8_t b) {
               return b == 0xff;
           });
}

void settle(ChassisControl& core) {
    for (unsigned i = 0; i < 60; ++i)
        core.tick(feedback(start - 60000000 + int64_t(i) * 1000000), request());
}

bool nonzero(const MotorFrame& frame) {
    if (special(frame, 0xfc) || special(frame, 0xfd))
        return false;
    if (frame.bus == BusRole::Hips)
        return (((unsigned(frame.data[6]) & 15) << 8) | frame.data[7]) != 2047;
    return std::any_of(frame.data.begin(), frame.data.end(), [](uint8_t b) {
        return b != 0;
    });
}

struct Sender : MotorSender {
    std::vector<MotorFrame> frames;
    int fail_at = -1, stop_at = -1;
    std::atomic<bool>* stop = nullptr;
    bool failed = false;
    Status rejected_status = Status::TransportFault;

    Status failure_status() const noexcept override {
        return rejected_status;
    }

    unsigned nonzero_after_fault = 0, nonzero_after_stop = 0, enable_after_stop = 0;

    bool send(const MotorFrame& frame) noexcept override {
        if (failed && nonzero(frame))
            ++nonzero_after_fault;
        if (stop && stop->load()) {
            if (nonzero(frame))
                ++nonzero_after_stop;
            if (special(frame, 0xfc))
                ++enable_after_stop;
        }
        const int index = int(frames.size());
        frames.push_back(frame);
        if (stop && index == stop_at)
            stop->store(true);
        if (index == fail_at) {
            failed = true;
            return false;
        }
        return true;
    }
};

void timeouts() {
    for (unsigned source = 0; source < 8; ++source) {
        ChassisControl core;
        settle(core);
        check(core.tick(feedback(start), request()).permit, "initial control entry");
        const int64_t limit = deadline;
        for (int64_t age : {limit - 1, limit}) {
            auto in = feedback(start + age);
            if (source == 0)
                in.imu_received_ns = start;
            if (source == 1)
                in.remote_received_ns = start;
            if (source >= 2)
                in.motor_received_ns[source - 2] = start;
            check(core.tick(in, request()).permit, "confirmed deadline inclusive boundary");
        }
        auto in = feedback(start + limit + 1);
        if (source == 0)
            in.imu_received_ns = start;
        if (source == 1)
            in.remote_received_ns = start;
        if (source >= 2)
            in.motor_received_ns[source - 2] = start;
        const auto result = core.tick(in, request());
        const Status expected = source == 0   ? Status::ImuTimeout
                                : source == 1 ? Status::RemoteTimeout
                                : source < 6  ? Status::DmTimeout
                                              : Status::DjiTimeout;
        check(result.status == expected && result.fault_latched && !result.permit &&
                  !result.candidate.valid && result.disable_requested,
              "over-deadline source withdraws even if online flag stayed true");
        check(!core.tick(feedback(start + limit + 2), request()).permit, "fresh data alone cannot rearm");
        const auto ready_at = start + 2 * deadline + 2;
        auto released = ControlRequest{};
        released.confirmed_stop = true;
        auto down = feedback(ready_at);
        down.remote_s1 = 2;
        const auto stopped = core.tick(down, released);
        check(!stopped.permit && !stopped.enable_requested && stopped.status == Status::Idle,
              "current DOWN request must stay disabled after communication recovers");
    }
}

void lqr_rearm_after_loss() {
    constexpr int64_t ms = 1000000;
    for (auto reason : {Status::RemoteTimeout, Status::TransportFault}) {
        ChassisControl core;
        settle(core);
        check(core.tick(feedback(start), request()).permit, "failed to enter LQR");
        core.notify_output_failure(reason);
        core.reset();
        for (int k = 1; k <= 310; ++k) {
            auto f = feedback(start + k * ms);
            f.remote_s1 = k < 180 ? 3 : 2;
            auto r = k < 150 ? request() : k < 175 ? request(Mode::Rl) : ControlRequest{};
            auto t = core.tick(f, r);
            check(t.fault_latched && !t.permit && !t.enable_requested && !t.candidate.valid,
                  "held switch, unconfirmed DOWN, or empty command bypassed fault");
        }
        auto off = ControlRequest{};
        off.confirmed_stop = true;
        auto f = feedback(start + 311 * ms);
        f.remote_s1 = 2;
        auto t = core.tick(f, off);
        check(!t.permit && !t.enable_requested && !t.fault_latched, "DOWN cannot launch motion");
        f = feedback(start + 312 * ms);
        f.remote_s1 = 3;
        f.hips_enabled = false;
        t = core.tick(f, request());
        check(t.enable_requested && !t.permit, "new LQR request must confirm hips");
    }
}

void dm_lifecycle() {
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    auto in = feedback(start);
    in.hips_enabled = in.motors_valid = false;
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = -1;
    auto off = request(Mode::Idle);
    off.operator_enabled = false;
    check(core.tick(in, off).status == Status::Idle, "DM standby has no unconditional feedback deadline");
    in = feedback(start + 1000000);
    in.hips_enabled = in.motors_valid = false;
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = -1;
    auto result = core.tick(in, request());
    check(result.status == Status::WaitingEnable && result.enable_requested && !result.permit,
          "explicit enable-confirmation phase");
    const auto enable = output.apply(result, sender);
    check(enable.enable_attempts == 4 && enable.enable_accepted == 4, "one enable request per hip");
    for (const auto& frame : sender.frames)
        check(special(frame, 0xfc), "arming sends state requests, never torque");
    for (int64_t time : {start + 300000000, start + 900000000}) {
        in = feedback(time);
        in.hips_enabled = in.motors_valid = false;
        for (unsigned i = 0; i < 4; ++i)
            in.motor_received_ns[i] = -1;
        result = core.tick(in, request());
        check(result.status == Status::WaitingEnable && !result.fault_latched && result.enable_requested,
              "missing DM confirmation retries enable without torque");
    }
    in = feedback(start + 901000000);
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = start;
    check(!core.tick(in, request()).permit, "old pre-request enabled cache cannot confirm arming");
    const int64_t entry = start + 902000000;
    check(core.tick(feedback(entry), request()).status == Status::WaitingObservation,
          "new enabled feedback starts public observer confirmation");
    for (unsigned i = 1; i <= 60; ++i)
        core.tick(feedback(entry + int64_t(i) * 1000000), request());
    const int64_t active = entry + 60000000;
    for (unsigned i = 1; i < 100; ++i) {
        auto sample = feedback(active + int64_t(i) * 1000000);
        for (unsigned j = 0; j < 4; ++j)
            sample.motor_received_ns[j] = active;
        core.tick(sample, request());
    }
    const int64_t hip_limit = 100000000;
    in = feedback(active + hip_limit);
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = active;
    check(core.tick(in, request()).permit, "DM deadline starts only after control entry");
    in = feedback(active + hip_limit + 1);
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = active;
    check(core.tick(in, request()).status == Status::DmTimeout, "active DM no-response deadline");
}

void fault_rearm() {
    ChassisControl core;
    settle(core);
    check(core.tick(feedback(start), request()).permit, "fault test entry");
    auto bad = feedback(start + 1000000);
    bad.motors_valid = false;
    check(core.tick(bad, request()).fault_latched, "invalid feedback latches");
    core.reset();
    auto cached = feedback(start + 2000000);
    cached.remote_received_ns = start;
    check(!core.tick(cached, request()).enable_requested, "stale RC cannot acknowledge a fault");
    auto rearmed = core.tick(feedback(start + 5000000), request());
    check(!rearmed.fault_latched && rearmed.enable_requested && !rearmed.permit,
          "healthy inputs automatically restart DM confirmation without release");
    for (unsigned i = 1; i <= 60 && !rearmed.permit; ++i)
        rearmed = core.tick(feedback(start + 6000000 + int64_t(i) * 1000000), request());
    check(rearmed.permit, "rearmed control waits for renewed public observation before output");
    core.notify_transport_fault();
    check(!core.tick(feedback(start + 70000000), request()).permit, "transport fault needs fresh samples");
}

void rl_terminal_recovery() {
    ChassisControl core;
    TickResult result{};
    int64_t now = start;
    for (int64_t i = 0; i <= core.config().rl.terminal_timeout_ns / 1000000; ++i, now += 1000000) {
        auto in = feedback(now);
        in.imu.quaternion = {0, 1, 0, 0};
        result = core.tick(in, request(Mode::Rl));
        if (result.policy_requested)
            check(core.accept_policy({result.policy, {}, true}, now),
                  "keep inference current during terminal test");
    }
    check(result.status == Status::RlFailed && result.fault_latched,
          "real configured RL terminal condition latches");
    auto bad = feedback(now);
    bad.motors_valid = false;
    core.tick(bad, request(Mode::Rl));
    core.reset();
    result = core.tick(feedback(now + 1000000), request(Mode::Rl));
    check(!result.permit && !result.candidate.valid, "reset cannot bypass confirmation");
    result = core.tick(feedback(now + 2000000), request(Mode::Rl));
    check(!result.fault_latched && !result.permit, "automatic RL restart must await fresh inference");
}

void recover_current_rc_mode() {
    constexpr int64_t ms = 1000000;
    for (const auto reason : {Status::CalculationFailed, Status::PolicyTimeout, Status::EnableLost,
                              Status::MotorFault, Status::RlFailed, Status::PolicyUnavailable}) {
        SafetySupervisor safety;
        safety.trip(reason, start);
        check(safety.decision().withdraw, "fault must withdraw first");
        auto sample = feedback(start + ms);
        sample.hip_fault_confirmed = true;
        check(!safety.evaluate(sample, request(Mode::Rl), true).enable_requested,
              "current drive error blocks recovery");
        sample = feedback(start + 2*ms);
        auto state = safety.evaluate(sample, request(Mode::Compensation), true);
        check(state.enable_requested && !state.permit, "same-stick recovery needs fresh DM reply");
        state = safety.evaluate(feedback(start + 3*ms), request(Mode::Compensation), true);
        check(state.permit && !state.fault_latched, "no left-down to clear recovered fault");
        safety.trip(reason, start + 4*ms);
        safety.decision();
        state = safety.evaluate(feedback(start + 5*ms), ControlRequest{}, true);
        check(!state.permit && !state.enable_requested && !state.fault_latched,
              "disabled RC remains off");
    }
}

void retry_after_missing_rf() {
    constexpr int64_t ms = 1000000;
    ChassisControl core;
    settle(core);
    check(core.tick(feedback(start), request()).permit, "initial entry");
    auto failed = feedback(start + 101*ms);
    failed.motor_received_ns[2] = start;
    check(core.tick(failed, request()).status == Status::DmTimeout, "RF stopped");
    auto waiting = [&](int t) {
        auto sample = feedback(start + t*ms);
        sample.hips_enabled = sample.motors_valid = false;
        sample.motor_received_ns[2] = -1;
        return core.tick(sample, request());
    };
    for (int due = 111; due <= 451; due += 20) {
        check(!waiting(due - 1).enable_requested, "no early enable");
        auto retry = waiting(due);
        check(retry.enable_requested && !retry.permit && !retry.candidate.valid, "DM backoff retry");
    }
    auto late = feedback(start + 452*ms);
    late.motor_received_ns[2] = start + 450*ms;
    check(!core.tick(late, request()).permit, "pre-retry response rejected");
    TickResult tick;
    for (int i = 453; i <= 520; ++i)
        tick = core.tick(feedback(start + i*ms), request());
    check(tick.permit && tick.candidate.valid, "RF recovery without left-down");
    core.notify_stop();
    check(!core.tick(feedback(start + 600*ms), request()).enable_requested, "no retry after stop");
}

void transport_and_stop() {
    TickResult tick{};
    tick.dispatch = tick.permit = tick.candidate.valid = true;
    tick.candidate.hips.fill(1);
    tick.candidate.wheels.fill(0.4f);
    for (int failure = 0; failure < 5; ++failure) {
        MotorOutput output;
        Sender sender;
        sender.fail_at = failure;
        const auto record = output.apply(tick, sender);
        check(record.fault_latched && sender.nonzero_after_fault == 0 && record.zero_attempts == 5 &&
                  record.disable_attempts == 4,
              "first rejected frame ends all remaining nonzero submissions");
        for (int i = failure + 1; i < 5; ++i)
            check(!record.attempted[i], "unsent candidate frames marked unattempted");
    }
    std::atomic<bool> stop{false};
    Sender sender;
    sender.stop = &stop;
    sender.stop_at = 0;
    MotorOutput output;
    auto result = output.apply(tick, sender, &stop);
    check(result.interrupted && sender.nonzero_after_stop == 0 && result.zero_attempts == 5 &&
              result.disable_attempts == 4,
          "stop during submission preempts remaining frames");
    for (int failure = 0; failure < 4; ++failure) {
        MotorOutput enabling_output;
        Sender rejected;
        rejected.fail_at = failure;
        TickResult arming{};
        arming.enable_requested = true;
        const auto record = enabling_output.apply(arming, rejected);
        check(record.enable_attempts == unsigned(failure + 1) && record.fault_latched &&
                  record.zero_attempts == 5 && record.disable_attempts == 4,
              "failed enable submission aborts all later enables and withdraws");
    }
    MotorOutput withdrawing;
    Sender zero_failure;
    zero_failure.fail_at = 0;
    TickResult disabled{};
    disabled.disable_requested = true;
    const auto failed_zero = withdrawing.apply(disabled, zero_failure);
    check(failed_zero.fault_latched && failed_zero.zero_accepted == 4 && failed_zero.disable_accepted == 4,
          "failed zero remains a fault while disable requests are still attempted");
    MotorOutput late_output;
    Sender expired;
    expired.fail_at = 0;
    expired.rejected_status = Status::ImuTimeout;
    const auto late = late_output.apply(tick, expired);
    check(late.fault_status == Status::ImuTimeout && late.fault_latched && expired.nonzero_after_fault == 0,
          "send-boundary deadline rejection preserves the real source fault");
    ChassisControl late_core;
    late_core.tick(feedback(start), request());
    late_core.notify_output_failure(late.fault_status);
    check(late_core.tick(feedback(start + 1000000), request()).status == Status::ImuTimeout,
          "new input does not automatically clear a final-send deadline fault");
    stop = false;
    Sender enabling;
    enabling.stop = &stop;
    enabling.stop_at = 0;
    TickResult arm{};
    arm.enable_requested = true;
    result = output.apply(arm, enabling, &stop);
    check(result.interrupted && result.enable_attempts == 1 && enabling.enable_after_stop == 0 &&
              result.disable_attempts == 4,
          "stop during arming preempts remaining enables");

    struct Source : FeedbackProvider {
        std::atomic<bool>& stop;

        explicit Source(std::atomic<bool>& flag) : stop(flag) {
        }

        bool read(int64_t now, ControlInput& input) override {
            input.feedback = feedback(now);
            input.request = request();
            stop = true;
            return true;
        }
    } source(stop);

    stop = false;
    Sender read_stop;
    ControlLoop loop;
    const auto stats = loop.run(source, read_stop, stop);
    check(stats.iterations == 0 && read_stop.frames.empty(),
          "stop during source read prevents the whole new dispatch");
}

void arming_exit_withdrawal() {
    struct Source : FeedbackProvider {
        bool first = true;

        bool read(int64_t now, ControlInput& input) override {
            if (!first)
                return false;
            first = false;
            input.feedback = feedback(now);
            input.feedback.hips_enabled = input.feedback.motors_valid = false;
            for (unsigned i = 0; i < 4; ++i)
                input.feedback.motor_received_ns[i] = -1;
            input.request = request();
            return true;
        }
    } source;

    std::atomic<bool> stop{false};
    Sender sender;
    ControlLoop loop;
    const auto stats = loop.run(source, sender, stop);
    check(sender.frames.size() == 13 && stats.exit_zero_attempts == 5 && stats.exit_disable_attempts == 4,
          "exit after enable-only submission still withdraws all outputs");
    for (unsigned i = 0; i < 4; ++i)
        check(special(sender.frames[i], 0xfc), "arming-only run initially sends four enables");
    for (unsigned i = 9; i < 13; ++i)
        check(special(sender.frames[i], 0xfd), "arming-only exit sends four disables");
}

void stale_enable_confirmation() {
    ChassisControl core;
    auto in = feedback(start);
    in.hips_enabled = in.motors_valid = false;
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = -1;
    check(core.tick(in, request()).enable_requested, "arming before delayed acknowledgement");
    in = feedback(start + deadline + 2000000);
    for (unsigned i = 0; i < 4; ++i)
        in.motor_received_ns[i] = start + 1000000;
    const auto result = core.tick(in, request());
    check(!result.permit && !result.candidate.valid && result.status == Status::WaitingEnable,
          "enabled report older than 100ms cannot activate DM or reset feedback age");
}

void prearm_after_feedback_expiry() {
    constexpr int64_t ms = 1000000;
    ChassisControl core;
    auto prearm = request();
    prearm.operator_enabled = prearm.output_permitted = false;
    prearm.prearm_only = true;
    auto in = feedback(start);
    in.hips_enabled = in.motors_valid = false;
    check(core.tick(in, prearm).enable_requested, "standalone DM enable requested");

    const auto confirmed = start + ms;
    check(core.tick(feedback(confirmed), prearm).status == Status::ArmedNoTorque,
          "standalone DM enable confirmed");

    const auto expiry = confirmed + deadline + 1;
    in = feedback(expiry);
    std::fill_n(in.motor_received_ns.begin(), 4, confirmed);
    auto result = core.tick(in, prearm);
    check(result.status == Status::WaitingEnable && !result.permit && !result.fault_latched &&
              result.enable_requested,
          "stale prearm confirmation retries without torque");

    const auto engage = expiry + ms;
    in = feedback(engage);
    std::fill_n(in.motor_received_ns.begin(), 4, confirmed);
    result = core.tick(in, request());
    check(result.enable_requested && !result.permit, "engage requires a fresh enable after prearm expiry");

    in = feedback(engage + deadline + 1);
    in.remote_received_ns = engage;
    result = core.tick(in, prearm);
    check(result.status == Status::RemoteTimeout && result.fault_latched &&
              result.disable_requested && !result.permit,
          "RC expiry while awaiting enable withdraws immediately");
    result = core.tick(feedback(in.now_ns + ms), prearm);
    check(result.fault_latched && !result.enable_requested && !result.permit,
          "returning RC frames alone cannot restore standalone enable");
}

void premature_rearm() {
    for (unsigned cause = 0; cause < 3; ++cause) {
        ChassisControl core;
        settle(core);
        check(core.tick(feedback(start), request()).permit, "premature rearm initial entry");
        auto bad = feedback(start + 1000000);
        bad.imu_valid = false;
        check(core.tick(bad, request()).fault_latched, "IMU fault latched");
        auto off = request();
        off.operator_enabled = false;
        core.tick(feedback(start + 2000000), off);
        bad = feedback(start + 3000000);
        auto premature = request();
        if (cause == 0)
            bad.imu_valid = false;
        if (cause == 1)
            premature.output_permitted = false;
        if (cause == 2)
            premature.leg_length = -1;
        check(!core.tick(bad, premature).permit, "engage while fault persists must fail");
        const auto recovered = core.tick(feedback(start + 4000000), request());
        check(!recovered.permit && recovered.fault_latched,
              "healthy data after a premature off/on must not automatically rearm");
        auto recovered_tick = recovered;
        for (int i = 5; i <= 206 && !recovered_tick.enable_requested; ++i)
            recovered_tick = core.tick(feedback(start + int64_t(i) * 1000000), request());
        check(recovered_tick.enable_requested && !recovered_tick.permit,
              "stable communication starts a new arming cycle without a release");
    }
}
}

int main() {
    try {
        timeouts();
        lqr_rearm_after_loss();
        std::cout << "PASS global 100ms feedback deadlines and DM retry\n";
        dm_lifecycle();
        std::cout << "PASS standby, enable confirmation and active-only DM watchdog\n";
        fault_rearm();
        retry_after_missing_rf();
        recover_current_rc_mode();
        std::cout << "PASS automatic rearm with fresh feedback\n";
        rl_terminal_recovery();
        std::cout << "PASS RL terminal recovery waits for healthy input\n";
        transport_and_stop();
        std::cout << "PASS partial submission and stop preemption\n";
        arming_exit_withdrawal();
        std::cout << "PASS withdrawal after enable-only startup\n";
        stale_enable_confirmation();
        std::cout << "PASS stale enable acknowledgement rejection\n";
        prearm_after_feedback_expiry();
        premature_rearm();
        std::cout << "PASS communication stability and fresh enable barriers\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
