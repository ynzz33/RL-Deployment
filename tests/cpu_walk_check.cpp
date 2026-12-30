#include "step_scenario.hpp"
#include "control/rl/tensorrt_policy.hpp"
#include "control/rl/policy_router.hpp"
#include "runtime/motor_output.hpp"
#include "control/math.hpp"
#include "runtime/policy_worker.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>

using namespace step_test;
using Clock = std::chrono::steady_clock;

template<class T>
static float difference(const T& actual, const T& expected) {
    check(finite(actual) && finite(expected), "nonfinite output");
    float error = 0;
    for (size_t i = 0; i < actual.size(); ++i)
        error = std::max(error, std::abs(actual[i] - expected[i]));
    return error;
}

static void replay(TensorRtPolicy& walk, const char* filename) {
    std::ifstream data(filename, std::ios::binary);
    auto read = [&](auto& x) {
        data.read(reinterpret_cast<char*>(x.data()), sizeof(x));
        check(bool(data), "bad vector");
    };
    PolicyInput p{};
    WalkMemory prior{}, expected{}, recurrent{};
    std::array<float, action_size> action{};
    std::vector<double> times;
    float single = 0, sequential = 0;
    for (int i = -256; i < 10400; ++i) {
        read(p.observation);
        if (i < 0)
            read(prior);
        else if (i % 1040 == 0)
            prior = recurrent = {};
        read(action);
        read(expected);
        p.walk_memory = prior;
        single = std::max(single, difference(walk.run(p), action));
        single = std::max(single, difference(walk.walk_output(), expected));
        if (i >= 0) {
            p.walk_memory = recurrent;
            const auto begin = Clock::now();
            const auto actual = walk.run(p);
            recurrent = walk.walk_output();
            times.push_back(std::chrono::duration<double, std::micro>(Clock::now() - begin).count());
            sequential = std::max({sequential, difference(actual, action), difference(recurrent, expected)});
            prior = expected;
        }
    }
    std::sort(times.begin(), times.end());
    std::cout << "256 + 10400 max_abs single=" << single << " recurrent=" << sequential
              << " inference_us p95=" << times[9880] << " max=" << times.back() << std::endl;
    check(data.peek() == EOF && single <= 1e-4f && sequential <= 1e-4f, "reference mismatch");
}

static void invalid_result() {
    ChassisConfig cfg;
    cfg.rl.recurrent_walk = true;
    for (int fault = 0; fault < 4; ++fault) {
        ChassisControl core(cfg);
        TickResult tick{};
        for (int i = 0; i <= 10; ++i)
            tick = core.tick(sample(i), request());
        check(tick.policy_requested && tick.policy.walk_memory, "missing first request");
        PolicyResult result{tick.policy, {}, true};
        if (fault != 0)
            result.walk_next.emplace();
        if (fault == 1)
            result.walk_next->back() = std::numeric_limits<float>::quiet_NaN();
        if (fault == 2)
            result.action[0] = std::numeric_limits<float>::infinity();
        const auto now = sample(fault == 3 ? 20 : 11);
        check(!core.accept_policy(result, now.now_ns), "bad result accepted");
        const auto rejected = core.tick(now, request());
        check(rejected.fault_latched && !rejected.permit && !rejected.policy_requested, "invalid memory reused");
    }
}

static void roll_filter(WalkNotch mode) {
    ChassisConfig cfg;
    cfg.rl.recurrent_walk = cfg.rl.supermimic_jump = true;
    cfg.rl.walk_roll_notch = mode;
    cfg.rl.step_model_available = true;
    cfg.rl.step_vision_max_age_ns = 100000000;
    ChassisControl core(cfg);
    RollNotch reference;
    std::array<RollNotch, 4> hip_filters{};
    constexpr std::array<unsigned, 4> hip_channels{13, 14, 16, 17};
    PolicyResult reply{};
    double input_energy = 0, filtered_energy = 0;
    for (int i = 0; i <= 5500; ++i) {
        auto frame = sample(i);
        frame.imu.gyro_deg_s = {11.f, 90.f * std::sin(2 * pi * 9.5f * i * .001f), 7.f};
        for (unsigned h = 0; h < 4; ++h)
            frame.hip_velocity[h] = (1.f + h) * std::sin(2 * pi * 9.5f * i * .001f + h);
        frame.wheel_velocity = {frame.hip_velocity[1], frame.hip_velocity[2]};
        auto cmd = request();
        cmd.step_standby = i >= 5000 && i < 5200;
        cmd.jump_policy_standby = i >= 5200 && i < 5400;
        cmd.step_walk_switch = !cmd.step_standby && !cmd.jump_policy_standby;
        if (reply.valid) {
            check(core.accept_policy(reply, frame.now_ns), "notch result rejected");
            reply = {};
        }
        const auto t = core.tick(frame, cmd);
        check(!t.fault_latched, "notch fixture fault");
        if (!t.policy_requested)
            continue;
        const auto& p = t.policy;
        const float raw = p.history[history_size - observation_size];
        check(std::abs(raw + frame.imu.gyro_deg_s[1] * (pi / 180) * .25f) < 1.e-6f, "wrong roll axis");
        if (!cmd.step_walk_switch) {
            reference.reset();
            hip_filters = {};
        }
        auto expected_obs = p.observation;
        std::copy_n(p.history.end() - observation_size, observation_size, expected_obs.begin());
        for (unsigned h = 0; h < 4; ++h) {
            const float speed = frame.hip_velocity[h] * cfg.rl.signs[h];
            auto& value = expected_obs[hip_channels[h]];
            check(core.rl_pd().velocity[h] == speed && value == speed * cfg.rl.joint_velocity_scale,
                  "hip PD or raw history changed");
            if (cmd.step_walk_switch && mode == WalkNotch::GyroAndHips)
                value = hip_filters[h].step(value);
        }
        const bool active = cmd.step_walk_switch && mode != WalkNotch::Off;
        const float expected = active ? reference.step(raw) : raw;
        expected_obs[0] = expected;
        check(difference(p.observation, expected_obs) < 1.e-6f, "wrong filter channel or standby bypass");
        check(std::abs(p.observation[0] - expected) < 1.e-6f, "wrong route, rate or state reset");
        if (i >= 2000 && i < 5000) {
            input_energy += raw * raw;
            filtered_energy += p.observation[0] * p.observation[0];
        }
        reply.input = p;
        reply.valid = true;
        reply.walk_next.emplace();
    }
    const double gain = std::sqrt(filtered_energy / input_energy);
    check(std::abs(gain - (mode == WalkNotch::Off ? 1. : 0.)) < .001, "unexpected notch depth");
    for (float hz : {1.f, 20.f}) {
        reference.reset();
        double in = 0, out = 0;
        for (int i = 0; i < 600; ++i) {
            const float x = std::sin(2 * pi * hz * i * .01f);
            const float y = reference.step(x);
            if (i >= 200) {
                in += x * x;
                out += y * y;
            }
        }
        check(std::abs(std::sqrt(out / in) - 1.) < .01, "unexpected off-band response");
    }
    std::cout << "manual roll mode=" << int(mode) << " 9.5 Hz gain=" << gain
              << " hip channels, PD, other inputs and standby bypass PASS\n";
}

static void controls(TensorRtPolicy& walk) {
    ChassisConfig cfg;
    cfg.rl.recurrent_walk = cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
    cfg.rl.step_vision_max_age_ns = 100000000;
    PolicyWorker worker([&](const PolicyInput& p) { return walk.run(p); }, {},
                        [&] { return walk.walk_output(); });
    for (int level : {-1, 0, 1}) {
        LiveInput input(cfg);
        ChassisControl core(cfg);
        Dr16Sample rc{};
        rc.s1 = 1;
        rc.s2 = 3;
        for (int i = -600; i < 0; i += 10) {
            rc.wheel = i >= -450 && i < -350 ? level * 660 : 0;
            check(input.remote(rc, sample(i).now_ns), "bad RC seed");
        }
        WalkMemory expected{};
        for (int i = 0; i <= 50; ++i) {
            const int stick = i <= 10 ? 660 : i <= 20 ? -660 : i <= 30 ? 330 : 10;
            rc.channels[1] = rc.channels[2] = stick;
            auto f = sample(i);
            check(input.remote(rc, f.now_ns), "bad RC frame");
            auto cmd = input.request(f.now_ns, true, true);
            const auto t = core.tick(f, cmd);
            check(t.permit && !t.fault_latched, "unexpected fault");
            if (!t.policy_requested)
                continue;
            auto& p = t.policy;
            const float h = level < 0 ? .26f : level > 0 ? .35f : .30f;
            const float axis = stick == 10 ? 0.f : float(stick) / 660.f;
            check(p.profile == PolicyProfile::Walk && p.walk_memory == expected, "stale memory");
            check(std::abs(p.observation[8] / 5.f - h) < 1e-6f &&
                  std::abs(t.command.leg_length - (h - MACHINE_RL_LEG_TO_HEIGHT)) < 1e-6f, "CH5 height");
            check(p.observation[6] == 5.f * axis && p.observation[7] == -.375f * axis, "Walk sticks");
            worker.submit(p);
            std::optional<PolicyResult> reply;
            const auto deadline = Clock::now() + std::chrono::seconds(1);
            while (!(reply = worker.take_result()) && Clock::now() < deadline)
                std::this_thread::yield();
            check(reply && reply->valid && reply->walk_next, "worker output");
            auto stale = *reply;
            --stale.input.generation;
            check(!core.accept_policy(stale, f.now_ns), "stale generation");
            check(core.accept_policy(*reply, f.now_ns + 100000), "valid result rejected");
            check(!core.accept_policy(*reply, f.now_ns + 200000), "duplicate result");
            expected = *reply->walk_next;
        }
        check(!input.request(sample(200).now_ns, true, true).operator_enabled, "RC timeout");
    }
}

static void internal_jump(TensorRtPolicy& walk, TensorRtPolicy* mixed = nullptr) {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.supermimic_jump = true;
    cfg.rl.recurrent_walk = !mixed;
    cfg.rl.walk8300 = mixed != nullptr;
    cfg.rl.walk_roll_notch = WalkNotch::GyroAndHips;
    cfg.rl.step_vision_max_age_ns = 100000000;
    PolicyRouter route{mixed ? *mixed : walk, mixed ? &walk : nullptr, nullptr};
    // 真实遥控映射与策略/PD 交接，不接电机发送器。夹具保持承重且不在旧蓄力低位。
    for (bool cancel : {false, true}) {
        LiveInput input(cfg);
        ChassisControl core(cfg);
        PolicyResult reply{};
        Dr16Sample rc{};
        rc.s1 = 1;
        rc.s2 = 2;
        rc.channels[3] = 660;
        for (int i = -300; i < 0; i += 10)
            check(input.remote(rc, sample(i).now_ns), "jump standby seed");
        int pulses = 0, count = 0, pd_count = 0;
        for (int i = 0; i <= 3200; ++i) {
            auto f = sample(i);
            rc.s2 = cancel && i >= 400 ? 3 : 2;
            rc.channels[3] = (i < 100 || i >= 200) ? 660 : 0;
            f.remote_s1 = rc.s1;
            f.remote_s2 = rc.s2;
            for (unsigned h : {0u, 2u}) {
                const auto leg = solve_leg(f.hip_position[h]+pi, f.hip_position[h+1], 0, 0,
                                           cfg.upper_length, cfg.lower_length);
                check(leg.valid, "jump support geometry");
                const auto tau = leg.torques(65.f, 0.f);
                f.hip_torque[h] = tau[0];
                f.hip_torque[h+1] = tau[1];
            }
            check(input.remote(rc, f.now_ns), "jump RC");
            const auto cmd = input.request(f.now_ns, true, true);
            check(cmd.jump_policy_standby == (!cancel || i < 500) && !cmd.spin, "right-down selection");
            if (reply.valid) {
                check(core.accept_policy(reply, f.now_ns), "jump acceptance");
                reply = {};
            }
            const auto t = core.tick(f, cmd);
            check(t.permit && !t.fault_latched && t.candidate.valid, "jump fault");
            check(t.command.leg_length == cmd.leg_length, "legacy crouch still active");
            if (t.capture.pd_tick && t.capture.applied_valid) {
                const auto& applied = t.capture.applied;
                const bool active = applied.walk_next && (*applied.walk_next)[131] > 0;
                check((t.policy_profile == PolicyProfile::SuperMimicJump) == active, "PD phase mismatch");
                const float scale = active ? .5f : 1.f;
                pd_count += active;
                for (unsigned j = 0; j < 6; ++j) {
                    const auto actual = j < 4 ? t.candidate.hips[j] : t.candidate.wheels[j-4];
                    check(std::abs(std::abs(actual) - scale * std::abs(t.capture.torque_clipped[j])) < 1.e-5f,
                          "wrong torque scale");
                    if (active)
                        check(std::abs(actual) <= (j < 4 ? 20.f : 1.95f), "jump torque over half limit");
                }
                if (active) {
                    const auto frames = MotorOutput::encode(t.candidate,cfg,t.policy_profile);
                    for (unsigned h = 0; h < 4; ++h) {
                        const auto& d = frames[h].data;
                        const int code = ((d[6]&15)<<8) | d[7];
                        check(std::abs(code*108.f/4095.f - 54.f) <= 20.f, "MIT output over 20 Nm");
                    }
                }
            }
            if (!t.policy_requested)
                continue;
            const auto& p = t.policy;
            const bool active = i >= 200 && i < (cancel ? 500 : 2820);
            check(bool(p.walk_memory) == (!mixed || active) &&
                  p.profile == (active ? PolicyProfile::SuperMimicJump : PolicyProfile::Walk),
                  "jump profile timeline");
            check((p.observation[8] > 2.25f) == (i == 200), "unexpected jump pulse");
            pulses += p.observation[8] > 2.25f;
            count += active;
            reply.input = p;
            reply.action = route(p);
            if (p.walk_memory)
                reply.walk_next = walk.walk_output();
            reply.valid = true;
            check(!reply.walk_next || (*reply.walk_next)[131] == (active ? (i-200)/10+1 : 0), "ONNX jump phase");
        }
        check(pulses == 1 && count == (cancel ? 30 : 262) && pd_count == 2*count, "trigger or PD count");
        std::cout << "SM4500 jump scale " << JumpPolicyConfig::output_scale << " pulses=" << pulses << " active=" << count
                  << " PD=" << pd_count << " cancel=" << cancel << " PASS\n";
    }
    SuperMimicJump gate;
    auto cmd = request();
    cmd.jump_policy_standby = true;
    PolicyInput p{};
    p.walk_memory.emplace();
    check(gate.prepare(p,cmd,true,true), "arm");
    cmd.jump = true;
    check(gate.prepare(p,cmd,true,false) && p.profile == PolicyProfile::Walk, "unloaded trigger");
    check(gate.prepare(p,cmd,true,true) && p.profile == PolicyProfile::Walk, "delayed trigger");
    (*p.walk_memory)[131] = 140.f;
    check(gate.prepare(p,cmd,true,false) && p.profile == PolicyProfile::Walk &&
          (*p.walk_memory)[131] == 0.f, "unloaded push");
    (*p.walk_memory)[131] = 100.f;
    check(!gate.prepare(p,cmd,false,false), "invalid support");
    check(!SuperMimicJump::valid_phase(p,*p.walk_memory), "unexpected phase accepted");
}

int main(int argc, char** argv) try {
    check(argc == 4 || argc == 6, "expected model sha vectors [walk8300 sha]");
    TensorRtPolicy walk(argv[1], argv[2]);
    check(walk.recurrent_walk(), "wrong contract");
    replay(walk, argv[3]);
    for (auto mode : {WalkNotch::Off, WalkNotch::Gyro, WalkNotch::GyroAndHips})
        roll_filter(mode);
    controls(walk);
    internal_jump(walk);
    if (argc == 6) {
        TensorRtPolicy mixed(argv[4], argv[5]);
        internal_jump(walk, &mixed);
        std::cout << "Walk 8300 -> SM4500 jump -> Walk 8300 PASS\n";
    }
    invalid_result();
    std::cout << "SM4500 controls and memory PASS, no device outputs\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
