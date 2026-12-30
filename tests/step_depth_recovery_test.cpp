#include "control/rl/exp02_live.hpp"
#include "step_scenario.hpp"
#include <stdexcept>

using namespace direct::control;
namespace x = direct::control::exp02;

static void check(bool ok) {
    if (!ok)
        throw std::logic_error("Step recovery regression");
}

struct Probe {
    int calls = 0;
    x::Result run(const x::Obs& obs, const x::Depth& depth, const x::State& state) {
        ++calls;
        check(obs[19] == state[0]);
        x::Result r{};
        r.state[0] = r.action[0] = state[0] + 1;
        r.action[1] = depth[0];
        r.state[x::history_valid] = 1;
        return r;
    }
};

static void controller_recovery(bool prolonged) {
    ChassisConfig cfg;
    cfg.rl.step_model_available = true;
    cfg.rl.aa_v20_direct = true;
    ChassisControl core(cfg);
    auto req = step_test::request();
    req.step_selected = true;
    auto legacy = [](const PolicyInput&) { return x::Action{}; };
    Probe engine;
    x::Live<decltype(legacy), Probe> live(legacy, engine, 50000000);
    PolicyResult result{};
    bool pending = false;
    for (int ms = 0; ms <= 161; ++ms) {
        auto f = step_test::sample(ms);
        f.remote_s1 = f.remote_s2 = 1;
        if (pending) {
            check(core.accept_policy(result, f.now_ns) == result.valid);
            pending = false;
        }
        const auto tick = core.tick(f, req);
        if (prolonged && ms == 161) {
            check(tick.fault_latched && !tick.permit && tick.status == Status::PolicyTimeout);
            return;
        }
        check(!tick.fault_latched);
        if (ms >= 61 && (prolonged || ms < 81))
            check(tick.status == Status::WaitingPolicy && !tick.permit && !tick.candidate.valid);
        if (!prolonged && ms == 85)
            check(tick.permit && tick.candidate.valid && tick.capture.applied_valid &&
                  tick.capture.applied.input.requested_ns == step_test::sample(80).now_ns);
        if (!tick.policy_requested)
            continue;
        result = {};
        result.input = tick.policy;
        check(result.input.profile == PolicyProfile::Step);
        x::Packet p{};
        const bool outage = ms >= 60 && (prolonged || ms < 80);
        p.capture_ns = p.arrival_ns = ms < 80 || prolonged ? step_test::sample(5).now_ns : f.now_ns - 1000000;
        p.number = ms < 80 || prolonged ? 1 : ms;
        try {
            result.action = live.infer(tick.policy, [&] { return p; }, [&] { return f.now_ns; });
            result.valid = true;
        } catch (const std::runtime_error&) {
            check(outage);
        }
        check(result.valid != outage);
        pending = true;
    }
}

static void two_levels() {
    ChassisConfig cfg;
    cfg.rl.step_vision_max_age_ns = 100000000;
    cfg.rl.step_confirm_frames = 1;
    StepHandoff handoff;
    auto walk = [](const PolicyInput& p) {
        check(p.observation[19] == .75f && p.history.front() == .25f && p.history.back() == .5f);
        return x::Action{};
    };
    Probe engine;
    x::Live<decltype(walk), Probe> live(walk, engine, cfg.rl.step_vision_max_age_ns);
    x::Packet frame{};
    frame.depth.fill(.2f);
    for (int y : {14,15})
        for (int col = 14; col < 24; ++col)
            frame.depth[y*48+col] = (1.45f-.25f)/2.25f;
    PolicyResult last{};
    // 始终保持双上档，先二级，再一级。
    for (int i = 0; i <= 63; ++i) {
        TickResult t{};
        t.now_ns = step_test::sample(i*10).now_ns;
        t.command = step_test::request();
        t.command.step_standby = true;
        t.process.air_valid = true;
        const int phase = i >= 35 ? (i-25)%3 : i%3;
        const float swing = phase == 2 ? 2.f : .5f;
        last.action = {swing,swing,0,-swing,-swing,0};
        const bool settling = (i >= 7 && i <= 32) || i >= 38;
        t.process.support_force.fill(settling ? 70.f : phase == 2 ? 10.f : phase == 0 ? 40.f : 70.f);
        handoff.select_visual(t,cfg,&last,true,step_test::sample(i*10));
        handoff.apply(t);
        const bool step = (i >= 1 && i < 32) || (i >= 35 && i < 63);
        check(t.command.step_selected == step && t.step_completed == (i == 32 || i == 63));
        if (i && i <= 32)
            check(t.step_levels == 2 && t.step_recoveries == unsigned(i >= 4) + unsigned(i >= 7));
        if (i == 33 || i == 34)
            check(t.command.step_standby && t.step_levels == 0 && t.step_recoveries == 0);
        if (i >= 35)
            check(t.step_levels == 1 && t.step_recoveries == unsigned(i >= 38));
        if (!step)
            check(t.command.leg_length == cfg.walk_leg_max());
        auto& in = last.input;
        in.observation[19] = .75f;
        in.history.front() = .25f;
        in.history.back() = .5f;
        in.mask_step_depth = t.step_zero_hold;
        in.profile = walk_step_profile(t.command);
        in.step_standby = t.command.step_standby;
        in.step_prepare_ns = step_test::sample(0).now_ns;
        in.requested_ns = t.now_ns;
        ++in.sequence;
        frame.number = i+1;
        frame.arrival_ns = frame.capture_ns = t.now_ns-1000000;
        const auto action = live.infer(in,[&]{ return frame; },[&]{ return t.now_ns; });
        if (step)
            check(action[0] == (i < 32 ? i : i-34) && action[1] == (settling ? 0.f : .2f));
        last.valid = true;
        if (i == 34)
            frame.depth.fill(.2f);
        last.step_depth = inspect_step_depth(frame.depth,i+1,i == 33 ? t.now_ns-1 : t.now_ns+1,aa_step_rule);
    }
}

int main() {
    two_levels();
    controller_recovery(false);
    controller_recovery(true);
    auto legacy = [](const PolicyInput&) { return x::Action{}; };
    Probe engine;
    x::Live<decltype(legacy), Probe> live(legacy, engine, 50000000);
    PolicyInput in{};
    in.profile = PolicyProfile::Step;
    in.generation = 1;
    in.step_prepare_ns = 1500000000;
    x::Packet frame{};
    bool missing = false;
    auto call = [&](int64_t us, int64_t duration_us = 500) {
        ++in.sequence;
        in.requested_ns = us * 1000;
        int64_t clock = in.requested_ns + 780000;
        return live.infer(in, [&] {
            if (missing)
                throw std::runtime_error("missing camera packet");
            return frame;
        }, [&] {
            const auto now = clock;
            clock += duration_us * 1000;
            return now;
        });
    };
    auto reject = [&](int64_t us, int64_t duration_us = 500) {
        try {
            call(us, duration_us);
        } catch (const std::runtime_error&) {
            return;
        }
        throw std::logic_error("accepted bad Step result");
    };

    // v55 第 2 段到达时刻，采集提前量假设 9 ms。第 4377 帧缺失。
    frame.number = 4376;
    frame.arrival_ns = 1691840000;
    frame.capture_ns = frame.arrival_ns - 9000000;
    frame.depth.fill(.25f);
    check(call(1730000)[0] == 1);
    reject(1740000);
    reject(1750000);
    check(engine.calls == 1);
    frame.number = 4378;
    frame.arrival_ns = 1758540000;
    frame.capture_ns = frame.arrival_ns - 9000000;
    frame.depth.fill(.75f);
    auto recovered = call(1760000);
    check(recovered[0] == 2 && recovered[1] == .75f);
    reject(1770000, 10000);
    check(call(1780000)[0] == 3);
    missing = true;
    reject(1790000);
    missing = false;
    for (int i = 0; i < 12; ++i)
        reject(1800000 + i * 10000);
    check(engine.calls == 4);
    in.profile = PolicyProfile::Walk;
    call(1920000);
    in.profile = PolicyProfile::Step;
    in.step_prepare_ns = 1920000000;
    reject(1930000);
    frame.number = 4384;
    frame.arrival_ns = frame.capture_ns = 1938000000;
    frame.depth.fill(0);
    check(call(1940000)[0] == 1);
}
