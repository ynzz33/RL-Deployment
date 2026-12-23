// 合成深度只验证状态机与张量交接，示例规则不用于实车。
#include "step_scenario.hpp"
#include "control/rl/exp02.hpp"
#include "runtime/policy_worker.hpp"
#include <chrono>
#include <iostream>
#include <sstream>

using namespace step_test;

static StepDepthRule example_rule() {
    std::istringstream in("10 8 38 20 0.8 1.2 100 2");
    return StepDepthRule::read(in);
}

static StepDepthSample sample_depth(int frame, int ms) {
    exp02::Depth d;
    d.fill(1.f / 3.f);
    return inspect_step_depth(d, frame, sample(ms).now_ns, example_rule());
}

static void vision_checks() {
    const auto rule = example_rule();
    auto first = sample_depth(10, 10);
    check(first.valid_pixels == 336 && first.hits == 336 && first.match, "ROI");
    exp02::Depth d{};
    check(!inspect_step_depth(d, 1, 1, rule).match, "zero depth");
    d.fill(1.f / 3.f);
    check(!inspect_step_depth(d, 1, 1, {}).match, "unconfigured trigger");
    d[0] = NAN;
    check(!inspect_step_depth(d, 1, 1, rule).match, "invalid depth");
    for (auto bad : {"", "0 0 49 27 .25 2.5 1 2", "0 0 1 1 .25 2.5 2 3",
                     "0 0 1 1 .25 2.5 1 0", "0 0 1 1 .25 2.5 1 2 extra"}) {
        std::istringstream in(bad);
        bool rejected = false;
        try {
            StepDepthRule::read(in);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "invalid ROI rule accepted");
    }
    StepVisionGate gate;
    gate.arm(sample(0).now_ns);
    auto hit = [&](int n, int at, int now) {
        return gate.update(sample_depth(n, at), sample(now).now_ns, 50000000, 2);
    };
    check(!hit(1, -5, 1) && !hit(2, 20, 10) && !hit(3, 10, 61), "bad time");
    check(!hit(4, 100, 110) && !hit(4, 100, 120) && !hit(4, 100, 130), "duplicate");
    check(!hit(6, 135, 140) && !hit(7, 220, 225), "gap not cleared");
    check(!gate.update({}, sample(230).now_ns, 50000000, 2), "missing");
    check(!hit(8, 250, 260) && hit(9, 283, 290), "two fresh frames");
}

static void worker_checks() {
    unsigned reads = 0;
    PolicyWorker worker([](const PolicyInput&) { return std::array<float, action_size>{.25f}; },
                        [&] {
                            if (++reads == 1)
                                throw std::runtime_error("no camera");
                            return sample_depth(10, 5);
                        });
    for (unsigned i = 0; i < 4; ++i) {
        PolicyInput input;
        input.step_standby = i != 0;
        input.profile = i == 3 ? PolicyProfile::Step : PolicyProfile::Walk;
        worker.submit(input);
        auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        std::optional<PolicyResult> r;
        while (!r && std::chrono::steady_clock::now() < end) {
            r = worker.take_result();
            std::this_thread::yield();
        }
        check(r && r->valid && r->action[0] == .25f && r->step_depth.match == (i == 2),
              "depth read damaged Walk or leaked into other profiles");
    }
    check(reads == 2, "unexpected depth read");
}

// 同一段双上档：Walk 高档待定，两张新图触发，Step 锁存，回中档退出。
static void scenario(bool calibrated, bool pushing) {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
    cfg.rl.step_vision_max_age_ns = 50000000;
    cfg.rl.step_confirm_frames = calibrated ? 2 : 0;
    auto bypass = request();
    bypass.step_selected = true;
    check(ChassisControl(cfg).tick(sample(0), bypass).status == Status::InvalidRequest,
          "direct Step selection bypassed visual standby");
    LiveInput input(cfg);
    ChassisControl core(cfg);
    Dr16Sample rc{};
    rc.s1 = 1;
    rc.s2 = 3;
    rc.wheel = -660;
    check(input.remote(rc, sample(-180).now_ns) && input.remote(rc, sample(-80).now_ns), "Walk seed");
    rc.s2 = 1;
    check(input.remote(rc, sample(-60).now_ns), "standby seed");
    PolicyResult result{};
    int triggers = 0;
    for (int i = 0; i <= 850; ++i) {
        auto f = sample(i);
        rc.channels[1] = i == 80 || i == 140 ? -330 : pushing && i >= 50 && i < 155 ? 660 : 0;
        rc.channels[2] = i >= 50 && i < 75 ? 200 : 0;
        rc.channels[3] = 660;
        rc.s2 = i < 110 ? 1 : 3;
        f.remote_s1 = rc.s1;
        f.remote_s2 = rc.s2;
        check(input.remote(rc, f.now_ns), "RC");
        const auto req = input.request(f.now_ns, true, true);
        const bool up = i >= 40 && i < 210;
        check(req.step_standby == up && !req.step_selected && !req.jump, "RC selection");
        if (result.valid) {
            check(core.accept_policy(result, f.now_ns), "policy adoption");
            result = {};
        }
        const auto tick = core.tick(f, req);
        const bool step = calibrated && up && i >= 100;
        const bool standby = up && !step;
        check(tick.command.step_standby == standby && tick.command.step_selected == step &&
              tick.step_switch_up == up && tick.permit, "standby vs active");
        if (standby) {
            check(tick.command.leg_length == cfg.walk_leg_max(), "high Walk");
            if (i == 60)
                check(tick.command.yaw_rate != 0, "standby steering");
        }
        if (up) {
            const float target = rc.channels[1] / 660.f;
            check(tick.command.velocity == (step ? std::max(0.f, target) : 1.4f * target), "profile speed");
        }
        if (tick.step_visual_trigger) {
            check(i == 100 && tick.step_confirmed_frames == 2 && tick.step_depth.frame == 101,
                  "visual trigger timing");
            ++triggers;
        }
        if (i == 210)
            check(tick.step_handback == calibrated, "spurious exit ramp");
        if (i == 105 || i == 215)
            check(tick.policy_profile == (i == 105 && calibrated ? PolicyProfile::Step : PolicyProfile::Walk),
                  "wrong policy adopted at PD");
        if (!tick.policy_requested)
            continue;
        const auto& p = tick.policy;
        check(p.step_standby == standby && p.profile == (step ? PolicyProfile::Step : PolicyProfile::Walk),
              "model selection");
        if (up)
            check(std::abs(p.observation[8] - (step ? 1.75f : 1.50f)) < 1e-5f, "height slot");
        result.input = p;
        result.valid = true;
        if (p.step_standby && i >= 60 && i < 110)
            result.step_depth = i < 90 ? sample_depth(100, 55) : sample_depth(101, 88);
    }
    check(triggers == int(calibrated), "trigger count");
}

static void automatic_return() {
    ChassisConfig cfg;
    cfg.rl.step_vision_max_age_ns = 100000000;
    cfg.rl.step_confirm_frames = aa_step_rule.frames;
    StepHandoff handoff;
    PolicyResult result{};
    result.valid = true;
    result.input.profile = PolicyProfile::Walk;
    result.input.step_standby = true;
    auto tick = [&](int ms, float swing, float force) {
        TickResult t{};
        t.now_ns = sample(ms).now_ns;
        t.command = request();
        t.command.step_standby = true;
        t.command.velocity = ms >= 300 ? 0.f : 1.5f;
        t.command.forward_stick = ms >= 300 ? 0.f : .5f;
        t.command.yaw_rate = ms >= 40 && ms < 300 ? .3f : 0.f;
        t.process.air_valid = true;
        t.process.support_force.fill(force);
        result.action = {swing,swing,0,-swing,-swing,0};
        handoff.select_visual(t, cfg, &result, true, sample(ms));
        handoff.apply(t);
        check(t.command.velocity == (ms >= 40 ? 0.f : ms == 0 ? .7f : .5f), "wrong speed source");
        check(t.command.yaw_rate == 0.f, "yaw during handoff");
        return t;
    };
    check(tick(0,0,80).command.leg_length == cfg.walk_leg_max(), "waiting height");
    exp02::Depth d{};
    d.fill(.2f);
    result.step_depth = inspect_step_depth(d, 1, sample(5).now_ns, aa_step_rule);
    check(tick(10,0,80).step_visual_trigger, "visual entry");
    result.input.profile = PolicyProfile::Step;
    result.input.step_standby = false;
    check(tick(20,2.4f,10).command.step_selected, "peak");
    check(tick(30,1.f,40).step_phase == 1, "initial loading");
    for (int ms = 40; ms < 290; ms += 10) {
        auto held = tick(ms,.4f,70);
        check(held.command.step_selected && held.step_zero_hold && !held.step_completed &&
              held.step_calm_ms == unsigned(ms-40), "Step waiting");
    }
    auto done = tick(290,.4f,70);
    check(done.step_return == StepReturn::Ready && done.step_wait_ms == 250, "ready timing");
    check(done.step_completed && !done.command.step_selected && !done.command.step_standby &&
          done.command.leg_length == cfg.walk_leg_max() && done.step_levels == 1 &&
          done.step_recoveries == 1 && !done.step_handback, "return to high Walk");
    result.input.profile = PolicyProfile::Walk;
    auto waiting = tick(300,0,80);
    check(!waiting.step_completed && waiting.command.step_standby && !waiting.step_levels &&
          !waiting.step_recoveries, "not scanning after completion");
    cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
    LiveInput upper(cfg), middle(cfg);
    Dr16Sample rc{};
    rc.s1 = 1;
    for (int i = 0; i < 2100; i += 10) {
        const auto now = sample(i+310).now_ns;
        rc.wheel = i < 700 ? -660 : i < 1400 ? 0 : 660;
        rc.channels[1] = (i/10 % 5 - 2) * 330;
        rc.channels[2] = i%20 ? -220 : 330;
        rc.s2 = 1;
        check(upper.remote(rc, now), "upper input");
        rc.s2 = 3;
        check(middle.remote(rc, now), "middle input");
        if (i < 100)
            continue;
        TickResult t{};
        t.now_ns = now;
        t.command = upper.request(now,true,true);
        const auto walk = middle.request(now,true,true);
        handoff.select_visual(t,cfg,&result,true,sample(i+310));
        handoff.apply(t);
        check(!t.step_completed && walk_step_profile(t.command) == PolicyProfile::Walk && t.command.step_standby &&
              !t.command.step_selected && !t.step_handback &&
              t.command.velocity == 1.4f * (rc.channels[1] / 660.f) && walk.velocity == 3.f * (rc.channels[1] / 660.f) &&
              t.command.yaw_rate == walk.yaw_rate &&
              t.command.leg_length == cfg.walk_leg_max() && t.command.step_model_height == 0.f,
              "completed Step Walk scaling, steering or height mismatch");
    }
}

static void held_stick_return() {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.aa_v20_direct = true;
    cfg.rl.step_vision_max_age_ns = 100000000;
    cfg.rl.step_confirm_frames = 1;
    ChassisControl core(cfg);
    PolicyResult result{};
    int returned = -1, wait = -1;
    bool resumed = false;
    for (int i=0; i<=650; ++i) {
        auto f = sample(i);
        f.remote_s1 = f.remote_s2 = 1;
        for (unsigned h : {0u,2u}) {
            const auto leg = solve_leg(f.hip_position[h]+pi, f.hip_position[h+1], 0, 0,
                                       cfg.upper_length, cfg.lower_length);
            const auto tau = leg.torques(i < 100 ? -60.f : 90.f, 0.f);
            f.hip_torque[h] = tau[0];
            f.hip_torque[h+1] = tau[1];
        }
        auto r = request();
        r.step_standby = true;
        r.forward_stick = i >= 550 && i < 570 ? 0.f : 1.f;
        r.velocity = 3.f * *r.forward_stick;
        if (result.valid) {
            check(core.accept_policy(result,f.now_ns),"policy accept");
            result = {};
        }
        const auto t = core.tick(f,r);
        if (t.step_completed)
            returned = i;
        if (!t.policy_requested)
            continue;
        const auto& p = t.policy;
        if (t.step_zero_hold) {
            if (wait < 0)
                wait = i;
            check(p.profile==PolicyProfile::Step && p.mask_step_depth && p.observation[6]==0 &&
                  p.observation[7]==0, "waiting Step not stopped");
        }
        if (returned >= 0) {
            check(p.profile==PolicyProfile::Walk, "walk missing");
            if (i < 570)
                check(p.observation[6]==0 && p.observation[7]==0, "stick leaked into Walk");
            else
                resumed = p.observation[6]==2.8f;
        }
        result.input = p;
        result.valid = true;
        if (i == 10)
            result.step_depth = sample_depth(1,5);
        if (p.profile==PolicyProfile::Step && i<80)
            result.action = {2.f,2.f,0,-2.f,-2.f,0};
    }
    check(wait>0 && returned-wait==250 && resumed, "missing zero Step, ready return or stick release");
}

static void settle_thresholds() {
    StepSettle wait;
    wait.begin = sample(0).now_ns;
    TickResult t{};
    t.process.air_valid = true;
    auto at = [&](int ms, float load, float pitch, float roll, float speed) {
        auto f = sample(ms);
        t.now_ns = f.now_ns;
        t.process.support_force = {70.f, load};
        f.imu.euler_deg = {roll, pitch, 0.f};
        f.wheel_velocity = {speed / ChassisCalibration::wheel_radius, -speed / ChassisCalibration::wheel_radius};
        return wait.update(t,f);
    };
    check(at(0,70,8,-8,.7f)==StepReturn::None, "early release");
    check(at(249,35,0,0,0)==StepReturn::None && !t.step_calm_ms, "strict support");
    check(at(250,70,0,0,0)==StepReturn::None && !t.step_calm_ms, "reset calm");
    check(at(499,70,0,0,.9f)==StepReturn::None && !t.step_calm_ms, "wheel signs cancelled");
    check(at(999,70,10,0,.9f)==StepReturn::None, "early fallback");
    check(at(1000,70,12.1f,0,.9f)==StepReturn::None, "pitch bypass");
    check(at(1010,70,12,0,1.1f)==StepReturn::None, "wheel bypass");
    check(at(1020,35,12,0,.9f)==StepReturn::None, "load bypass");
    check(at(1030,70,-12,15,.9f)==StepReturn::Fallback, "fallback rule");
}

int main() try {
    held_stick_return();
    settle_thresholds();
    automatic_return();
    vision_checks();
    worker_checks();
    scenario(false, true);
    scenario(true, true);
    scenario(true, false);
    std::cout << "PASS visual Step standby\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
