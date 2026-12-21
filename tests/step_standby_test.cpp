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
        rc.channels[1] = pushing && i >= 50 && i < 155 ? 660 : 0;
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
        if (up)
            check(tick.command.velocity == (rc.channels[1] ? 1.4f : 0.f), "stick continuity");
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

int main() try {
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
