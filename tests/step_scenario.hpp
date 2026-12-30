#pragma once
#include "runtime/chassis_control.hpp"
#include "runtime/live_input.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>

namespace step_test {
using namespace direct;
using namespace direct::control;
inline void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}
inline FeedbackFrame sample(int i) {
    FeedbackFrame f{};
    f.now_ns = 1000000000LL + int64_t(i)*1000000;
    f.hip_position = {-.4f,.4f,-.4f,.4f};
    f.motor_received_ns.fill(f.now_ns);
    f.remote_received_ns = f.imu_received_ns = f.now_ns;
    f.remote_valid = f.imu_valid = f.motors_valid = f.hips_enabled = true;
    f.imu.quaternion = {1,0,0,0};
    f.imu.acc_g = {0,0,1};
    return f;
}
inline ControlRequest request() {
    ControlRequest r{};
    r.mode = Mode::Rl;
    r.operator_enabled = r.output_permitted = r.normal_balance = true;
    r.leg_length = .22f;
    return r;
}

// 三模型同时加载时，检查切档、回切和新推杆沿，使用正常反馈路径，不接发送器。
template<class Infer> void exercise_combined(Infer infer, std::function<WalkMemory()> recurrent = {}) {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
    cfg.rl.recurrent_walk = bool(recurrent);
    LiveInput input(cfg);
    ChassisControl core(cfg);
    PolicyResult response{};
    unsigned jump_pd = 0;
    Dr16Sample idle_walk{};
    idle_walk.s1 = 1;
    idle_walk.s2 = 3;
    check(input.remote(idle_walk, sample(-200).now_ns) && input.remote(idle_walk, sample(-100).now_ns),
          "seed confirmed Walk");
    idle_walk.s2 = 1;
    check(input.remote(idle_walk, sample(-90).now_ns), "start Step confirmation");
    for (int i = 0; i <= 900; ++i) {
        auto f = sample(i);
        Dr16Sample rc{};
        rc.s1 = 1;
        // 先右上进 Step，随后直接拨到右下并保持前推，回切结束后松杆再推。
        rc.s2 = i < 20 ? 1 : i < 660 ? 2 : i < 780 ? 3 : 1;
        const int confirmed = i < 10 ? 3 : i < 120 ? 1 : i < 760 ? 2 : i < 880 ? 3 : 1;
        rc.channels[3] = i >= 50 && (i < 660 || (i >= 680 && i < 690)) ? 330 : 0;
        rc.wheel = 660;
        // 680 ms 首次下蹲，690 ms 只左腿到位且左杆已回中，700 ms 双腿到位。
        if (i >= 690) {
            f.hip_position[0] = -.04f;
            f.hip_position[1] = .04f;
        }
        if (i >= 700) {
            f.hip_position[2] = -.04f;
            f.hip_position[3] = .04f;
        }
        // 低姿态下零反馈力矩不能代表受载站立，用同一正解的雅可比施加轴向支撑。
        if (i >= 680) {
            for (unsigned h : {0u, 2u}) {
                const auto leg = solve_leg(f.hip_position[h]+pi, f.hip_position[h+1], 0, 0,
                                           cfg.upper_length, cfg.lower_length);
                check(leg.valid, "invalid crouch fixture");
                const auto tau = leg.torques(45.f, 0.f);
                f.hip_torque[h] = tau[0];
                f.hip_torque[h+1] = tau[1];
            }
        }
        check(input.remote(rc, f.now_ns), "combined RC input");
        f.remote_s1 = rc.s1;
        f.remote_s2 = rc.s2;
        const auto req = input.request(f.now_ns, true, true);
        check(!req.spin && req.yaw_rate == 0 && req.step_selected == (confirmed == 1) &&
              req.step_walk_switch == (confirmed == 3) && req.jump_policy_standby == (confirmed == 2) &&
              req.jump == (confirmed == 2 && rc.channels[3] >= 330), "combined selector conflict");
        if (response.valid) {
            check(core.accept_policy(response, f.now_ns), "combined policy result");
            response.valid = false;
        }
        const auto tick = core.tick(f, req);
        check(tick.permit && !tick.fault_latched && tick.candidate.valid, "combined unexpected withdrawal");
        if (tick.leg_length_reset)
            input.reset_leg_length(*tick.leg_length_reset);
        if (i >= 120 && i <= 620)
            check(tick.step_handback && !tick.command.jump, "jump during Step handback");
        const auto expected = [](int n) {
            if ((n >= 10 && n < 120) || n >= 880)
                return PolicyProfile::Step;
            return n >= 700 && n < 760 ? PolicyProfile::Jump : PolicyProfile::Walk;
        };
        if (tick.policy_requested) {
            if (tick.policy.profile != expected(i))
                throw std::runtime_error("combined profile mismatch at ms " + std::to_string(i) +
                    " lengths " + std::to_string(tick.process.measured_length[0]) + "/" +
                    std::to_string(tick.process.measured_length[1]) + " support " +
                    std::to_string(tick.process.support_force[0]) + "/" +
                    std::to_string(tick.process.support_force[1]) + " crouching " +
                    std::to_string(tick.command.jump_crouching));
            if (i == 680 || i == 690) {
                check(tick.command.jump_crouching &&
                      std::abs(tick.policy.observation[8]/5.f - .17648f) < 1.e-5f,
                      "Walk must command the low level before Jump");
                if (i == 690)
                    check(tick.process.measured_length[0] < .16f && tick.process.measured_length[1] > .16f,
                          "single side fixture");
            }
            if (i == 700)
                check(!tick.command.jump && !tick.command.jump_crouching &&
                      std::abs(tick.policy.observation[8]/5.f - .26f) < 1.e-5f,
                      "centered stick lost the pending jump or height");
            response.input = tick.policy;
            if (recurrent) {
                const bool is_walk = tick.policy.profile == PolicyProfile::Walk;
                check(tick.policy.walk_memory.has_value() == is_walk, "wrong memory routing");
                if (is_walk) {
                    const auto prev = response.walk_next.value_or(WalkMemory{});
                    check(*tick.policy.walk_memory == prev, "stale state at Walk handoff");
                }
            }
            response.action = infer(tick.policy);
            response.walk_next.reset();
            if (tick.policy.walk_memory)
                response.walk_next = recurrent();
            response.valid = true;
            check(std::all_of(response.action.begin(), response.action.end(),
                              [](float x) { return std::isfinite(x); }), "nonfinite combined action");
        }
        if (i >= 15 && tick.capture.pd_tick) {
            check(tick.capture.applied_valid && tick.policy_profile == expected(i - 5),
                  "combined PD adopted wrong profile");
            if (tick.policy_profile == PolicyProfile::Jump)
                ++jump_pd;
        }
    }
    check(jump_pd == 12, "missing combined Jump actions");
}

// 使用真实 RC 解码后的输入、策略请求和 PD 采用链路。未连接发送器。
template<class Infer> void exercise(Infer infer) {
    ChassisConfig cfg;
    cfg.rl.step_model_available = true;
    LiveInput input(cfg);
    ChassisControl core(cfg);
    PolicyResult response{};
    PolicyInput previous{};
    unsigned step = 0, walk = 0;
    Dr16Sample seed{};
    seed.s1 = 1;
    seed.s2 = 3;
    check(input.remote(seed,sample(-180).now_ns) && input.remote(seed,sample(-80).now_ns), "seed Walk");
    seed.s2 = 1;
    check(input.remote(seed,sample(-60).now_ns), "start Step switch hold");
    for (int i=0; i<=2970; ++i) {
        auto f = sample(i);
        Dr16Sample rc{};
        rc.s1 = 1;
        rc.s2 = i<340 ? 1 : 3;
        rc.channels[1] = i==40 ? 330 : i==50 ? 599 : i==60 ? 600 :
                         i==70 ? 165 : i==80 ? 495 : i==90 ? 10 : i==100 ? 11 :
                         i==160 ? -660 : i>=200 && i<550 ? 660 : 0;
        rc.channels[3] = i>=40 && i<440 ? 660 : 0;
        rc.channels[2] = i>=440 && i<550 ? 220 : 0;
        // 回切后实际拨动四次，逐档验证低、中、高、中和弹簧回中保持。
        rc.wheel = (i >= 1000 && i < 1100) || (i >= 2500 && i < 2600) ? -660 :
                   (i >= 1500 && i < 1600) || (i >= 2000 && i < 2100) ? 660 : 0;
        check(input.remote(rc,f.now_ns),"RC fixture");
        f.remote_s1 = rc.s1;
        f.remote_s2 = rc.s2;
        const auto req = input.request(f.now_ns,true,true);
        check(!req.jump && !req.jump_policy_standby && req.step_selected==(i>=40 && i<440),"RC mode collision");
        if (response.valid) {
            check(core.accept_policy(response,f.now_ns),"policy result rejected");
            response.valid=false;
        }
        auto tick=core.tick(f,req);
        check(tick.permit && !tick.fault_latched && tick.candidate.valid,"unexpected withdrawal");
        if (tick.leg_length_reset)
            input.reset_leg_length(*tick.leg_length_reset);
        if (i>=440)
            check(tick.command.velocity==0 && tick.command.yaw_rate==0,"stop at handback");
        check(tick.policy_requested==(i>=10 && i%10==0),"10 ms request schedule");
        if (tick.policy_requested) {
            const auto& p=tick.policy;
            const bool climbing=i>=40 && i<440;
            check(p.profile==(climbing ? PolicyProfile::Step : PolicyProfile::Walk),"wrong requested model");
            const float speed = climbing && rc.channels[1]>10 ? rc.channels[1]/660.f : 0.f;
            check(tick.command.velocity==speed && p.observation[6]==2.f*speed &&
                  p.observation[7]==0.f,"Step proportional command scale");
            const float walk_height = i >= 1012 && i < 1512 ? .17648f :
                                      i >= 2012 && i < 2512 ? .30f : .23824f;
            const float h = (i<40 || i>940) ? walk_height : i<440 ? .35f : .35f-.05f*(i-440)/500.f;
            check(std::abs(p.observation[8]/5.f-h)<1.e-5f,"model height or return ramp");
            check(std::equal(p.observation.begin(),p.observation.end(),p.history.end()-25),"latest history");
            if (i==10) {
                for (int k=0;k<5;++k)
                    check(std::equal(p.observation.begin(),p.observation.end(),p.history.begin()+25*k),"cold history");
            } else {
                check(p.generation==previous.generation && p.sequence==previous.sequence+1,"reset on switch");
                check(std::equal(previous.history.begin()+25,previous.history.end(),p.history.begin()),"history continuity");
                for (int j=0;j<6;++j)
                    check(p.observation[19+j]==std::clamp(response.action[j],-100.f,100.f),"lost previous action");
            }
            previous=p;
            response.input=p;
            response.action=infer(p);
            response.valid=true;
        }
        check(tick.capture.pd_tick==(i%5==0),"5 ms PD schedule");
        if (i>=15 && tick.capture.pd_tick) {
            const auto expected=i>=45 && i<445 ? PolicyProfile::Step : PolicyProfile::Walk;
            check(tick.capture.applied_valid && tick.capture.applied.input.profile==expected &&
                  tick.policy_profile==expected,"requested model confused with PD adoption");
            for (unsigned j=0;j<4;++j)
                check(tick.candidate.hips[j]==cfg.rl.signs[j]*tick.capture.torque_clipped[j] &&
                      std::abs(tick.candidate.hips[j])<=40.f,"wrong hip scaling");
            for (unsigned j=0;j<2;++j)
                check(tick.candidate.wheels[j]==cfg.rl.signs[j+4]*tick.capture.torque_clipped[j+4] &&
                      std::abs(tick.candidate.wheels[j])<=3.9f,"wrong wheel scaling");
            if (expected==PolicyProfile::Step) ++step;
            else ++walk;
        }
    }
    check(step==80 && walk==512,"missing PD samples");
}
}
