// 使用脚本反馈验证过程调度，不作为动力学或实机效果证据。
#include "runtime/chassis_control.hpp"
#include "runtime/live_input.hpp"
#include "control/portable_board/gas_spring.hpp"
#include "control/portable_board/gravity_comp.hpp"
#include "control/portable_board/jump_process.hpp"
#include "control/portable_board/fallen_process.hpp"
#include "control/portable_board/stair_process.hpp"
#include "control/portable_board/stair_detection.hpp"
#include <iostream>
#include <fstream>
#include <set>
#include <stdexcept>
using namespace direct::control;

namespace {
constexpr int64_t origin = 1000000000;

void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}

FeedbackFrame feedback(unsigned tick,
                       float length = 0.23f,
                       float angle = 0,
                       float pitch = 0,
                       float support = 100,
                       float length_rate = 0,
                       float angle_rate = 0,
                       bool inverted = false) {
    FeedbackFrame f;
    f.now_ns = f.imu_received_ns = f.remote_received_ns = origin + int64_t(tick) * 1000000;
    f.motor_received_ns.fill(f.now_ns);
    f.motors_valid = f.hips_enabled = f.imu_valid = f.remote_valid = true;
    // 同轴髋测试机构使用独立解析姿态；运行时仍使用原正解和雅可比。
    const float centre = pi / 2 - angle,
                spread = std::acos((length * length + 0.21f * 0.21f - 0.25f * 0.25f) / (2 * length * 0.21f));
    for (unsigned side = 0; side < 2; ++side) {
        const auto i = 2 * side;
        f.hip_position[i] = centre + spread - pi;
        f.hip_position[i + 1] = centre - spread;
        auto leg = solve_leg(f.hip_position[i] + pi, f.hip_position[i + 1], 0, 0, 0.21f, 0.25f);
        check(leg.valid, "analytic fixture pose invalid");
        const auto& j = leg.jacobian;
        const auto determinant = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        f.hip_velocity[i] = (j[1][1] * length_rate - j[0][1] * angle_rate) / determinant;
        f.hip_velocity[i + 1] = (-j[1][0] * length_rate + j[0][0] * angle_rate) / determinant;
        gravity_leg_result_t g{};
        Gravity_Comp_Compute(machine->compensation.gravity, length, angle - pitch, &g);
        const float axial =
            (support - 0.65f * 9.81f) / std::max(0.08f, std::cos(angle - pitch)) - Gas_Spring_Force(length);
        const auto tq = leg.torques(axial, g.torque);
        for (unsigned k = 0; k < 2; ++k)
            f.hip_torque[i + k] = std::clamp(tq[k], -40.0f, 40.0f);
    }
    f.imu.quaternion = {std::cos(pitch / 2), std::sin(pitch / 2), 0, 0};
    if (inverted)
        f.imu.quaternion = {0, 0, -1, 0};
    f.imu.euler_deg[1] = pitch * 180 / pi;
    f.imu.acc_g = {0, 0, 1};
    return f;
}

ControlRequest request() {
    ControlRequest r;
    r.mode = Mode::Lqr;
    r.operator_enabled = r.output_permitted = r.normal_balance = true;
    r.leg_length = 0.23f;
    return r;
}

void bounded(const TickResult& r) {
    if (r.candidate.valid) {
        for (auto x : r.candidate.hips)
            check(std::isfinite(x) && std::abs(x) <= 40, "hip bound");
        for (auto x : r.candidate.wheels)
            check(std::isfinite(x), "wheel finite");
    }
    check(!r.fault_latched, "unexpected safety fault during scripted process");
}

TickResult settle(ChassisControl& core, ControlRequest r, unsigned& tick, float length = 0.23f) {
    TickResult out;
    for (unsigned i = 0; i < 100; ++i)
        out = core.tick(feedback(tick++, length), r);
    check(out.permit && out.candidate.valid && out.process.route == BoardRoute::Normal,
          "normal observation/entry failed");
    return out;
}

void normal_and_safety() {
    ChassisControl core;
    auto r = request();
    unsigned tick = 0;
    auto first = core.tick(feedback(tick++), r);
    check(first.status == Status::WaitingObservation && !first.candidate.valid && !first.fault_latched,
          "public observation must precede normal output");
    settle(core, r, tick);
    auto stale = feedback(tick++);
    stale.motor_received_ns[3] -= 200000001;
    auto fault = core.tick(stale, r);
    check(fault.fault_latched && fault.disable_requested && !fault.candidate.valid,
          "fourth hip timeout does not withdraw");
    // 按现行恢复合同，失联轴未回报时禁止恢复；重新确认后才进入观测。
    bool retried = false;
    for (unsigned i = 0; i < 100; ++i) {
        auto missing = feedback(tick++);
        missing.motor_received_ns[3] = stale.motor_received_ns[3];
        missing.hips_enabled = missing.motors_valid = false;
        const auto wait = core.tick(missing, r);
        check(!wait.permit && !wait.candidate.valid, "output with a missing fourth hip");
        retried |= wait.enable_requested;
    }
    check(retried, "missing hip did not start re-confirmation");
    settle(core, r, tick);
}

// 用现有几何和估力模型生成 RL 反馈，策略按实际请求节拍返回零动作。
void drive_rl(ChassisControl& core, unsigned& tick, float length, float support = 100, unsigned ticks = 120) {
    auto r = request();
    r.mode = Mode::Rl;
    r.leg_length = length;
    TickResult out;
    for (unsigned i = 0; i < ticks; ++i) {
        out = core.tick(feedback(tick++, length, 0, 0, support), r);
        bounded(out);
        if (out.policy_requested)
            check(core.accept_policy({out.policy, {}, true}, out.now_ns), "RL handover policy rejected");
    }
    check(out.status == Status::Running && out.permit && out.candidate.valid, "RL fixture not running");
}

void rl_lqr_handover() {
    auto r = request();
    for (float length : {0.14f, 0.149f, 0.151f, 0.23f, 0.30f}) {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, length);
        r.leg_length = length;
        for (unsigned i = 0; i < 80; ++i) {
            const auto out = core.tick(feedback(tick++, length), r);
            bounded(out);
            check(out.process.route == BoardRoute::Normal && out.process.recovery_phase == FALLEN_PROCESS_IDLE &&
                      out.status == Status::Running && out.permit && out.dispatch && out.candidate.valid,
                  "supported RL -> LQR must balance immediately and remain normal");
        }
    }
    r.leg_length = 0.14f;
    {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.151f);
        const auto out = core.tick(feedback(tick++, 0.149f), r);
        check(out.process.route == BoardRoute::Normal && out.permit && out.candidate.valid,
              "new low contact candidate delayed supported handover");
    }
    for (bool inverted : {false, true}) {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.149f);
        const auto out = core.tick(feedback(tick++, 0.149f, inverted ? 0.f : 1.25f, 0, 100, 0, 0, inverted), r);
        check(out.process.route == (inverted ? BoardRoute::Inverted : BoardRoute::Fallen) &&
                  out.process.recovery_phase != FALLEN_PROCESS_IDLE,
              "RL handover suppressed abnormal or inverted recovery");
    }
    {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.23f, 0, 250);
        check(core.process_state().flight, "RL fixture failed to reach flight");
        const auto out = core.tick(feedback(tick++, 0.149f, 0, 0, 0), r);
        check(out.process.route == BoardRoute::Flight && out.candidate.valid &&
                  out.candidate.wheels[0] == 0 && out.candidate.wheels[1] == 0,
              "low geometry overrode confirmed flight");
    }
    {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.149f, 0, 250);
        const auto out = core.tick(feedback(tick++, 0.149f, 0, 0, 0), r);
        check(out.process.route == BoardRoute::Fallen, "unloaded low pose bypassed initial assessment");
    }
    {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.149f, 36);
        auto f = feedback(tick, 0.149f);
        const auto unloaded = feedback(tick, 0.149f, 0, 0, 0);
        f.hip_torque[0] = unloaded.hip_torque[0];
        f.hip_torque[1] = unloaded.hip_torque[1];
        const auto out = core.tick(f, r);
        const auto& force = out.process.support_force;
        const float threshold = core.config().air.force_on;
        check(force[0] < threshold && (force[0] + force[1]) * 0.5f > threshold &&
                  out.process.route == BoardRoute::Fallen,
              "high mean force masked a weak leg at handover");
    }
    {
        ChassisConfig cfg;
        cfg.air.time_on = 0.2f;
        ChassisControl core(cfg);
        unsigned tick = 0;
        drive_rl(core, tick, 0.149f);
        const auto out = core.tick(feedback(tick, 0.149f), r);
        check(out.process.route == BoardRoute::Fallen, "uninitialized AIR bypassed low contact detection");
    }
    {
        ChassisControl core;
        unsigned tick = 0;
        drive_rl(core, tick, 0.149f);
        auto fault = feedback(tick++, 0.149f);
        fault.transport_fault = true;
        const auto stopped = core.tick(fault, r);
        check(!stopped.permit && stopped.fault_latched && !stopped.candidate.valid,
              "handover ignored a transport failure on the switch tick");
    }
    // 首次投入、解除投入和通信故障恢复都不能继承 RL 正常出力资格。
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        ChassisControl core;
        unsigned tick = 0;
        if (scenario != 0) {
            drive_rl(core, tick, 0.149f);
            if (scenario == 1)
                check(!core.tick(feedback(tick++, 0.149f), {}).permit, "idle must withdraw");
            else
                core.notify_transport_fault();
        }
        TickResult out;
        for (unsigned i = 0; i < 500; ++i) {
            out = core.tick(feedback(tick++, 0.149f), r);
            if (out.permit && out.candidate.valid)
                break;
        }
        check(out.permit && out.candidate.valid && out.process.route == BoardRoute::Fallen,
              "cold entry or restart skipped low contact detection");
    }
}

// 原始起身与 14 态逐拍使用同一个输入。交接后让三档和行驶指令共用原来的状态机。
void normal14_test(const char* path) {
    std::ifstream file(path, std::ios::binary);
    lqr14::Bank bank(file);
    ChassisControl installed, now({}, bank);
    lqr14::Shadow reference(bank);
    auto request14 = request();
    float length = .119f, angle = -1.19f;
    int prepared = 0, driven = 0, allocated = 0, changed = 0;
    bool cross_to_legs = false, cross_to_balance = false;
    double previousSpeed = 0.;
    unsigned tick = 0;
    auto compare = [&](FeedbackFrame f) {
        auto baseline = installed.tick(f, request14);
        auto result = now.tick(f, request14);
        check(result.process.route == baseline.process.route && result.status == baseline.status &&
                  result.permit == baseline.permit && result.candidate.valid == baseline.candidate.valid &&
                  result.disable_requested == baseline.disable_requested &&
                  result.enable_requested == baseline.enable_requested &&
                  result.process.recovery_phase == baseline.process.recovery_phase,
              "original routing changed");
        if (result.candidate.valid && result.process.route == BoardRoute::Normal) {
            lqr14::Input in;
            check(now.read_shadow_input(f.now_ns,in),"missing NORMAL input");
            auto expected = reference.step(in);
            const auto independent = expected;
            const auto solution = lqr14::allocateD2(in, bank.wheelLimit(), bank.hipLimit(), expected);
            check(solution.status != lqr14::D2Result::Status::Fallback &&
                      now.normal14()->allocation.status == solution.status &&
                      now.normal14()->allocation.iterations == solution.iterations &&
                      !now.normal14()->command.floor, "NORMAL missing D2 or axial floor active");
            if (independent.hipLimited || independent.wheelLimited) {
                ++allocated;
                changed += independent.hips != expected.hips || independent.wheels != expected.wheels;
            }
            // 误差为零时只能留下物理支撑，独立激励上下两组以验证闭环实际使用双向耦合。
            auto probe = in;
            probe.guardActive = false;
            probe.target = probe.x;
            probe.relativeWheelSpeed = 0.;
            probe.stopDamping = probe.stopBias = 0.;
            const auto zero = reference.step(probe);
            check(zero.raw == std::array<double, 6>{0, 0, 0, 0, in.support[0], in.support[1]},
                  "J1 zero error must only leave physical support");
            probe.target[12] += .01;
            const auto lift = reference.step(probe);
            for (unsigned j = 0; j < 4; ++j)
                cross_to_balance |= std::abs(lift.raw[j]) > 1e-7;
            probe.target = probe.x;
            probe.target[4] += .02;
            const auto swing = reference.step(probe);
            for (unsigned j = 0; j < 2; ++j)
                cross_to_legs |= std::abs(swing.raw[4+j] - in.support[j]) > 1e-7;
            check(expected.blend == 0 && expected.integral == 0, "R3 brake or parking active");
            // 默认表与调用方显式传入的表须在全程逐拍一致。
            check(now.normal14() && installed.normal14() && now.normal14()->command.raw == expected.raw &&
                      result.candidate.hips == baseline.candidate.hips &&
                      result.candidate.wheels == baseline.candidate.wheels &&
                      installed.normal14()->input.x == in.x && installed.normal14()->input.target == in.target &&
                      installed.normal14()->input.support == in.support &&
                      installed.normal14()->input.yawLimit == in.yawLimit,
                  "installed/injected joint mismatch");
            check(in.target[0] == 0. && in.speed == request14.velocity &&
                      std::abs(in.target[1] - previousSpeed) <= .10 + 1e-12 &&
                      std::abs(in.target[1]) <= 3. &&
                      in.x[12] == result.process.height_estimate && in.target[12] == result.process.height_reference,
                  "joint reference misaligned");
            for (unsigned i=0;i<4;++i)
                check(result.candidate.hips[i]==float(expected.hips[i]),"wrong NORMAL hip");
            for (unsigned i=0;i<2;++i)
                check(result.candidate.wheels[i]==float(expected.wheels[i]),"wrong NORMAL wheel");
            previousSpeed = in.target[1];
            ++driven;
        } else {
            previousSpeed = 0.;
            reference.reset();
            check(result.candidate.wheels == baseline.candidate.wheels &&
                      result.candidate.hips == baseline.candidate.hips,"non-NORMAL output changed");
            if(result.process.route==BoardRoute::Fallen && result.candidate.valid)
                ++prepared;
        }
        return result;
    };
    for(;tick<5000 && !driven;) {
        // 重现机身由触地到摆正，交接仍有约 19.5 度俯仰。
        const float pitch = std::clamp(.34f*(1.f+angle/1.19f),0.f,.34f);
        const auto out = compare(feedback(tick++,length,angle,pitch));
        if (out.process.route==BoardRoute::Fallen && out.process.length_target[0]>.01f) {
            length=out.process.length_target[0];
            angle=out.process.angle_target[0];
        }
    }
    check(prepared>0 && driven==1,"ground recovery did not hand off to NORMAL 14");
    check(now.normal14()->command.phase!=lqr14::Phase::Invalid,"first frame dropped");
    std::cout<<"recovery frames="<<prepared<<" first NORMAL pitch="<<now.normal14()->input.x[8]
             <<" first14 wheel="<<now.normal14()->command.wheels[0]<<'\n';
    for (float h:{.14f,.235f,.33f}) {
        request14.leg_length=h;
        for(int i=0;i<4500;++i) {
            request14.velocity=i<300?.4f:0;
            request14.yaw_rate=(i>=400 && i<800)?.5f:0;
            const auto out=compare(feedback(tick++,length));
            check(out.candidate.valid && out.process.route==BoardRoute::Normal,"NORMAL interrupted");
            length=out.process.length_target[0];
        }
    }
    check(cross_to_legs && cross_to_balance, "missing J1 bidirectional feedback");
    check(allocated > 0 && changed > 0, "no D2 conflict exercised");
    std::cout << "D2 allocations=" << allocated << ", changed=" << changed << '\n';
    auto bad=feedback(tick++);
    bad.motor_received_ns[2]-=120000000;
    auto trip=compare(bad);
    check(!trip.permit && trip.disable_requested && trip.fault_latched,"feedback withdrawal lost");
    std::cout<<"PASS normal14 ticks="<<driven<<", original recovery, modes, three heights, motion, fault\n";
}

void recovery(bool inverted) {
    ChassisControl core;
    auto r = request();
    float length = 0.23f, angle = inverted ? 0.0f : 1.25f;
    bool seen = false, turned = false, normal = false;
    std::set<unsigned> phases;
    for (unsigned tick = 0; tick < 6000; ++tick) {
        const auto out = core.tick(feedback(tick, length, angle, 0, 100, 0, 0, inverted && !turned), r);
        bounded(out);
        seen |= out.process.route == BoardRoute::Fallen || out.process.route == BoardRoute::Inverted;
        phases.insert(out.process.recovery_phase);
        if (inverted && out.process.recovery_phase == FALLEN_PROCESS_FLIP)
            turned = true;
        if (seen && out.process.route == BoardRoute::Normal && out.candidate.valid) {
            normal = true;
            break;
        }
        if (seen && out.process.length_target[0] > 0.01f) {
            length = out.process.length_target[0];
            angle = out.process.angle_target[0];
        }
    }
    if (!normal) {
        std::cerr << "recovery inverted=" << inverted << " phases=";
        for (auto p : phases)
            std::cerr << p << ',';
        std::cerr << '\n';
    }
    check(seen && normal,
          inverted ? "inverted recovery did not hand off to normal" : "self-rise did not hand off to normal");
    if (inverted)
        check(turned, "inverted recovery did not execute FLIP");
}

void air_landing() {
    ChassisControl core;
    auto r = request();
    unsigned tick = 0;
    settle(core, r, tick);
    bool flight = false, landed = false, reset = false;
    for (unsigned i = 0; i < 700; ++i) {
        const float length = flight ? 0.19f : 0.23f;
        const float support = flight ? 100.0f : 0.0f;
        auto out = core.tick(feedback(tick++, length, 0, 0, support), r);
        bounded(out);
        if (out.process.route == BoardRoute::Flight) {
            flight = true;
            check(!core.normal14(), "AIR retained a parked NORMAL frame");
            check(out.candidate.wheels[0] == 0 && out.candidate.wheels[1] == 0, "AIR drives wheels");
        }
        if (out.leg_length_reset) {
            r.leg_length = *out.leg_length_reset;
            reset = true;
        }
        if (flight && out.process.route == BoardRoute::Normal && out.candidate.valid) {
            check(core.normal14() && core.normal14()->input.x[0] == 0. &&
                      core.normal14()->input.velocityWeight == 1., "landing retained parking history");
            landed = true;
            break;
        }
    }
    check(flight && landed && reset && r.leg_length == 0.2f, "AIR/landing/reference reset/handoff failed");
}

void jump() {
    ChassisConfig cfg;
    cfg.jump.process.confirmed = 1;
    ChassisControl core(cfg);
    auto r = request();
    unsigned tick = 0;
    settle(core, r, tick);
    r.jump = true;
    std::set<unsigned> phases;
    TickResult out;
    float length = 0.23f;
    bool done = false;
    unsigned flight_ticks = 0;
    for (unsigned i = 0; i < 1200; ++i) {
        float support = 100, rate = 0;
        const auto phase = out.process.jump_phase;
        if (phase == JUMP_PROCESS_CROUCH)
            length = cfg.jump.process.crouch_len;
        else if (phase == JUMP_PROCESS_THRUST) {
            length = 0.29f;
            rate = 0.4f;
            support = 0;
        } else if (phase == JUMP_PROCESS_FLIGHT) {
            support = 0;
            length = out.process.length_target[0];
            if (++flight_ticks > 60) {
                length = 0.24f;
                rate = -0.6f;
                support = 100;
            }
        } else if (phase == JUMP_PROCESS_LAND || phase == JUMP_PROCESS_HANDOFF)
            length = cfg.jump.process.land_len;
        out = core.tick(feedback(tick++, length, 0, 0, support, rate), r);
        bounded(out);
        phases.insert(out.process.jump_phase);
        if (out.leg_length_reset)
            r.leg_length = *out.leg_length_reset;
        if (out.process.jump_reason == JUMP_EXIT_COMPLETE) {
            done = true;
            r.jump = false;
            break;
        }
    }
    if (!done) {
        std::cerr << "jump phases=";
        for (auto p : phases)
            std::cerr << p << ',';
        std::cerr << " final reason=" << int(out.process.jump_reason) << '\n';
    }
    check(done && phases.count(JUMP_PROCESS_THRUST) && phases.count(JUMP_PROCESS_FLIGHT) &&
              phases.count(JUMP_PROCESS_LAND) && phases.count(JUMP_PROCESS_HANDOFF),
          "jump full pipeline incomplete");
    auto next = core.tick(feedback(tick++, cfg.jump.process.land_len), r);
    bounded(next);
    check(next.process.route == BoardRoute::Normal && next.candidate.valid, "jump did not return to normal");
}

void stair_selection() {
    ChassisControl core;
    auto r = request();
    r.leg_length = .33f;
    unsigned tick = 0;
    settle(core, r, tick, .33f);
    const auto step = [&](LqrAction action, bool impact) {
        r.lqr_action = action;
        auto in = feedback(tick++, .33f, impact ? -.03f : 0.f, 0, 100, 0, impact ? -1.5f : 0.f);
        in.wheel_velocity = {2, 2};
        auto out = core.tick(in, r);
        bounded(out);
        return out;
    };
    for (auto action : {LqrAction::Travel, LqrAction::JumpStandby, LqrAction::Spin}) {
        for (int i = 0; i < 30; ++i) {
            auto out = step(action, i >= 10);
            check(out.process.route == BoardRoute::Normal && out.process.stair_phase == STAIR_PROCESS_IDLE &&
                      out.candidate.valid, "unselected stair took over high-leg travel");
        }
    }
    for (int i = 0; i < 10; ++i)
        step(LqrAction::Stair, false);
    for (int i = 0; i < 4; ++i)
        check(step(LqrAction::Stair, true).process.route != BoardRoute::Stair, "early stair");
    step(LqrAction::Travel, true);
    check(step(LqrAction::Stair, true).process.route != BoardRoute::Stair, "stale stair confirmation");
    for (int i = 0; i < 25; ++i)
        step(LqrAction::Stair, false);
    bool active = false;
    for (int i = 0; i < 12 && !active; ++i) {
        const auto out = step(LqrAction::Stair, true);
        active = out.process.route == BoardRoute::Stair;
        if (active)
            check((out.process.stair_flags & STAIR_DETECT_TRIGGER) && out.process.stair_events == 1 &&
                      out.process.stair_acceleration[0] < 0.f, "missing stair trigger evidence");
    }
    check(active, "high leg selected stair did not trigger");
    for (int i = 0; i < 80; ++i) {
        const auto out = step(LqrAction::Travel, false);
        check(out.process.route != BoardRoute::Stair && out.process.stair_phase == STAIR_PROCESS_IDLE &&
                  !out.process.stair_flags,
              "stair persisted after switching to travel");
        if (i == 79)
            check(out.process.route == BoardRoute::Normal && out.candidate.valid, "travel did not recover");
    }
}

void stair() {
    ChassisConfig cfg;
    cfg.jump.process.confirmed = 1;
    ChassisControl core(cfg);
    auto r = request();
    r.leg_length = 0.31f;
    r.lqr_action = LqrAction::Stair;
    unsigned tick = 0;
    settle(core, r, tick, 0.31f);
    bool seen = false, done = false;
    float length = 0.31f, angle = 0;
    std::set<unsigned> phases;
    TickResult out;
    for (unsigned i = 0; i < 3000; ++i) {
        float rate = 0;
        if (!seen) {
            angle = i < 10 ? 0.0f : -0.03f;
            rate = i < 10 ? 0.0f : -1.5f;
        }
        if (seen)
            r.jump = true; // 被阻止的手势不得在台阶过程结束后排队触发。
        auto in = feedback(tick++, length, angle, 0, 100, 0, rate);
        in.wheel_velocity = {2, 2};
        out = core.tick(in, r);
        bounded(out);
        seen |= out.process.route == BoardRoute::Stair;
        phases.insert(out.process.stair_phase);
        if (seen && out.process.length_target[0] > 0.01f) {
            length = out.process.length_target[0];
            angle = out.process.angle_target[0];
        }
        if (seen && out.process.stair_reason == STAIR_EXIT_COMPLETE &&
            out.process.route == BoardRoute::Normal && out.candidate.valid) {
            done = true;
            break;
        }
    }
    if (!done) {
        std::cerr << "stair seen=" << seen << " phases=";
        for (auto p : phases)
            std::cerr << p << ',';
        std::cerr << " reason=" << int(out.process.stair_reason) << '\n';
    }
    check(seen && done && phases.count(STAIR_PROCESS_SWING) && phases.count(STAIR_PROCESS_RETRACT),
          "stair detection/process/delegation/handoff incomplete");
    auto next = core.tick(feedback(tick++, length, angle), r);
    check(next.process.jump_phase == JUMP_PROCESS_IDLE,
          "jump request during stair was queued for later actuation");
}

void recovery_budget() {
    ChassisControl core;
    auto r = request();
    bool waiting = false, faulted = false;
    unsigned tick = 0;
    for (; tick < 15000; ++tick) {
        const auto out = core.tick(feedback(tick, 0.23f, 1.25f), r);
        waiting |= out.process.route == BoardRoute::WithdrawWait;
        if (out.fault_latched) {
            faulted = true;
            check(!out.candidate.valid && out.disable_requested, "exhausted recovery did not withdraw");
            break;
        }
    }
    check(waiting && faulted, "stalled recovery ignored finite retry budget");
    for (unsigned i = 0; i < 100; ++i)
        check(!core.tick(feedback(++tick), r).permit, "retry-exhaustion fault auto-recovered");
}

void rl_jump_profile() {
    for (bool available : {false, true}) {
        ChassisConfig cfg;
        cfg.rl.jump_model_available = available;
        ChassisControl core(cfg);
        auto r = request();
        r.mode = Mode::Rl;
        r.jump_policy_standby = true;
        bool requested = false, unavailable = false;
        for (unsigned tick = 0; tick < 150; ++tick) {
            r.jump = tick >= 60;
            // 触发后仍在高位，直到第 100 拍才进入最低目标的 20 mm 容差。
            auto out = core.tick(feedback(tick, tick < 100 ? .23f : .15f), r);
            if (out.policy_requested) {
                if (tick >= 60 && tick < 100)
                    check(out.command.jump_crouching && out.policy.profile == PolicyProfile::Walk,
                          "jump before legs reached low position");
                if (out.policy.profile == PolicyProfile::Jump) {
                    check(tick >= 100, "jump started before crouch");
                    requested = true;
                    check(std::abs(out.policy.observation[8] - 1.3f) < 1e-6f, "Jump model height conversion");
                }
                auto wrong = PolicyResult{out.policy, {}, true};
                wrong.input.profile =
                    out.policy.profile == PolicyProfile::Walk ? PolicyProfile::Jump : PolicyProfile::Walk;
                check(!core.accept_policy(wrong, out.now_ns), "wrong-profile result adopted");
                check(core.accept_policy({out.policy, {}, true}, out.now_ns),
                      "selected-profile result refused");
            }
            if (out.status == Status::PolicyUnavailable) {
                check(tick == 60, "missing Jump must be detected before crouching");
                unavailable = true;
                check(out.fault_latched && !out.candidate.valid, "missing jump model did not lock safely");
                break;
            }
        }
        check(available ? requested && !unavailable : unavailable && !requested,
              "RL jump model selection/missing-model protection");
    }
}

void repeated_recovery() {
    ChassisControl core;
    auto r = request();
    unsigned tick = 0;
    for (unsigned episode = 0; episode < 2; ++episode) {
        float length = 0.23f, angle = 1.25f;
        bool seen = false, done = false;
        for (unsigned i = 0; i < 6000; ++i) {
            auto out = core.tick(feedback(tick++, length, angle), r);
            check(!out.fault_latched, "second fall inherited completed recovery and faulted");
            seen |= out.process.route == BoardRoute::Fallen;
            if (seen && out.process.route == BoardRoute::Normal && out.candidate.valid) {
                done = true;
                break;
            }
            if (seen && out.process.length_target[0] > 0.01f) {
                length = out.process.length_target[0];
                angle = out.process.angle_target[0];
            }
        }
        check(seen && done, "repeated recovery did not complete");
        for (unsigned i = 0; i < 100; ++i)
            bounded(core.tick(feedback(tick++, length, angle), r));
    }
}

void wall_clock_terminal() {
    ChassisControl core;
    auto r = request();
    r.mode = Mode::Rl;
    bool fault = false;
    for (unsigned elapsed_ms = 0; elapsed_ms <= 1012; elapsed_ms += 2) {
        auto out = core.tick(feedback(elapsed_ms, 0.23f, 0, 0, 100, 0, 0, true), r);
        if (out.policy_requested)
            check(core.accept_policy({out.policy, {}, true}, out.now_ns), "jitter test policy result");
        if (out.fault_latched) {
            check(out.status == Status::RlFailed, "jitter test failed for unrelated reason");
            fault = true;
            break;
        }
    }
    check(fault, "1010ms RL terminal deadline was stretched by skipped ticks");
}

void configured_initial_length() {
    ChassisConfig cfg;
    cfg.rc.len_init = 0.22f;
    LiveInput input(cfg);
    direct::Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    input.remote(rc, origin);
    check(input.request(origin, true, true).leg_length == cfg.rc.len_init,
          "rc.len_init not consumed by live input");
}

void independent_policy_deadlines() {
    for (bool unavailable : {false, true}) {
        ChassisConfig cfg;
        cfg.rl.ready_timeout_ns = unavailable ? 17000000 : 200000000;
        cfg.rl.action_timeout_ns = unavailable ? 200000000 : 17000000;
        ChassisControl core(cfg);
        auto r = request();
        r.mode = Mode::Rl;
        int first_failure = -1;
        bool waiting = false;
        for (unsigned tick = 0; tick < 45; ++tick) {
            auto out = core.tick(feedback(tick), r);
            if (unavailable && out.policy_requested && tick == 10)
                check(!core.accept_policy({out.policy, {}, false}, out.now_ns),
                      "invalid inference must not publish an action");
            if (out.status == Status::WaitingPolicy) {
                waiting = true;
                check(!out.candidate.valid && !out.permit && !out.fault_latched,
                      "waiting for action must send no force");
            }
            if (out.fault_latched) {
                check(out.status == Status::PolicyTimeout, "unexpected policy failure");
                first_failure = int(tick);
                break;
            }
        }
        check(first_failure == (unavailable ? 27 : 17),
              "ready/action deadlines are not independent configured clocks");
        check(!unavailable || waiting, "unavailable action skipped configured waiting interval");
        const auto rearm = core.tick(feedback(46), r);
        check(rearm.status == Status::WaitingEnable && rearm.enable_requested &&
                  !rearm.permit && !rearm.candidate.valid, "timeout recovery must first confirm all hips");
        const auto warmup = core.tick(feedback(47), r);
        check(warmup.status == Status::WaitingPolicy && !warmup.permit && !warmup.candidate.valid,
              "timeout recovery used a stale action");
    }
}

void configured_detector_and_imu() {
    ChassisConfig quick;
    quick.air.time_on = 0.008f;
    ChassisControl fast(quick), normal;
    auto r = request();
    TickResult a, b;
    for (unsigned tick = 0; tick < 15; ++tick) {
        a = fast.tick(feedback(tick), r);
        b = normal.tick(feedback(tick), r);
    }
    check(a.candidate.valid && !b.candidate.valid,
          "configured AIR confirmation or controller parameter isolation failed");
    ChassisConfig changed;
    changed.imu.gyr_sign[0] = 1;
    changed.imu.eul_sign[1] = -1;
    FeedbackEstimator e(changed), base;
    auto f = feedback(0);
    f.imu.gyro_deg_s = {1, 2, 3};
    f.imu.euler_deg[1] = 7;
    const auto modified = e.update(f);
    const auto ordinary = base.update(f);
    check(modified.imu.gyro[0] == -ordinary.imu.gyro[0] && modified.imu.pitch == -ordinary.imu.pitch,
          "configured IMU mapping not consumed");
    ChassisConfig small;
    small.fallen.trigger_angle = 0.05f;
    ChassisControl recovery_core(small);
    unsigned tick = 0;
    settle(recovery_core, r, tick);
    bool seen = false;
    for (unsigned i = 0; i < 120; ++i) {
        auto out = recovery_core.tick(feedback(tick++, 0.23f, 0.2f), r);
        seen |= out.process.route == BoardRoute::Fallen;
    }
    check(seen, "configured fallen detector not connected to process routing");
}

void wall_clock_air() {
    ChassisControl core;
    auto r = request();
    TickResult out;
    for (unsigned ms = 0; ms <= 52; ms += 2)
        out = core.tick(feedback(ms), r);
    check(out.candidate.valid && out.process.route == BoardRoute::Normal,
          "AIR initial support timer stretched by skipped ticks");
}

void process_cancel_and_held_jump() {
    ChassisConfig cfg;
    cfg.jump.process.confirmed = 1;
    ChassisControl core(cfg);
    auto r = request();
    unsigned tick = 0;
    settle(core, r, tick);
    r.jump = true;
    auto active = core.tick(feedback(tick++), r);
    check(active.process.jump_phase == JUMP_PROCESS_CROUCH, "jump cancellation fixture did not start");
    auto off = r;
    off.operator_enabled = false;
    auto stopped = core.tick(feedback(tick++), off);
    check(stopped.disable_requested && !stopped.candidate.valid,
          "operator release did not withdraw active jump");
    // 保持原手势再次投入，不应产生新的跳跃沿。
    for (unsigned i = 0; i < 100; ++i) {
        auto out = core.tick(feedback(tick++), r);
        check(out.process.jump_phase == JUMP_PROCESS_IDLE, "held gesture restarted cancelled jump");
    }
    r.jump = false;
    bounded(core.tick(feedback(tick++), r));
    r.jump = true;
    auto fresh = core.tick(feedback(tick++), r);
    check(fresh.process.jump_phase == JUMP_PROCESS_CROUCH, "fresh post-cancel jump edge refused");
}
}

int main(int argc, char** argv) {
    try {
        const std::string selected = argc > 1 ? argv[1] : "all";
        if (selected=="normal14" && argc==3) {
            normal14_test(argv[2]);
            return 0;
        }
        if (selected == "rl-lqr" || selected == "all")
            rl_lqr_handover();
        if (selected == "reentry" || selected == "all")
            repeated_recovery();
        if (selected == "clock" || selected == "all")
            wall_clock_terminal();
        if (selected == "config" || selected == "all")
            configured_initial_length();
        if (selected == "deadlines" || selected == "all")
            independent_policy_deadlines();
        if (selected == "consumers" || selected == "all")
            configured_detector_and_imu();
        if (selected == "air-clock" || selected == "all")
            wall_clock_air();
        if (selected == "cancel" || selected == "all")
            process_cancel_and_held_jump();
        if (selected != "all")
            return 0;
        normal_and_safety();
        std::cout << "PASS normal entry and safety latch\n";
        recovery(false);
        recovery(true);
        std::cout << "PASS ordinary/inverted recovery complete handoff\n";
        air_landing();
        std::cout << "PASS flight/landing/reference reset\n";
        jump();
        std::cout << "PASS jump complete pipeline\n";
        stair_selection();
        stair();
        std::cout << "PASS stair auto-trigger and complete pipeline\n";
        recovery_budget();
        std::cout << "PASS recovery budget and terminal latch\n";
        rl_jump_profile();
        std::cout << "PASS RL walk/jump profile dispatch and missing-model latch\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
