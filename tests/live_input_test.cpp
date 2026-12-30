// 验证反馈时间、遥控释放和 IMU 计数连续性。
#include "runtime/live_input.hpp"
#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include "io/can/device_identity.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
#include "runtime/motor_frame_kind.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace direct;
using namespace direct::control;

namespace {
constexpr int64_t base = 1000000000;

void check(bool good, const char* what) {
    if (!good)
        throw std::runtime_error(what);
}

DmCanFrame hip(unsigned i, int64_t time, uint8_t status = 1) {
    const auto profile = old_car_h7_profile();
    const float joint = i % 2 == 0 ? -0.4f : 0.4f;
    const float raw_angle = joint - profile.hips[i].zero;
    uint16_t angle = uint16_t((raw_angle + profile.hips[i].pos_max) / (2 * profile.hips[i].pos_max) * 65535);
    uint16_t speed = 2047, torque = 2047;
    if (profile.hips[i].sign < 0) {
        angle = 65535 - angle;
        speed = 4095 - speed;
        torque = 4095 - torque;
    }
    DmCanFrame f{};
    f.device_index = 0;
    f.channel = 0;
    f.id = ChassisCalibration::hip_feedback_id[i];
    f.length = 8;
    f.host_monotonic_ns = time;
    f.data = {uint8_t(status << 4 | ChassisCalibration::hip_control_id[i]),
              uint8_t(angle >> 8),
              uint8_t(angle),
              uint8_t(speed >> 4),
              uint8_t(speed << 4 | torque >> 8),
              uint8_t(torque),
              25,
              25};
    return f;
}

DmCanFrame wheel(unsigned i, int64_t time) {
    DmCanFrame f{};
    f.device_index = 1;
    f.id = ChassisCalibration::wheel_feedback_id[i];
    f.length = 8;
    f.host_monotonic_ns = time;
    f.data = {0x10, 0x00, 0, 0, 0, 0, 25, 0};
    return f;
}

ImuSample imu(unsigned tick) {
    ImuSample sample{};
    sample.sensor_ms = tick;
    sample.quaternion = {1, 0, 0, 0};
    sample.acc_g = {0, 0, 1};
    return sample;
}

void fill(LiveInput& input, int64_t time, unsigned tick = 1) {
    for (unsigned i = 0; i < 4; ++i)
        input.motor(hip(i, time));
    for (unsigned i = 0; i < 2; ++i)
        input.motor(wheel(i, time));
    input.imu(imu(tick), time);
}

struct Sender : MotorSender {
    std::vector<MotorFrame> frames;

    bool send(const MotorFrame& frame) noexcept override {
        frames.push_back(frame);
        return true;
    }
};

// 原有单帧夹具只验证档位映射、反馈或控制时序。真实 100 ms 边界单列测试。
static ChassisConfig single_frame_switches() {
    ChassisConfig c;
    c.rc_switch_hold_ns = 0;
    return c;
}

void switch_debounce() {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
    LiveInput input(cfg);
    constexpr int64_t ms = 1000000;
    const auto rx = [&](int when, int left, int right) {
        Dr16Sample rc{};
        rc.s1 = left;
        rc.s2 = right;
        rc.channels[1] = 330;
        const auto now = base + when * ms;
        check(input.remote(rc, now), "switch sample");
        const auto f = input.snapshot(now);
        check(f.remote_s1 == left && f.remote_s2 == right, "raw switches overwritten");
        return input.request(now, true, true);
    };
    check(rx(0,1,3).mode == Mode::Idle && rx(99,1,3).mode == Mode::Idle, "early startup");
    check(rx(100,1,3).step_walk_switch, "100ms startup");
    for (int i=0; i<4; ++i)
        input.motor(hip(i,base+102*ms));
    check(rx(112,2,3).step_walk_switch && rx(182,2,3).step_walk_switch &&
          rx(196,1,3).step_walk_switch, "short left stop pulse applied");
    check(input.snapshot(base+196*ms).hips_enabled, "unconfirmed stop cleared hip feedback");
    check(rx(210,1,1).step_walk_switch && rx(224,1,2).step_walk_switch &&
          rx(308,1,2).step_walk_switch, "short right pulse applied");
    check(input.request(base+340*ms,true,true).step_walk_switch, "stale sample advanced candidate");
    check(rx(340,1,2).jump_policy_standby, "right down not confirmed");
    check(rx(360,3,2).jump_policy_standby && rx(400,3,1).jump_policy_standby &&
          rx(460,3,1).jump_policy_standby, "intermediate combination activated");
    check(rx(500,3,1).prearm_only, "right up before CH5 confirmation");
    check(rx(520,2,3).lqr_action==LqrAction::Spin && rx(600,2,2).lqr_action==LqrAction::Spin,
          "stop before 100ms");
    check(rx(620,2,1).mode==Mode::Idle && !input.snapshot(base+620*ms).hips_enabled,
          "confirmed stop failed to clear hips");
    rx(640,1,1);
    input.invalidate_remote();
    check(rx(752,1,1).mode==Mode::Idle && rx(852,1,1).step_selected, "stale candidate on reconnect");
    check(!input.request(base+1054*ms,true,true).operator_enabled, "RC loss delayed");
    check(rx(1056,1,3).mode==Mode::Idle && rx(1112,1,3).mode==Mode::Idle &&
          rx(1168,1,3).step_walk_switch, "gap must requalify");
    check(rx(1196,2,3).step_walk_switch && rx(1280,2,3).step_walk_switch &&
          rx(1308,2,1).mode==Mode::Idle, "right switch blocked a sustained stop");
}

void walk_comparison_switches() {
    ChassisConfig cfg;
    cfg.rl.step_model_available = cfg.rl.alt_walk_model_available = true;
    cfg.rl.step_vision_max_age_ns = 100000000;
    LiveInput input(cfg);
    Dr16Sample rc{};
    rc.s1 = 1;
    rc.channels[1] = 660;
    rc.channels[2] = -330;
    rc.channels[3] = 660; // 原 Jump 手势在右下档不再生效。
    const auto rx = [&](int ms, int right) {
        rc.s2 = right;
        const auto now = base + int64_t(ms) * 1000000;
        check(input.remote(rc, now), "comparison RC sample");
        return input.request(now, true, true);
    };
    rx(0, 3);
    const auto mid = rx(100, 3);
    check(mid.step_walk_switch && !mid.alt_walk && walk_step_profile(mid) == PolicyProfile::Walk,
          "middle did not use primary Walk");
    check(!rx(110, 2).alt_walk && !rx(209, 2).alt_walk, "alternate Walk before debounce");
    const auto down = rx(210, 2);
    check(down.alt_walk && down.step_walk_switch && walk_step_profile(down) == PolicyProfile::WalkAlt &&
              !down.jump && !down.jump_policy_standby && !down.spin && !down.step_standby &&
              down.velocity == mid.velocity && down.yaw_rate == mid.yaw_rate &&
              down.leg_length == mid.leg_length && down.velocity == 3.f,
          "right-down Walk commands differ from middle");
    rx(220, 1);
    const auto up = rx(320, 1);
    check(up.step_standby && !up.alt_walk && !up.jump && walk_step_profile(up) == PolicyProfile::Walk,
          "comparison changed visual standby Walk");
}

void mapping_and_cadence() {
    LiveInput input(single_frame_switches());
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    fill(input, base);
    Dr16Sample remote{};
    remote.s1 = 3;
    remote.s2 = 3;
    input.remote(remote, base);
    check(input.request(base, true, true).operator_enabled &&
              !input.request(base, false, true).operator_enabled,
          "startup follows the verified current switch");
    remote.s1 = 2;
    input.remote(remote, base + 1000000);
    core.tick(input.snapshot(base + 1000000), input.request(base + 1000000, true, true));
    for (unsigned i = 0; i < 2; ++i)
        input.motor(wheel(i, base + 2000000));
    remote.s1 = 3;
    input.remote(remote, base + 2000000);
    auto result = core.tick(input.snapshot(base + 2000000), input.request(base + 2000000, true, true));
    check(result.enable_requested && !result.permit, "real input takes enable-confirmation path");
    input.begin_enable();
    auto record = output.apply(result, sender);
    check(record.enable_accepted == 4, "four protocol enable submissions");
    fill(input, base + 3000000, 2);
    input.remote(remote, base + 3000000);
    result = core.tick(input.snapshot(base + 3000000), input.request(base + 3000000, true, true));
    for (unsigned i = 1; i <= 60 && !result.candidate.valid; ++i) {
        const auto time = base + 3000000 + int64_t(i) * 1000000;
        for (unsigned j = 0; j < 4; ++j)
            input.motor(hip(j, time));
        result = core.tick(input.snapshot(time), input.request(time, true, true));
    }
    check(result.permit && result.candidate.valid, "decoded real-motor/IMU/RC path reaches LQR");
    record = output.apply(result, sender);
    check(record.attempted[4] && record.accepted[4] && record.frames[4].id == 0x200,
          "candidate reaches CAN group encoding");
    const auto stamp = input.snapshot(base + 4000000).imu_received_ns;
    input.imu(imu(2), base + 4000000);
    check(input.snapshot(base + 4000000).imu_received_ns == stamp,
          "duplicate sensor packet cannot refresh time");
    input.imu(imu(3), stamp);
    check(input.snapshot(base + 4000000).imu.sensor_ms == 3,
          "batch with same host time adopts latest advancing sensor packet");
    auto invalid = imu(3);
    invalid.quaternion = {};
    input.imu(invalid, base + 5000000);
    check(input.snapshot(base + 5000000).imu_received_ns == stamp, "invalid quaternion cannot refresh time");
    fill(input, base + 204000000, 3);
    result = core.tick(input.snapshot(base + 204000000), input.request(base + 204000000, true, true));
    check(!result.permit && result.disable_requested && result.fault_latched &&
              result.status == Status::RemoteTimeout,
          "real RC expiry must latch RemoteTimeout, not silently become operator-idle");
    input.reset_motor_session();
    input.invalidate_remote();
    fill(input, base + 204500000, 4);
    input.remote(remote, base + 204500000);
    result = core.tick(input.snapshot(base + 204500000), input.request(base + 204500000, true, true));
    check(!result.permit && result.fault_latched,
          "the first restored RC packet cannot immediately resume control");
    check(!input.request(base + 204000000, false, true).output_permitted, "unverified RC never authorizes");
    for (unsigned i = 1; i <= 100; ++i) {
        const auto time = base + 204500000 + int64_t(i) * 1000000;
        fill(input, time, i + 4);
        input.remote(remote, time);
        result = core.tick(input.snapshot(time), input.request(time, true, true));
        if (i < 100)
            check(!result.enable_requested && !result.permit, "recovering data cannot bypass stability time");
    }
    check(result.fault_latched && !result.enable_requested && !result.permit,
          "held LQR switch rearmed after RC timeout");
    remote.s1 = 2;
    fill(input, base + 305000000, 105);
    input.remote(remote, base + 305000000);
    result = core.tick(input.snapshot(base + 305000000), input.request(base + 305000000, true, true));
    check(!result.fault_latched && !result.permit && !result.enable_requested, "verified DOWN must only clear");
    remote.s1 = 3;
    input.remote(remote, base + 306000000);
    auto renewed = input.snapshot(base + 306000000);
    renewed.hips_enabled = false;
    result = core.tick(renewed, input.request(base + 306000000, true, true));
    check(result.enable_requested && !result.permit, "new engagement requires four fresh confirmations");
    input.begin_enable();
    fill(input, base + 406000000, 205);
    input.remote(remote, base + 406000000);
    result = core.tick(input.snapshot(base + 406000000), input.request(base + 406000000, true, true));
    for (unsigned i = 1; i <= 60 && !result.candidate.valid; ++i) {
        const auto time = base + 406000000 + int64_t(i) * 1000000;
        for (unsigned j = 0; j < 4; ++j)
            input.motor(hip(j, time));
        result = core.tick(input.snapshot(time), input.request(time, true, true));
    }
    check(result.permit && result.candidate.valid,
          "fresh switch cycle and hip confirmations resume LQR");
}

void standalone_enable_and_stop() {
    constexpr int64_t ms = 1000000;
    LiveInput input(single_frame_switches());
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    Dr16Sample remote{};
    remote.s1 = 3;
    remote.s2 = 1;
    fill(input, base);
    input.remote(remote, base);
    check(input.request(base, true, true).prearm_only, "right up must wait for the first stable CH5");

    remote.s1 = 2;
    input.remote(remote, base + ms);
    core.tick(input.snapshot(base + ms), input.request(base + ms, true, true));
    remote.s1 = 3;
    input.remote(remote, base + 2 * ms);
    check(!input.request(base + 2 * ms, false, true).prearm_only, "standalone enable requires verified RC");
    auto command = input.request(base + 2 * ms, true, true);
    check(command.prearm_only && !command.operator_enabled && !command.output_permitted,
          "unconfirmed CH5 must not start spin or step");
    auto result = core.tick(input.snapshot(base + 2 * ms), command);
    check(result.enable_requested && !result.permit && !result.dispatch, "prearm only requests enable");
    input.begin_enable(base + 2 * ms);
    auto record = output.apply(result, sender);
    check(record.enable_accepted == 4 && sender.frames.size() == 4, "prearm sends only four enable frames");
    for (const auto& frame : sender.frames)
        check(frame.bus == BusRole::Hips && frame.data[7] == 0xfc, "prearm must not transmit force");

    fill(input, base + 3 * ms, 2);
    result = core.tick(input.snapshot(base + 3 * ms), input.request(base + 3 * ms, true, true));
    check(result.status == Status::ArmedNoTorque && !result.permit && !result.enable_requested &&
              result.dispatch && !result.candidate.valid,
          "confirmed standalone enable polls with zero torque");
    for (unsigned step = 4; step <= 224; ++step) {
        sender.frames.clear();
        record = output.apply(result, sender);
        check(sender.frames.size() == 5 && record.enable_attempts == 0 && record.disable_attempts == 0 &&
                  std::all_of(sender.frames.begin(), sender.frames.end(), withdrawal_frame),
              "standalone mode only sends zero torque frames");
        const auto time = base + step * ms;
        fill(input, time, step);
        input.remote(remote, time);
        result = core.tick(input.snapshot(time), input.request(time, true, true));
        check(result.status == Status::ArmedNoTorque && !result.permit && !result.enable_requested,
              "standalone mode stays armed beyond 200ms without retrying enable");
    }

    remote.s2 = 3;
    input.remote(remote, base + 225 * ms);
    result = core.tick(input.snapshot(base + 225 * ms), input.request(base + 225 * ms, true, true));
    check(!result.enable_requested && !result.fault_latched && result.status != Status::WaitingEnable,
          "fresh hip confirmation is reusable when engaging LQR");
    for (int64_t time = base + 226 * ms; time <= base + 285 * ms && !result.candidate.valid; time += ms) {
        for (unsigned j = 0; j < 4; ++j)
            input.motor(hip(j, time));
        result = core.tick(input.snapshot(time), input.request(time, true, true));
    }
    check(result.permit && result.candidate.valid, "both switches middle engage LQR");

    remote.s1 = 2;
    const auto stop = base + 286 * ms;
    const auto before = input.snapshot(stop);
    input.remote(remote, stop);
    const auto after = input.snapshot(stop);
    check(after.motor_received_ns[4] == before.motor_received_ns[4] &&
              after.motor_received_ns[5] == before.motor_received_ns[5] && !after.hips_enabled &&
              !after.motors_valid,
          "operator stop preserves wheel timestamps and clears hip enable feedback");
    result = core.tick(after, input.request(stop, true, true));
    check(result.status == Status::Idle && !result.permit && !result.fault_latched &&
              result.disable_requested,
          "normal stop withdraws without falsely latching DJI timeout");
    record = output.apply(result, sender);
    check(record.disable_accepted == 4 && !record.applied.valid, "stop sends zero and four disable requests");
}

void compensation_mode() {
    constexpr int64_t ms = 1000000;
    LiveInput input(single_frame_switches());
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    Dr16Sample remote{};
    remote.s1 = 3;
    remote.s2 = 2;
    remote.channels[3] = 400;
    remote.channels[0] = -400;
    fill(input, base);
    input.remote(remote, base);
    check(input.request(base, true, true).mode == Mode::Compensation, "startup can select compensation");
    remote.s1 = 2;
    input.remote(remote, base + ms);
    core.tick(input.snapshot(base + ms), input.request(base + ms, true, true));
    fill(input, base + 2 * ms, 2);
    for (unsigned i = 0; i < 4; ++i)
        input.motor(hip(i, base + 2 * ms, 0));
    remote.s1 = 3;
    input.remote(remote, base + 2 * ms);
    const auto request = input.request(base + 2 * ms, true, true);
    check(request.mode == Mode::Compensation && request.operator_enabled && request.output_permitted &&
              !request.jump && !request.jump_policy_standby && !request.prearm_only,
          "left middle/right down restores compensation only");
    auto result = core.tick(input.snapshot(base + 2 * ms), request);
    check(result.enable_requested && !result.permit, "compensation needs fresh enable confirmation");
    input.begin_enable(base + 2 * ms);
    check(output.apply(result, sender).enable_accepted == 4, "compensation enables hips");
    fill(input, base + 3 * ms, 3);
    result = core.tick(input.snapshot(base + 3 * ms), input.request(base + 3 * ms, true, true));
    check(result.permit && result.candidate.valid && result.process.route == BoardRoute::Compensation &&
              !result.policy_requested && !result.leg_length_reset,
          "compensation reaches hip output without wheel test or policy");
    const auto& p = result.process;
    check(p.compensation_requested == 5 && p.spring_model_valid && p.gravity_model_valid,
          "configured spring and world gravity compensation preserved");
    bool nonzero = false;
    for (unsigned i = 0; i < 4; ++i) {
        const auto expected = std::clamp(p.spring_delta[i] + p.gravity_delta[i],
                                         -ChassisCalibration::hip_torque_limit,
                                         ChassisCalibration::hip_torque_limit);
        check(std::abs(result.candidate.hips[i] - expected) < 1e-5f, "compensation model sum");
        nonzero |= std::abs(expected) > 1e-3f;
    }
    check(nonzero && result.candidate.wheels == std::array<float, 2>{}, "compensation commands hips only");
    const auto applied = output.apply(result, sender);
    check(applied.submission_count == 5 && applied.accepted[4] && withdrawal_frame(applied.frames[4]),
          "actual wheel group stays zero in compensation");
    auto rearward = input.snapshot(base + 4 * ms);
    rearward.hip_position = {0.45643273f, 1.98546875f, 0.49066034f, 1.9749223f};
    result = core.tick(rearward, input.request(base + 4 * ms, true, true));
    check(result.permit && result.candidate.valid && result.process.route == BoardRoute::Compensation,
          "upright rearward pose remains eligible despite low vertical projection");
    remote.s1 = 2;
    input.remote(remote, base + 5 * ms);
    result = core.tick(input.snapshot(base + 5 * ms), input.request(base + 5 * ms, true, true));
    check(!result.permit && result.disable_requested && !result.fault_latched &&
              output.apply(result, sender).disable_accepted == 4,
          "DOWN withdraws compensation");
    ChassisControl inverted_core;
    auto inverted = rearward;
    inverted.motor_received_ns.fill(inverted.now_ns);
    inverted.imu.quaternion = {0, 0, -1, 0};
    result = inverted_core.tick(inverted, request);
    check(!result.permit && !result.candidate.valid && result.fault_latched && result.disable_requested &&
              result.process.route == BoardRoute::Inverted,
          "inverted posture withdraws compensation");
    rearward.now_ns += ms;
    result = inverted_core.tick(rearward, request);
    check(!result.permit && result.fault_latched, "upright alone does not rearm after posture fault");
}

static void hold_ch5(LiveInput& input, const Dr16Sample& rc, int64_t end) {
    for (int i = 11; i >= 0; --i)
        check(input.remote(rc, end - int64_t(i) * 50000000), "CH5 sample rejected");
}

void lqr_actions() {
    constexpr int64_t ms = 1000000;
    for (int wheel : {-660, 0, 660}) {
        LiveInput input(single_frame_switches());
        Dr16Sample rc{};
        rc.s1 = rc.s2 = 3;
        rc.wheel = wheel;
        rc.channels[3] = 660;
        rc.channels[0] = -660;
        rc.channels[1] = 330;
        rc.channels[2] = 330;
        hold_ch5(input, rc, base);
        const auto travel = input.request(base, true, true);
        check(travel.mode == Mode::Lqr && travel.lqr_action == LqrAction::Travel && !travel.jump &&
                  !travel.spin && travel.velocity == 1.5f && travel.yaw_rate == -2.5f && travel.output_permitted,
              "LQR travel must ignore all special gestures");
        rc.s2 = 1;
        input.remote(rc, base + ms);
        const auto action = input.request(base + ms, true, true);
        const auto expected = wheel < 0 ? LqrAction::JumpStandby : wheel > 0 ? LqrAction::Stair : LqrAction::Spin;
        check(action.mode == Mode::Lqr && action.lqr_action == expected && !action.jump &&
                  action.operator_enabled && action.output_permitted && !action.prearm_only &&
                  !action.jump_policy_standby && !action.step_standby && action.leg_length == travel.leg_length,
              "LQR CH5 action or RL isolation");
        check(wheel == 0 ? action.velocity == 0.f && action.yaw_rate == 2.f
                         : action.velocity == travel.velocity && action.yaw_rate == travel.yaw_rate,
              "LQR action velocity");
        rc.s2 = 3;
        input.remote(rc, base + 2 * ms);
        const auto resumed = input.request(base + 2 * ms, true, true);
        check(resumed.lqr_action == LqrAction::Travel && resumed.velocity == travel.velocity &&
                  resumed.yaw_rate == travel.yaw_rate, "LQR action carried into travel");
        rc.s2 = 2;
        input.remote(rc, base + 2500000);
        const auto comp = input.request(base + 2500000, true, true);
        check(comp.mode == Mode::Compensation && comp.operator_enabled && comp.output_permitted &&
                  !comp.prearm_only && !comp.jump && !comp.spin && comp.lqr_action == LqrAction::Travel,
              "right down must be compensation only at every CH5 level");
        rc.s2 = 1;
        input.invalidate_remote();
        input.remote(rc, base + 3 * ms);
        const auto cold = input.request(base + 3 * ms, true, true);
        check(cold.prearm_only && !cold.output_permitted && cold.lqr_action == LqrAction::Travel,
              "stale action resumed after RC reconnect");
        hold_ch5(input, rc, base + 553 * ms);
        check(input.request(base + 553 * ms, true, true).lqr_action == expected, "fresh CH5 did not qualify");
        rc.wheel = wheel == 0 ? 660 : 0;
        input.remote(rc, base + 554 * ms);
        check(input.request(base + 554 * ms, true, true).lqr_action == LqrAction::Travel,
              "unsettled CH5 retained an action");
        rc.s1 = 2;
        input.remote(rc, base + 555 * ms);
        const auto stopped = input.request(base + 555 * ms, true, true);
        check(stopped.mode == Mode::Idle && !stopped.output_permitted && !stopped.prearm_only,
              "LQR CH5 delayed stop");
    }
}

void ch5_debounce() {
    constexpr int64_t ms = 1000000;
    LiveInput input;
    Dr16Sample rc{};
    rc.s1 = 1;
    rc.s2 = 3;
    const auto rx = [&](int at, int wheel) {
        const auto now = base + at * ms;
        rc.wheel = wheel;
        check(input.remote(rc, now), "CH5 frame rejected");
        check(input.snapshot(now).remote_wheel == wheel, "raw CH5 must remain in capture");
        return input.request(now, true, true);
    };
    const auto sample = [&](int at, int wheel, float expected) {
        const auto cmd = rx(at, wheel);
        check(cmd.operator_enabled && std::abs(cmd.leg_length - expected) < 1e-6f,
              "CH5 pulse, center or held height");
    };
    constexpr float low = .14f, mid = .20176f, high = .26352f;
    check(!rx(0, 660).operator_enabled, "first switch qualification");
    sample(100, 660, mid);
    sample(150, 660, mid);
    sample(164, 0, mid);
    sample(206, -80, mid);
    sample(220, 199, mid);
    sample(234, 660, mid);
    sample(245, 660, mid);
    check(std::abs(input.request(base+270*ms,true,true).leg_length-mid)<1e-6f,
          "reused RC data changed height");
    sample(276, 0, mid);
    sample(290, -200, mid);
    sample(302, -200, low);
    sample(316, 0, low);
    sample(357, 0, low);
    sample(371, 660, low);
    sample(385, 660, low);
    sample(400, 0, low);
    sample(442, 0, low);
    sample(456, 660, low);
    for (int i = 470; i <= 1070; i += 50)
        sample(i, 660, mid);
    sample(1084, -660, mid);
    sample(1098, -660, mid);
    sample(1112, 0, mid);
    sample(1154, 0, mid);
    sample(1168, 660, mid);
    sample(1182, 660, high);
    sample(1196, 0, high);
    sample(1238, 0, high);
    sample(1252, 660, high);
    sample(1266, 660, high);
    input.invalidate_remote();
    check(!rx(1280, -660).operator_enabled, "reconnect must requalify");
    sample(1380, -660, high);
    sample(1394, -660, high);
    check(!input.request(base+1495*ms,true,true).operator_enabled, "RC timeout delayed by CH5");
    check(!rx(1510, -660).operator_enabled, "gap must requalify");
    sample(1610, -660, high);
    sample(1624, -660, high);
    rc.s1 = 2;
    rx(1638, 0);
    check(rx(1738, 0).confirmed_stop, "CH5 delayed stop");
}

static void dial_from_center(LiveInput& input, Dr16Sample rc, int64_t end) {
    const auto wheel = rc.wheel;
    rc.wheel = 0;
    for (int i : {200, 150, 100})
        check(input.remote(rc, end - i * 1000000LL), "dial center");
    rc.wheel = wheel;
    for (int i : {60, 40, 0})
        check(input.remote(rc, end - i * 1000000LL), "dial pulse");
}

void ch5_height_levels() {
    for (int left : {3, 1}) {
        for (int value : {-660, -1, 0, 1, 660, -8}) {
            std::array<uint8_t, 18> bytes{};
            uint64_t bits = 0;
            for (unsigned i = 0; i < 4; ++i)
                bits |= uint64_t(1024) << (11 * i);
            for (unsigned i = 0; i < 6; ++i)
                bytes[i] = uint8_t(bits >> (8 * i));
            bytes[5] |= uint8_t((left << 6) | (3 << 4));
            bytes[16] = uint8_t(1024 - value);
            bytes[17] = uint8_t((1024 - value) >> 8);
            Dr16Sample rc{};
            check(Dr16::decode(bytes.data(), rc) && rc.wheel == value, "CH5 wire sign");
            LiveInput input;
            dial_from_center(input, rc, base);
            const int level = (value >= 200) - (value <= -200);
            const float expected = left == 3 ? .235f + .095f * level : .20176f + .06176f * level;
            const auto cmd = input.request(base, true, true);
            check(cmd.mode == (left == 3 ? Mode::Lqr : Mode::Rl) && std::abs(cmd.leg_length-expected)<1e-6f,
                  "CH5 leg length mismatch");
            rc.wheel = 0;
            hold_ch5(input, rc, base + 600000000);
            check(input.request(base + 600000000, true, true).leg_length == cmd.leg_length,
                  "spring return changed height");
        }
    }

    ChassisConfig cfg;
    cfg.min_leg_length = .16f;
    cfg.max_leg_length = .32f;
    cfg.rl.min_height = .21f;
    cfg.rl.max_height = .29f;
    for (int value : {-1, 0, 1}) {
        LiveInput custom(cfg);
        Dr16Sample rc{};
        rc.s1 = rc.s2 = 3;
        rc.wheel = value * 660;
        dial_from_center(custom, rc, base);
        check(std::abs(custom.request(base, true, true).leg_length - (.24f + .08f*value)) < 1e-6f,
              "LQR levels must track configured leg bounds");
        rc.s1 = 1;
        custom.remote(rc, base + 1);
        custom.remote(rc, base + 100000001);
        const auto target = custom.request(base + 100000001, true, true).leg_length + MACHINE_RL_LEG_TO_HEIGHT;
        check(std::abs(target - (.25f + .04f*value)) < 1e-6f, "RL levels must track reachable heights");

        cfg.rl.walk8300 = true;
        cfg.rl.step_model_available = cfg.rl.supermimic_jump = true;
        LiveInput mixed(cfg);
        dial_from_center(mixed, rc, base);
        rc.wheel = 0;
        hold_ch5(mixed, rc, base + 600000000);
        check(std::abs(mixed.request(base + 600000000,true,true).leg_length + MACHINE_RL_LEG_TO_HEIGHT -
                       (.28f + .02f*value)) < 1e-6f, "8300 height after centering");
        cfg.rl.walk8300 = false;
    }
}

void restored_normal_rl_commands() {
    LiveInput input(single_frame_switches());
    Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    rc.wheel = 660;
    dial_from_center(input, rc, base);
    input.request(base, true, true);
    rc.s1 = 1;
    rc.channels[1] = 400;
    rc.channels[2] = -400;
    input.remote(rc, base + 10000000);
    const auto walk = input.request(base + 10000000, true, true);
    check(walk.mode == Mode::Rl && walk.velocity > 0 && walk.yaw_rate > 0 &&
              std::abs(walk.leg_length + MACHINE_RL_LEG_TO_HEIGHT - 0.30f) < 1e-6f && !walk.jump_policy_standby,
          "normal walk travel commands and manually selected height restored");
    rc.s2 = 1;
    rc.channels[3] = 400;
    rc.channels[0] = 0;
    input.remote(rc, base + 20000000);
    const auto jump = input.request(base + 20000000, true, true);
    check(jump.mode == Mode::Rl && jump.jump_policy_standby && jump.jump &&
              jump.velocity == walk.velocity && jump.operator_vx_unclipped == walk.velocity && jump.yaw_rate == walk.yaw_rate &&
              jump.leg_length == walk.leg_length,
          "RL Jump keeps the travel command while triggered");
    const auto gesture = [&](int left, int right, int horizontal, int64_t tick) {
        rc.channels[3] = left;
        rc.channels[1] = right;
        rc.channels[0] = horizontal;
        input.remote(rc, base + tick);
        return input.request(base + tick, true, true);
    };
    const auto stationary = gesture(330, 0, 0, 21000000);
    check(stationary.jump && stationary.velocity == 0.f, "left stick alone triggers at 330");
    check(gesture(660, 0, -660, 21500000).jump, "horizontal right stick does not gate RL Jump");
    const auto right_only = gesture(329, 660, 0, 22000000);
    check(!right_only.jump && right_only.velocity == 3.f && right_only.operator_vx_unclipped == 3.f,
          "right stick alone preserves travel without triggering Jump");
    const auto reverse = gesture(660, -400, 0, 23000000);
    check(reverse.jump && reverse.velocity < 0.f, "right stick is independent of Jump trigger");
    const auto boundary = gesture(330, 330, 0, 24000000);
    check(boundary.jump && boundary.velocity == 1.5f, "left stick trigger preserves forward speed");
    check(!gesture(0, 660, 0, 24500000).jump, "right stick alone cannot trigger RL Jump");
    rc.s2 = 3;
    const auto travel = gesture(660, 660, 0, 25000000);
    check(!travel.jump && travel.velocity == 3.f, "ordinary Walk stays independent");
    rc.s1 = 3;
    check(!gesture(660, 660, 0, 26000000).jump, "RL gesture does not trigger LQR");
    check(!gesture(660, 0, -660, 27000000).jump, "LQR travel accepted the old jump gesture");
    rc.s1 = rc.s2 = 1;
    rc.channels[0] = 0;
    rc.channels[1] = rc.channels[3] = 400;

    ChassisConfig cfg;
    cfg.down_observe = true;
    cfg.rc_switch_hold_ns = 0;
    LiveInput observer(cfg);
    dial_from_center(observer, rc, base);
    auto down = observer.request(base, true, true);
    check(down.down_observe && down.mode == Mode::Rl && !down.jump && !down.jump_policy_standby &&
              down.velocity == 1.8f && down.operator_vx_unclipped == walk.velocity && down.yaw_rate == walk.yaw_rate &&
              down.leg_length == walk.leg_length,
          "Down observer must bypass Jump and cap only the forward target");
    rc.channels[1] = 660;
    observer.remote(rc, base + 1000000);
    down = observer.request(base + 1000000, true, true);
    check(down.velocity == 1.8f && down.operator_vx_unclipped == 3.f &&
          down.down_height_command == .30f && down.down_target_ready, "full target without measured speed");
    rc.channels[1] = 330;
    observer.remote(rc, base + 2000000);
    check(observer.request(base + 2000000, true, true).down_target_ready, "lower target boundary");
    rc.channels[1] = 329;
    observer.remote(rc, base + 3000000);
    check(!observer.request(base + 3000000, true, true).down_target_ready, "low command accepted");
    rc.channels[1] = 660;
    rc.wheel = 0;
    observer.remote(rc, base + 4000000);
    check(observer.request(base + 4000000, true, true).down_target_ready, "transient CH5 changed Down height");
    check(observer.remote(rc, base + 50000000), "Down dial neutral");
    rc.wheel = -660;
    hold_ch5(observer, rc, base + 620000000);
    check(!observer.request(base + 620000000, true, true).down_target_ready, "low height accepted");
    rc.s2 = 3;
    observer.remote(rc, base + 630000000);
    const auto normal = observer.request(base + 630000000, true, true);
    check(!normal.down_observe && !normal.down_target_ready && normal.velocity == 3.f,
          "right-middle must end observation and restore ordinary Walk command");
    rc.s1 = 2;
    observer.remote(rc, base + 640000000);
    check(!observer.request(base + 640000000, true, true).output_permitted, "down observer bypassed disarm");
}

uint16_t crc16(const uint8_t* p, std::size_t size, uint16_t crc = 0) {
    while (size--) {
        crc ^= uint16_t(*p++) << 8;
        for (unsigned i = 0; i < 8; ++i)
            crc = uint16_t((crc & 0x8000) ? crc << 1 ^ 0x1021 : crc << 1);
    }
    return crc;
}

void serial_protocol_path() {
    LiveInput input;
    Hi229 decoder;
    std::array<uint8_t, 82> packet{};
    packet[0] = 0x5a;
    packet[1] = 0xa5;
    packet[2] = 76;
    packet[6] = 0x91;
    packet[14] = 7;
    float one = 1;
    std::memcpy(packet.data() + 6 + 20, &one, 4);
    std::memcpy(packet.data() + 6 + 60, &one, 4);
    const auto crc = crc16(packet.data() + 6, 76, crc16(packet.data(), 4));
    packet[4] = uint8_t(crc);
    packet[5] = uint8_t(crc >> 8);
    decoder.feed(packet.data(), 23, [&](const ImuSample& s) {
        input.imu(s, base);
    });
    check(!input.snapshot(base).imu_valid, "partial IMU packet not published");
    decoder.feed(packet.data() + 23, packet.size() - 23, [&](const ImuSample& s) {
        input.imu(s, base);
    });
    check(input.snapshot(base).imu_valid, "CRC-valid fragmented IMU packet reaches snapshot");
    packet[10] ^= 1;
    decoder.feed(packet.data(), packet.size(), [&](const ImuSample& s) {
        input.imu(s, base + 1000000);
    });
    check(decoder.stats().crc_errors == 1 && input.snapshot(base + 1000000).imu_received_ns == base,
          "CRC failure does not refresh IMU");
    std::array<uint8_t, 54> rcbytes{};
    for (unsigned frame = 0; frame < 3; ++frame) {
        auto* bytes = rcbytes.data() + 18 * frame;
        uint64_t bits = 0;
        for (unsigned i = 0; i < 4; ++i)
            bits |= uint64_t(1024) << (11 * i);
        for (unsigned i = 0; i < 6; ++i)
            bytes[i] = uint8_t(bits >> (8 * i));
        bytes[5] |= uint8_t(2 << 6 | 3 << 4);
        bytes[17] = 4;
    }
    Dr16 remote;
    remote.feed(rcbytes.data(), rcbytes.size(), [&](const Dr16Sample& sample) {
        input.remote(sample, base);
    });
    check(input.snapshot(base).remote_valid, "real DR16 bytes reach timestamped RC state");

    // 复现 7 批 126 字节。第 1、3、5 窗 CH0 为 +661，其余均有效，尚不够连续 3 帧。
    std::array<uint8_t, 18> bad{};
    std::copy_n(rcbytes.data(), bad.size(), bad.data());
    bad[0] = 0x95;
    bad[1] = 0x06;
    for (unsigned i = 1; i <= 7; ++i)
    {
        const auto* frame = i <= 5 && i % 2 ? bad.data() : rcbytes.data();
        const auto accept = [&](const Dr16Sample& sample)
        {
            input.remote(sample, base + i * 14000000);
        };
        remote.feed(frame, 7, accept);
        remote.feed(frame + 7, 11, accept);
    }
    check(remote.decode_errors() == 1 && remote.sync_skips() == 72 &&
              remote.loss_windows() == 0x0f00000100010001ULL &&
              input.snapshot(base + 100000001).remote_received_ns == base,
          "unaligned candidate, diagnostic or incomplete streak refreshed RC");
    remote.reset();
    unsigned delivered = 0;
    const auto count = [&](const Dr16Sample&) { ++delivered; };
    remote.feed(rcbytes.data(), 36, count);
    check(!delivered, "pre-expiry candidates crossed the new epoch");
    remote.feed(rcbytes.data() + 36, 18, count);
    check(delivered == 3, "new epoch did not require three fresh candidates");
}

void identity() {
    const auto parsed = parse_sdk_identities(
        "Device index:1 Device Type:0 VID:0x34B7 S/N:WheelXYZ\nDevice index:0 Device Type:0 S/N:HipABC\n");
    check(parsed.at("HipABC") == 0 && parsed.at("WheelXYZ") == 1,
          "identity role binding independent of listing order");
    bool rejected = false;
    try {
        parse_sdk_identities("Device index:0 S/N:Same\nDevice index:1 S/N:Same\n");
    } catch (...) {
        rejected = true;
    }
    check(rejected, "duplicate hardware identities rejected");
    rejected = false;
    try {
        parse_sdk_identities("Device index:0 S/N:First\nDevice index:0 S/N:Second\n");
    } catch (...) {
        rejected = true;
    }
    check(rejected, "one enumeration index cannot bind two identities");
}

void late_send_and_enable_barriers() {
    LiveInput input;
    fill(input, base, 1);
    Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    input.remote(rc, base);
    fill(input, base + 1000000, 2);
    rc.s1 = 3;
    input.remote(rc, base + 1000000);
    check(input.output_status(base + 21000000, false) == Status::Running,
          "final output guard allows exact 20ms hip boundary");
    check(input.output_status(base + 21000001, false) == Status::Running,
          "a single hip entering recovery must not withdraw the whole chassis");
    check(input.output_status(base + 101000001, false) == Status::RemoteTimeout,
          "deadline guard blocks candidate that became stale after computation");
    input.begin_enable(base + 3000000);
    input.hip_enable_requested(ChassisCalibration::hip_control_id[0], base + 4000000);
    for (unsigned i = 0; i < 4; ++i)
        input.motor(hip(i, base + 2000000));
    check(!input.snapshot(base + 5000000).hips_enabled,
          "queued pre-enable reports cannot confirm this enable round");
    for (unsigned i = 1; i < 4; ++i)
        input.motor(hip(i, base + 4500000));
    input.motor(hip(0, base + 3500000));
    check(!input.snapshot(base + 5000000).hips_enabled, "each hip has its own actual enable-send barrier");
    input.motor(hip(0, base + 4500000, 0));
    check(!input.snapshot(base + 5000000).hips_enabled,
          "new feedback reporting disabled cannot satisfy enable confirmation");
    input.motor(hip(0, base + 4600000));
    check(input.snapshot(base + 5000000).hips_enabled, "all four post-request enabled states confirm");
    input.invalidate_transport();
    check(input.snapshot(base + 5000000).transport_fault &&
              input.output_status(base + 5000000, true) == Status::TransportFault,
          "transport failure blocks enables and remains explicit in snapshot");
    ChassisControl faulted;
    auto f = input.snapshot(base + 5000000);
    const auto result = faulted.tick(f, {});
    check(result.fault_latched && result.status == Status::TransportFault,
          "transport fault cannot be disguised as a default idle request");
}

// 真实解码器、输出记录和发送前的同一套时间判据。只替换物理驱动。
void per_hip_recovery() {
    constexpr int64_t ms = 1000000;
    struct RecoverySender : Sender {
        LiveInput input;
        int64_t now = base;
        Status reason = Status::Running;
        bool submit_active_hip(unsigned axis, MotorFrame& frame, SubmissionKind& kind) noexcept override {
            reason = input.output_status(now, false);
            if (reason != Status::Running)
                return false;
            input.prepare_active_hip(axis, now, frame, kind);
            return send(frame);
        }
        Status failure_status() const noexcept override { return reason; }
    };
    TickResult tick{};
    tick.now_ns = base;
    tick.dispatch = tick.permit = tick.candidate.valid = true;
    tick.candidate.hips = {1.f, -2.f, 3.f, -4.f};
    tick.candidate.wheels = {.3f, -.4f};
    const auto normal = MotorOutput::encode(tick.candidate);
    const auto zero = MotorOutput::encode({});
    // 逐一覆盖四个单轴、任意两轴、三轴和四轴同时过期。
    for (unsigned mask = 1; mask < 16; ++mask) {
        RecoverySender tx;
        MotorOutput output;
        Dr16Sample rc{};
        rc.s1 = 1;
        rc.s2 = 3;
        tx.input.remote(rc,base);
        fill(tx.input,base);
        auto run = [&](int64_t elapsed, SubmissionKind expected) {
            tx.now = base + elapsed;
            for (unsigned i=0; i<4; ++i)
                if (!(mask & (1u<<i)))
                    tx.input.motor(hip(i,tx.now));
            const auto o = output.apply(tick,tx);
            check(!o.withdrawn && o.submission_count==5 && o.accepted[4] &&
                  o.frames[4].data==normal[4].data,"recovery disturbed wheels");
            for (unsigned i=0; i<4; ++i) {
                const auto kind = mask & (1u<<i) ? expected : SubmissionKind::Torque;
                check(o.submissions[i].kind==kind && o.frames[i].id==normal[i].id && o.accepted[i],
                      "wrong hip retry or ID");
                if (kind==SubmissionKind::Torque)
                    check(o.frames[i].data==normal[i].data,"healthy torque changed");
                else {
                    check(o.applied.hips[i]==0.f,"stale torque logged");
                    check(kind==SubmissionKind::HipPoll ? o.frames[i].data==zero[i].data :
                          dm_state_frame(o.frames[i],0xfc),"wrong recovery payload");
                }
            }
        };
        run(20*ms,SubmissionKind::Torque);
        run(20*ms+1,SubmissionKind::HipPoll);
        run(25*ms,SubmissionKind::HipReenable);
        run(45*ms-1,SubmissionKind::HipPoll);
        run(45*ms,SubmissionKind::HipReenable);
        run(65*ms,SubmissionKind::HipReenable);
        run(85*ms,SubmissionKind::HipReenable);
        run(100*ms,SubmissionKind::HipPoll);
        tx.now=base+100*ms+1;
        tx.input.remote(rc,tx.now);
        tx.input.imu(imu(2),tx.now);
        for (unsigned i=0;i<2;++i)tx.input.motor(wheel(i,tx.now));
        const auto stopped=output.apply(tick,tx);
        check(stopped.withdrawn && stopped.zero_accepted==5 && stopped.disable_accepted==4 &&
              stopped.fault_status==Status::DmTimeout,"retry refreshed hard deadline");
    }
    RecoverySender tx;
    MotorOutput output;
    Dr16Sample rc{};
    rc.s1=1;rc.s2=3;
    tx.input.remote(rc,base);
    fill(tx.input,base);
    tx.now=base+21*ms;
    output.apply(tick,tx);
    tx.input.motor(hip(0,base+22*ms));
    tx.input.motor(hip(1,base+19*ms));
    tx.now=base+26*ms;
    check(tx.input.snapshot(tx.now).motor_received_ns[1]==base,"queued reply extended hard deadline");
    auto o=output.apply(tick,tx);
    check(o.submissions[0].kind==SubmissionKind::Torque &&
          o.submissions[1].kind==SubmissionKind::HipReenable &&
          o.submissions[2].kind==SubmissionKind::HipReenable,"delayed pre-poll frame rearmed a hip");
    tx.input.invalidate_remote();
    check(output.apply(tick,tx).withdrawn,"remote stop bypassed during recovery");
}

void final_output_deadlines() {
    for (unsigned source = 0; source < 8; ++source) {
        LiveInput input;
        Dr16Sample rc{};
        rc.s1 = 2;
        rc.s2 = 3;
        input.remote(rc, base);
        fill(input, base + 1000000, 1);
        rc.s1 = 3;
        input.remote(rc, base + 1000000);
        const int64_t now = base + 101000001;
        if (source != 0)
            input.imu(imu(2), now);
        if (source != 1)
            input.remote(rc, now);
        for (unsigned i = 0; i < 4; ++i)
            if (source != i + 2)
                input.motor(hip(i, now));
        for (unsigned i = 0; i < 2; ++i)
            if (source != i + 6)
                input.motor(wheel(i, now));
        const Status expected = source == 0   ? Status::ImuTimeout
                                : source == 1 ? Status::RemoteTimeout
                                : source < 6  ? Status::DmTimeout
                                              : Status::DjiTimeout;
        check(input.output_status(now, false) == expected,
              "each real source is rechecked at the final send boundary");
        if (source >= 2 && source < 6)
            check(input.output_status(now, true) == Status::Running,
                  "DM missing feedback does not prohibit its initial enable command");
    }
}

void coalesced_motor_fault() {
    LiveInput input;
    fill(input, base);
    input.motor(hip(0, base + 1000000, 8));
    input.motor(hip(0, base + 101000000, 8));
    input.motor(hip(0, base + 102000000, 1));
    check(input.snapshot(base + 103000000).hip_fault_confirmed,
          "confirmed DM fault must survive a later healthy frame in the same read batch");
    input.begin_enable(base + 103000000);
    check(input.snapshot(base + 103000000).hip_fault_confirmed,
          "another enable attempt must not clear the confirmed motor fault event");
    input.finish_motor_batch(base + 103000000);
    input.begin_motor_batch();
    fill(input, base + 105000000, 1);
    check(!input.snapshot(base + 105000000).hip_fault_confirmed,
          "new healthy feedback clears fault without RC release");
    input.motor(hip(2, base + 106000000, 8));
    input.motor(hip(2, base + 206000000, 8));
    input.finish_motor_batch(base + 206000000);
    input.begin_motor_batch();
    Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    input.remote(rc, base + 107000000);
    input.remote(rc, base + 207000000);
    input.motor(hip(1, base + 208000000, 1));
    check(input.snapshot(base + 208000000).hip_fault_confirmed,
          "left down or another hip must not clear a drive fault");
    input.motor(hip(2, base + 209000000, 0));
    check(!input.snapshot(base + 209000000).hip_fault_confirmed, "healthy same-axis feedback recovers");
    LiveInput transient;
    fill(transient, base);
    transient.motor(hip(0, base + 1000000, 8));
    transient.motor(hip(0, base + 50000000, 1));
    check(!transient.snapshot(base + 51000000).hip_fault_confirmed,
          "short DM status transient retains the original confirmation debounce");
}
}

void imu_counter_continuity() {
    LiveInput input;
    const int64_t base = 1000000000;
    input.imu(imu(100), base);
    input.imu(imu(100), base + 1000000);
    check(input.snapshot(base + 1000000).imu_duplicate_packets == 1, "duplicate counter diagnostics missing");
    input.imu(imu(90), base + 2000000);
    auto fault = input.snapshot(base + 2000000);
    check(!fault.imu_valid && fault.imu_sensor_counter_fault && fault.imu_counter_backwards == 1 &&
              fault.imu_received_ns == base,
          "backwards IMU counter refreshed freshness");
    input.imu(imu(101), base + 3000000);
    Dr16Sample down{};
    down.s1 = 2;
    down.s2 = 3;
    input.remote(down, base + 3000000);
    input.invalidate_imu();
    input.imu(imu(102), base + 4000000);
    check(input.snapshot(base + 4000000).imu_sensor_counter_fault &&
              !input.snapshot(base + 4000000).imu_valid,
          "counter fault cleared by new frame/release/invalidate");
    input.imu_reopened();
    check(!input.snapshot(base + 5000000).imu_valid && input.imu(imu(1), base + 6000000),
          "a flushed re-opened port can establish a new counter baseline");
    LiveInput wrapped;
    wrapped.imu(imu(0xfffffffeu), base);
    wrapped.imu(imu(1), base + 1000000);
    check(wrapped.snapshot(base + 1000000).imu_valid &&
              wrapped.snapshot(base + 1000000).imu_counter_wraps == 1,
          "normal uint32 wrap was rejected");
    wrapped.invalidate_imu();
    wrapped.imu(imu(1), base + 2000000);
    check(wrapped.snapshot(base + 2000000).imu_received_ns == base + 1000000,
          "invalidation erased duplicate watermark");
    LiveInput restarted;
    restarted.imu(imu(0), base);
    check(restarted.snapshot(base).imu_valid, "fresh process cannot seed a restarted sensor");
}

void static_height_capture_steps() {
    ChassisConfig config = single_frame_switches();
    config.static_height_capture = true;
    LiveInput input(config);
    Dr16Sample rc{};
    rc.s1 = 1;
    rc.s2 = 3;
    rc.channels[3] = 660;
    int64_t now = base;
    const auto get = [&](int stick, int64_t advance = 1000000) {
        now += advance;
        rc.channels[3] = stick;
        input.remote(rc, now);
        return input.request(now, true, true);
    };
    auto c = get(660);
    check(c.height_capture.stage == 0 && !c.height_capture.edge_ready, "held stick on entry advanced stage");
    rc.channels[1] = 660;
    rc.channels[2] = 660;
    rc.wheel = 660;
    get(0);
    c = get(660);
    check(c.height_capture.stage == 1 && c.velocity == 0 && c.yaw_rate == 0 && !c.jump,
          "capture did not isolate zero command and single forward edge");
    c = get(660, 3000000000LL);
    check(c.height_capture.stage == 1 && !c.height_capture.transitioning &&
              std::abs(c.leg_length + (0.06f - 0.02352f) - .20f) < 1e-6f,
          "three-second height ramp or held edge broken");
    c = get(660, 22000000000LL);
    check(c.height_capture.hold_ready, "22-second hold flag missing");
    for (unsigned stage = 2; stage <= 4; ++stage) {
        get(0);
        c = get(660);
        check(c.height_capture.stage == stage, "center then forward did not advance once");
        c = get(660, 3000000000LL);
        check(c.height_capture.stage == stage, "holding stick skipped stages");
    }
    get(0);
    c = get(660);
    check(c.height_capture.stage == 4 && std::abs(c.height_capture.target_m - .26f) < 1e-6f,
          "final height wrapped or exceeded 0.26");
    rc.s1 = 2;
    c = get(0);
    check(!c.height_capture.active && !c.output_permitted, "left-down did not stop capture");
    rc.s1 = 1;
    c = get(0);
    check(c.height_capture.stage == 0, "new capture did not reset first stage");
    check(!input.request(now + config.serial_timeout_ns + 1, true, true).operator_enabled,
          "capture bypassed RC freshness");
}

int main() {
    try {
        identity();
        serial_protocol_path();
        mapping_and_cadence();
        standalone_enable_and_stop();
        lqr_actions();
        compensation_mode();
        switch_debounce();
        walk_comparison_switches();
        ch5_debounce();
        ch5_height_levels();
        restored_normal_rl_commands();
        late_send_and_enable_barriers();
        per_hip_recovery();
        final_output_deadlines();
        coalesced_motor_fault();
        imu_counter_continuity();
        static_height_capture_steps();
        std::cout << "PASS real protocol bytes -> live inputs -> safety -> LQR -> motor frames\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
