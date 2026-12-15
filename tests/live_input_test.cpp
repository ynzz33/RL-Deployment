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

void mapping_and_cadence() {
    LiveInput input;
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
    for (unsigned i = 1; i <= 200; ++i) {
        const auto time = base + 204500000 + int64_t(i) * 1000000;
        fill(input, time, i + 4);
        input.remote(remote, time);
        result = core.tick(input.snapshot(time), input.request(time, true, true));
        if (i < 200)
            check(!result.enable_requested && !result.permit, "recovering data cannot bypass stability time");
    }
    check(result.enable_requested && !result.permit,
          "rearm after deadline requires new post-request DM status");
    input.begin_enable();
    fill(input, base + 406000000, 205);
    input.remote(remote, base + 406000000);
    result = core.tick(input.snapshot(base + 406000000), input.request(base + 406000000, true, true));
    for (unsigned i = 1; i <= 60 && !result.candidate.valid; ++i) {
        const auto time = base + 406000000 + int64_t(i) * 1000000;
        result = core.tick(input.snapshot(time), input.request(time, true, true));
    }
    check(result.permit && result.candidate.valid,
          "held engaged switch resumes after stable data and new hip confirmations");
}

void standalone_enable_and_stop() {
    constexpr int64_t ms = 1000000;
    LiveInput input;
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    Dr16Sample remote{};
    remote.s1 = 3;
    remote.s2 = 2;
    fill(input, base);
    input.remote(remote, base);
    check(input.request(base, true, true).prearm_only, "left middle selects standalone enable on startup");

    remote.s1 = 2;
    input.remote(remote, base + ms);
    core.tick(input.snapshot(base + ms), input.request(base + ms, true, true));
    remote.s1 = 3;
    input.remote(remote, base + 2 * ms);
    check(!input.request(base + 2 * ms, false, true).prearm_only, "standalone enable requires verified RC");
    auto command = input.request(base + 2 * ms, true, true);
    check(command.prearm_only && !command.operator_enabled && !command.output_permitted,
          "left middle/right down separates enable from torque");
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
    for (int64_t time = base + 226 * ms; time <= base + 285 * ms && !result.candidate.valid; time += ms)
        result = core.tick(input.snapshot(time), input.request(time, true, true));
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
    LiveInput input;
    ChassisControl core;
    MotorOutput output;
    Sender sender;
    Dr16Sample remote{};
    remote.s1 = 3;
    remote.s2 = 1;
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
          "left middle/right up restores compensation only");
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
                                         -ChassisCalibration::hip_torque_max,
                                         ChassisCalibration::hip_torque_max);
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

void restored_normal_rl_commands() {
    LiveInput input;
    Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    input.remote(rc, base);
    input.request(base, true, true);
    input.reset_leg_length(0.30f);
    rc.s1 = 1;
    rc.channels[1] = 400;
    rc.channels[2] = -400;
    input.remote(rc, base + 10000000);
    const auto walk = input.request(base + 10000000, true, true);
    check(walk.mode == Mode::Rl && walk.velocity > 0 && walk.yaw_rate > 0 &&
              std::abs(walk.leg_length - 0.30f) < 1e-6f && !walk.jump_policy_standby,
          "normal walk travel commands and manually selected height restored");
    rc.s2 = 1;
    rc.channels[3] = 400;
    rc.channels[0] = -400;
    input.remote(rc, base + 20000000);
    const auto jump = input.request(base + 20000000, true, true);
    check(jump.mode == Mode::Rl && jump.jump_policy_standby && jump.jump &&
              std::abs(jump.leg_length - 0.30f) < 1e-6f,
          "original dual-switch jump standby and stick trigger restored");

    ChassisConfig cfg;
    cfg.down_observe = true;
    LiveInput observer(cfg);
    observer.reset_leg_length(.30f);
    observer.remote(rc, base);
    auto down = observer.request(base, true, true);
    check(down.down_observe && down.mode == Mode::Rl && !down.jump && !down.jump_policy_standby &&
              down.velocity == 1.8f && down.operator_vx_unclipped == walk.velocity && down.yaw_rate == walk.yaw_rate &&
              down.leg_length == walk.leg_length,
          "Down observer must bypass Jump and cap only the forward target");
    rc.channels[1] = 660;
    observer.reset_leg_length(.33f);
    observer.remote(rc, base + 1000000);
    down = observer.request(base + 1000000, true, true);
    check(down.velocity == 1.8f && down.operator_vx_unclipped == 3.f &&
          down.down_height_command == .30f && down.down_target_ready, "full target without measured speed");
    rc.channels[1] = 330;
    observer.reset_leg_length(.26352f);
    observer.remote(rc, base + 2000000);
    check(observer.request(base + 2000000, true, true).down_target_ready, "lower target boundary");
    rc.channels[1] = 329;
    observer.remote(rc, base + 3000000);
    check(!observer.request(base + 3000000, true, true).down_target_ready, "low command accepted");
    rc.channels[1] = 660;
    observer.reset_leg_length(.22f);
    observer.remote(rc, base + 4000000);
    check(!observer.request(base + 4000000, true, true).down_target_ready, "low height accepted");
    rc.s2 = 3;
    observer.remote(rc, base + 10000000);
    const auto normal = observer.request(base + 10000000, true, true);
    check(!normal.down_observe && !normal.down_target_ready && normal.velocity == 3.f,
          "right-middle must end observation and restore ordinary Walk command");
    rc.s1 = 2;
    observer.remote(rc, base + 20000000);
    check(!observer.request(base + 20000000, true, true).output_permitted, "down observer bypassed disarm");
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
    check(input.output_status(base + 201000000, false) == Status::Running,
          "final output guard allows exact 200ms boundary");
    check(input.output_status(base + 201000001, false) == Status::RemoteTimeout,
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
        const int64_t now = base + 201000001;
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
    Dr16Sample rc{};
    rc.s1 = 2;
    rc.s2 = 3;
    input.remote(rc, base + 104000000);
    fill(input, base + 105000000, 2);
    check(!input.snapshot(base + 105000000).hip_fault_confirmed,
          "fresh explicit remote release resets the motor fault event");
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
    ChassisConfig config;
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
        compensation_mode();
        restored_normal_rl_commands();
        late_send_and_enable_barriers();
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
