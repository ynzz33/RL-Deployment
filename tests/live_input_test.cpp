// 验证反馈时间、遥控释放和 IMU 计数连续性。
#include "runtime/live_input.hpp"
#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include "io/can/device_identity.hpp"
#include "hi229.hpp"
#include "dr16.hpp"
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
    check(!input.request(base, true, true).operator_enabled,
          "startup engaged switch cannot authorize without observed DOWN");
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
    fill(input, base + 204500000, 4);
    input.remote(remote, base + 204500000);
    result = core.tick(input.snapshot(base + 204500000), input.request(base + 204500000, true, true));
    check(!result.permit && result.fault_latched,
          "restored RC packets in engaged position cannot automatically resume control");
    check(!input.request(base + 204000000, false, true).output_permitted, "unverified RC never authorizes");
    // 新的明确关闭沿丢弃不可信的旧编码器连续性。
    remote.s1 = 2;
    input.remote(remote, base + 205000000);
    core.tick(input.snapshot(base + 205000000), input.request(base + 205000000, true, true));
    fill(input, base + 206000000, 4);
    remote.s1 = 3;
    input.remote(remote, base + 207000000);
    result = core.tick(input.snapshot(base + 207000000), input.request(base + 207000000, true, true));
    check(result.enable_requested && !result.permit,
          "rearm after deadline requires new post-request DM status");
    input.begin_enable();
    fill(input, base + 208000000, 5);
    input.remote(remote, base + 208000000);
    result = core.tick(input.snapshot(base + 208000000), input.request(base + 208000000, true, true));
    for (unsigned i = 1; i <= 60 && !result.candidate.valid; ++i) {
        const auto time = base + 208000000 + int64_t(i) * 1000000;
        result = core.tick(input.snapshot(time), input.request(time, true, true));
    }
    check(result.permit && result.candidate.valid,
          "operator release reseeds pure-math feedback without auto-recovery");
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

int main() {
    try {
        identity();
        serial_protocol_path();
        mapping_and_cadence();
        late_send_and_enable_barriers();
        final_output_deadlines();
        coalesced_motor_fault();
        imu_counter_continuity();
        std::cout << "PASS real protocol bytes -> live inputs -> safety -> LQR -> motor frames\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
