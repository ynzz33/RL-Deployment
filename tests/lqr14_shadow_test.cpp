// 主机替身。只向内存保存电机帧，不打开设备。
#include "control/lqr/lqr14_normal.hpp"
#include "diagnostics/lqr14_recorder.hpp"
#include "runtime/control_loop.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace direct::control;

namespace {
void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

struct NewFile {
    explicit NewFile(const char* tail)
        : path("shadow_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
               tail) {
    }

    ~NewFile() {
        std::remove(path.c_str());
    }

    std::string path;
};

// 无 MATLAB 的构建也能运行隔离测试。线性假表仅用于接口检查，绝不用于评价控制效果。
void fixture(const std::string& path) {
    const uint32_t count = 45 + 2 * 6561 * 84;
    std::vector<double> payload(count);
    const double params[] = {.001, 4.79, 40., .25, .125, 1.,    .65,  1.05, .65,  .2,
                             5.5,  2.29, .25, .10, .03,  .18,   1.75, 1.24, 1.62, .37,
                             .025, .010, .32, .98, .016, -.065, .081, .235};
    std::copy(std::begin(params), std::end(params), payload.begin());
    std::fill_n(payload.begin() + 28, 17, 110.);
    for (unsigned j = 0; j < 6561 * 2; ++j) {
        auto* g = payload.data() + 45 + 84 * j;
        g[18] = 1.;
        g[19] = -1.;
        g[6] = 1. + double(j % 9);
        g[7] = 1. + double((j / 9) % 9);
        g[12] = 1.;
        g[13] = -1.;
    }
    uint32_t crc = ~uint32_t{0};
    const auto* bytes = reinterpret_cast<const unsigned char*>(payload.data());
    for (std::size_t i = 0; i < count * sizeof(double); ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
    }
    crc = ~crc;
    std::ofstream file(path, std::ios::binary);
    file.write("WL14R301", 8);
    file.write(reinterpret_cast<const char*>(&count), 4);
    file.write(reinterpret_cast<const char*>(&crc), 4);
    file.write(reinterpret_cast<const char*>(bytes), count * sizeof(double));
    check(bool(file), "cannot write test table");
}

void numeric(const std::string& path, bool synthetic) {
    std::ifstream stream(path, std::ios::binary);
    lqr14::Bank bank(stream);
    bool blocked = false;
    try {
        ChassisControl invalid({}, bank);
    } catch (const std::invalid_argument&) {
        blocked = true;
    }
    check(blocked, "a shadow fixture was accepted for live feedback");
    lqr14::Shadow a(bank), b(bank);
    lqr14::Input in;
    in.length = {.23, .23};
    in.reference = in.length;
    in.x[12] = in.lengthCommand = .23;
    in.x[1] = .015;
    const auto initial = a.step(in);
    check(initial.phase == lqr14::Phase::Hold && initial.relative == .001 * .015, "initial lock");
    for (int i = 0; i < 200; ++i)
        a.step(in);
    check(a.step(in).relative > .002 && b.step(in).relative == initial.relative, "shared integrator");
    in.speed = .5;
    const auto drive = a.step(in);
    check(drive.phase == lqr14::Phase::Drive && drive.relative == 0 && drive.integral == 0, "resume reset");
    in.speed = 0.;
    in.x[1] = 1.;
    check(a.step(in).phase == lqr14::Phase::Brake, "brake");
    in.x[1] = .06;
    for (int i = 0; i < 180; ++i)
        check(a.step(in).phase == lqr14::Phase::Brake, "early lock");
    check(a.step(in).phase == lqr14::Phase::Hold, "timeout lock");
    in.x[2] = std::numeric_limits<double>::quiet_NaN();
    check(a.step(in).phase == lqr14::Phase::Invalid, "non-finite input accepted");
    in.x[2] = 0;
    in.x[1] = .015;
    check(a.step(in).raw == initial.raw, "invalid input retained lock memory");
    in.length[1] = .345;
    in.x[6] = .405;
    check(a.step(in).outsideGrid && in.length[1] == .345, "table range must not change geometry");
    in.length[1] = .245;
    in.x[6] = 0;
    in.spring[0] = 100.;
    in.gravity[3] = -110.;
    in.speed = .5;
    const auto limit = a.step(in);
    check(limit.hipLimited && limit.hips[0] == 40 && limit.hips[3] == -40, "hip limits");
    if (synthetic) {
        check(std::abs(limit.raw[0] - 5. * .485) < 1e-10, "left length axis");
        check(std::abs(limit.raw[1] - 5.75 * .485) < 1e-10, "right interpolation");
    }
    std::ifstream raw(path, std::ios::binary);
    std::ostringstream bytes;
    bytes << raw.rdbuf();
    auto data = bytes.str();
    const auto rejected = [](const std::string& damaged) {
        std::istringstream file(damaged);
        try {
            lqr14::Bank bad(file);
        } catch (const std::runtime_error&) {
            return true;
        }
        return false;
    };
    check(rejected(data.substr(0, 24)), "truncated table accepted");
    check(rejected(data + "x"), "extra table bytes accepted");
    data.back() ^= 1;
    check(rejected(data), "corrupt page accepted");
}

FeedbackFrame feedback(int64_t now) {
    FeedbackFrame f{};
    f.now_ns = f.imu_received_ns = f.remote_received_ns = now;
    f.hip_position = {-.4f, .4f, -.4f, .4f};
    f.wheel_velocity = {.2f, .2f};
    f.motor_received_ns.fill(now);
    f.imu.quaternion = {1, 0, 0, 0};
    f.imu.acc_g = {0, 0, 1};
    f.remote_valid = f.motors_valid = f.hips_enabled = f.imu_valid = true;
    return f;
}

ControlRequest command() {
    ControlRequest r{};
    r.mode = Mode::Lqr;
    r.operator_enabled = r.output_permitted = r.normal_balance = true;
    r.leg_length = .23f;
    return r;
}

struct Sender : MotorSender {
    std::vector<MotorFrame> sent;
    bool failNext = false;

    bool send(const MotorFrame& frame) noexcept override {
        sent.push_back(frame);
        const bool ok = !failNext;
        failNext = false;
        return ok;
    }
};

void compareFrames(const Sender& a, const Sender& b) {
    check(a.sent.size() == b.sent.size() && !a.sent.empty(), "shadow altered number of frames");
    for (std::size_t i = 0; i < a.sent.size(); ++i)
        check(a.sent[i].id == b.sent[i].id && a.sent[i].bus == b.sent[i].bus &&
                  a.sent[i].data == b.sent[i].data,
              "shadow altered encoded motor frame");
}

std::vector<std::string> split(const std::string& line) {
    std::istringstream s(line);
    std::string value;
    std::vector<std::string> fields;
    while (std::getline(s, value, ','))
        fields.push_back(value);
    return fields;
}

// 纵向历史只属于当前接地片段。正反向都检查短暂过零、锁点、转向和重新投入。
void parking_logic() {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::Longitudinal state;
        lqr14::Input in{};
        in.x[1] = sign * 2.;
        in.speed = in.target[1] = sign;
        state.prepare(in);
        check(in.phase == Phase::Drive && in.velocityWeight == 1. && in.x[0] == 0., "drive changed");
        in.speed = in.target[1] = 0.;
        for (int i = 1; i <= 200; ++i) {
            state.prepare(in);
            const double extra = (in.velocityWeight - 1.) * std::abs(in.x[1]);
            check(in.phase == Phase::Brake && in.x[0] == 0. && in.target[0] == 0. && in.target[1] == 0. &&
                      std::abs(extra - std::min(.01 * i, .135)) < 1e-12,
                  "brake reference or slew");
        }
        in.x[1] = sign * .04;
        for (int i = 0; i < 49; ++i)
            state.prepare(in);
        check(in.phase == Phase::Brake && std::abs(in.velocityWeight - 1.15) < 1e-12,
              "early capture or wrong low-speed brake weight");
        in.x[1] = -sign * .12;
        state.prepare(in);
        in.x[1] = -sign * .02;
        in.x[4] = .19; // 原腿角门槛不能冻结新位置。
        for (int i = 0; i < 50; ++i) {
            state.prepare(in);
            check(in.phase == (i == 49 ? Phase::Hold : Phase::Brake) && in.x[0] == 0.,
                  "capture did not restart at current position");
        }
        in.x[1] = sign * .25;
        state.prepare(in);
        check(in.phase == Phase::Hold && std::abs(in.x[0] - sign * .00025) < 1e-12,
              "locked displacement frozen");
        in.yawRate = in.target[3] = sign;
        state.prepare(in);
        check(in.phase == Phase::Drive && in.x[0] == 0. && in.velocityWeight == 1., "turn kept old origin");
        in.yawRate = in.target[3] = 0.;
        state.prepare(in);
        check(in.phase == Phase::Brake && in.x[0] == 0., "turn release");
        state.reset();
        state.prepare(in);
        check(in.x[0] == 0. && in.velocityWeight == 1., "re-entry retained extra braking");
    }
}

void speed_and_hold(const lqr14::Bank& bank) {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::Parking parking;
        lqr14::Input in{};
        in.length = {.15, .15};
        in.speed = sign * 4.;
        for (unsigned k = 1; k <= 31; ++k) {
            parking.prepare(in);
            check(in.speedPlan == sign * 3. && std::abs(in.target[1] - sign * std::min(.10 * k, 3.)) < 1e-11,
                  "target limit or ramp");
        }
        in.x[1] = sign * 2.;
        in.speed = -3. * sign;
        parking.prepare(in);
        check(in.speedPlan == -2. * sign && std::abs(in.target[1] - sign * 2.90) < 1e-11, "reverse window");
        for (int i = 0; i < 100; ++i)
            parking.prepare(in);
        check(in.target[1] == -2. * sign && in.phase == Phase::Drive, "window did not settle");
        in.x[1] = -sign * 1.5;
        in.speed = 0.;
        in.x[5] = 12.;
        parking.prepare(in);
        check(in.phase == Phase::Brake && std::abs(in.speedPlan + sign * .85) < 1e-12 &&
                  std::abs(in.target[1] + sign * 1.90) < 1e-12, "predictive brake window");
        in.x[5] = 0.;
        parking.prepare(in);
        check(std::abs(in.speedPlan + sign * .60) < 1e-12 && std::abs(in.target[1] + sign * 1.80) < 1e-12,
              "brake window did not relax");
        in.x[1] = 0.;
        for (int i = 0; i < 17; ++i) {
            parking.prepare(in);
            check(in.phase == Phase::Brake && in.x[0] == 0., "locked during ramp");
        }
        for (int i = 0; i < 55; ++i)
            parking.prepare(in);
        check(in.target[1] == 0. && in.phase == Phase::Hold, "ramp did not hand over to hold");
        lqr14::Shadow controller(bank);
        in.relativeWheelSpeed = sign * .1;
        in.parkShare = 1.;
        const auto damped = controller.step(in);
        check(std::abs(damped.parkWheel + sign * .1) < 1e-12 &&
                  damped.raw[0] == damped.raw[1] && damped.raw[0] == damped.parkWheel, "common damping");
        in.relativeWheelSpeed = 10. * sign;
        check(std::abs(controller.step(in).parkWheel + sign * .30) < 1e-12, "park trim bound");
        in.relativeWheelSpeed = 0.;
        in.x[5] = in.x[7] = .05;
        const auto softened = controller.step(in);
        in.parkShare = 0.;
        const auto full = controller.step(in);
        check(std::abs(softened.parkWheel) > 1e-6 &&
                  std::abs(softened.raw[0] + softened.raw[1] - .8 * (full.raw[0] + full.raw[1])) < 1e-10 &&
                  std::abs(softened.raw[0] - softened.raw[1] - full.raw[0] + full.raw[1]) < 1e-10,
              "low-leg common rate reduction");
        in.parkShare = 1.;
        in.speed = .005 * sign;
        parking.prepare(in);
        check(in.target[1] == in.speed && controller.step(in).parkWheel == 0., "tiny input or hold release");
        parking.reset();
        in.speed = 0.;
        parking.prepare(in);
        check(in.target[1] == 0. && in.phase == Phase::Brake, "stale ramp on re-entry");
    }
}

// 按实车顺序生成驾驶参考、更新停车、再把确认的航向交给下一拍。
void parking_heading(const lqr14::Bank& bank) {
    using lqr14::Phase;
    const auto angle = [](double a) { return std::atan2(std::sin(a), std::cos(a)); };
    lqr14::Shadow control(bank);
    for (double sign : {-1., 1.}) {
        lqr14::Parking state;
        const double start = sign * 3.12, release = -start;
        double anchor = start;
        auto tick = [&](double cmd, double turn, double yaw, double rate, double speed) {
            lqr14::Input in{};
            in.length = in.reference = {.235, .235};
            in.x[12] = in.target[12] = in.lengthCommand = .235;
            in.x[1] = speed;
            in.x[2] = yaw;
            in.x[3] = rate;
            in.speed = in.target[1] = cmd;
            in.yawRate = in.target[3] = turn;
            if (turn != 0.)
                anchor = yaw;
            in.target[2] = anchor;
            in.guardActive = true;
            in.yawLimit = 1.5;
            state.prepare(in);
            if (in.yawCaptured)
                anchor = in.yawAnchor;
            else
                check(in.yawReturnRate == 0., "yaw correction outside confirmed parking");
            check(in.speed == cmd && std::abs(in.target[1]) <= 3. && in.yawRate == turn && in.target[3] == turn &&
                      in.target[0] == 0., "parking altered driver or position reference");
            return in;
        };

        for (int i = 0; i < 100; ++i) {
            const auto in = tick(0., 0., release, 0., 0.);
            check(in.target[2] == start && in.yawRateWeight == 1. && !in.yawCaptured, "startup recapture");
        }
        auto in = tick(sign, 3. * sign, start, .4 * sign, .8 * sign);
        const auto turn = control.step(in);
        check(turn.yawScale == .5 && turn.yawError == 0. && turn.yawRateError == in.x[3] - sign * 1.5,
              "turn budget changed");
        in = tick(sign, 0., start, sign, .8 * sign);
        check(in.phase == Phase::Drive && in.target[2] == start && in.yawRateWeight == 1.,
              "steering release while travelling changed");
        for (int k = 1; k <= 80; ++k) {
            in = tick(0., 0., release, sign, .8 * sign);
            const auto cmd = control.step(in);
            const double shift = in.target[2] - start;
            check(std::abs(shift - angle(release - start) * k / 300.) < 1e-12 &&
                      std::abs(in.yawRateWeight - (1. + .30 * std::min(k, 50) / 50.)) < 1e-12 &&
                      cmd.yawRateError == sign * in.yawRateWeight && cmd.yawScale == 1. &&
                      std::abs(cmd.yawError - angle(release - in.target[2])) < 1e-12,
                  "wrapped heading or brake weight");
        }
        const double shift = in.target[2] - start;
        for (int k = 1; k <= 50; ++k) {
            in = tick(-sign, 0., release, sign, .8 * sign);
            check(std::abs(in.target[2] - start - shift * (50 - k) / 50.) < 1e-12 &&
                      in.yawRateWeight == 1. && !in.yawCaptured && in.yawAnchor == start,
                  "brief neutral changed permanent reference");
        }
        // 低速换向经过 80 ms 双回中，已经满足低速判据，但航向交接尚未完成。
        for (int i = 0; i < 80; ++i) {
            in = tick(0., 0., release, 0., 0.);
            check(!in.yawCaptured && in.yawAnchor == start, "brief pause replaced heading");
        }
        for (int i = 0; i < 50; ++i)
            in = tick(sign, 0., release, 0., .2);
        check(in.target[2] == start && in.yawAnchor == start, "aborted capture leaked into driving");
        // 已锁位置但仍在转，偏航必须独立累计 30 拍，速率尖峰重新计数。
        // 先让 1 m/s 参考回零，再累计 50 拍低速。
        for (int i = 0; i < 110; ++i)
            in = tick(0., 0., release, .11 * sign, .01);
        check(in.phase == Phase::Hold && !in.yawCaptured, "longitudinal hold triggered early yaw capture");
        for (int i = 0; i < 29; ++i)
            in = tick(0., 0., release, 0., .2);
        check(in.phase == Phase::Hold && !in.yawCaptured && in.x[0] > 0., "premature heading capture");
        in = tick(0., 0., release, .11 * sign, 0.);
        for (int i = 0; i < 29; ++i)
            in = tick(0., 0., release, .10 * sign, 0.);
        check(!in.yawCaptured, "yaw lock did not restart after rate spike");
        const double locked = release + sign * .20;
        in = tick(0., 0., locked, .10 * sign, .2);
        for (int i = 1; i < 50; ++i) {
            check(!in.yawCaptured && anchor == start, "heading committed before handover");
            in = tick(0., 0., locked + sign * .01, 0., .2);
        }
        check(in.yawCaptured && std::abs(angle(anchor - locked)) < 1e-12 && in.target[2] == anchor,
              "did not retain sampled heading");
        const double saved = anchor;
        // 越过接入与驻车渐进区，检查完整回正量，不改变已采样的参考航向。
        for (int i = 0; i < 1320; ++i) {
            in = tick(0., 0., start, i < 50 ? sign : 0., i < 50 ? -.2 : 0.);
            check(in.yawCaptured && in.yawAnchor == saved, "disturbance moved parking heading");
        }
        const auto held = control.step(in);
        // 0.235 m 对应 11/24 的长腿追加量。
        constexpr double lengthShare = 11. / 24.;
        check(in.target[2] == saved && std::abs(held.yawError) > .2 &&
                  std::abs(in.yawRateWeight - (4.30 + 5.2 * lengthShare)) < 1e-12 &&
                  std::abs(in.yawReturnRate + held.yawError + std::copysign(.18 + .4 * lengthShare, held.yawError)) < 1e-12 &&
                  held.yawRateError == -in.yawReturnRate, "disturbance not opposed");
        in.yawLimit = .05;
        const auto budget = control.step(in);
        check(budget.yawScale > 0. && budget.yawScale < 1. &&
                  budget.yawRateError == held.yawRateError * budget.yawScale &&
                  budget.yawError == held.yawError * budget.yawScale, "parking bypassed yaw budget");
        in = tick(sign, 0., start, 0., 0.);
        check(in.target[2] == saved && !in.yawCaptured && in.yawRateWeight == 1., "stale restart heading");
        for (int i = 0; i < 12; ++i)
            in = tick(0., 0., start, sign, .2);
        in = tick(0., -sign, release, sign, 0.);
        check(in.target[2] == release && in.yawRateWeight == 1. && in.phase == Phase::Drive,
              "active turn did not cancel parking");
        for (int i = 0; i < 29; ++i)
            in = tick(sign, 0., locked, 0., .7 * sign);
        check(in.target[2] == locked && !in.yawCaptured, "coasting turn pulled toward stale anchor");
        in = tick(sign, 0., locked, 0., .7 * sign);
        check(in.yawCaptured && in.yawAnchor == locked && in.phase == Phase::Drive, "moving yaw capture");
        in = tick(0., sign, start, sign, .7 * sign);
        for (int i = 0; i < 120; ++i)
            in = tick(0., 0., release, 0., .7 * sign);
        check(in.yawCaptured && in.phase == Phase::Brake && std::abs(angle(anchor - release)) < 1e-12,
              "yaw capture waited for longitudinal stop");
        state.reset();
        anchor = start;
        in = tick(0., 0., release, sign, 0.);
        check(!in.yawCaptured && in.yawRateWeight == 1. && in.target[2] == start, "reset retained heading");
    }
}

void air_swing(const lqr14::Bank& bank) {
    lqr14::Input in{};
    in.length = {.342, .24};
    in.x[4] = .115;
    in.x[5] = -.34;
    in.x[6] = -.088;
    in.x[7] = .20;
    lqr14::Shadow full(bank);
    const auto y = full.step(in);
    check(y.outsideGrid && in.length[0] == .342 && y.phase != lqr14::Phase::Invalid,
          "table clipping changed measured length");
    // 飞行只保留同一联合表的腿摆部分，改变其它状态不能改变两侧摆矩。
    in.x[0] = .35;
    in.x[1] = 1.3;
    in.x[8] = -.25;
    in.x[10] = .06;
    in.x[12] = .34;
    float tp[2]{};
    for (const double limit : {.2, 40.}) {
        check(bank.airSwing(in, limit, tp), "invalid air command");
        for (unsigned j = 0; j < 2; ++j)
            check(tp[j] == float(std::clamp(y.swing[j], -limit, limit)), "air sign, gain or limit");
    }
}

// 无反馈误差时两侧原始轴力必须独立通过，髋电机限矩仍然有效。
void axial_range(const lqr14::Bank& bank) {
    lqr14::Shadow controller(bank);
    lqr14::Input in{};
    in.phase = lqr14::Phase::Hold;
    in.length = {.345, .24};
    in.forceMap = {-.12, .12, -.13, .13};
    in.torqueMap.fill(-.5);
    for (double force : {-350., -180., -10.01, -10., -9.99, 0., 180., 350.}) {
        in.support = {force, 100.};
        const auto y = controller.step(in);
        check(y.phase == in.phase && y.outsideGrid && !y.floor, "joint axial flags");
        check(y.axial == in.support && y.hips[2] == -13. && y.hips[3] == 13., "axial cross-talk");
        check(y.hips[0] == std::clamp(-.12 * force, -40., 40.) && y.hips[1] == -y.hips[0] &&
                  y.hipLimited == (std::abs(.12 * force) > 40.), "independent hip limit");
    }
}

// 只用双回中锁点后的状态检查交接与频响，速度单位 m/s，偏航速度 rad/s。
void parked_settling(const lqr14::Bank& bank) {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::Parking park;
        lqr14::Shadow loop(bank);
        lqr14::Input in{};
        in.length = in.reference = {.235, .235};
        in.x[12] = in.target[12] = .235;
        auto tick = [&](double drive, double v, double w, int conflict = 0) {
            in.speed = drive;
            in.x[1] = v;
            in.x[3] = w;
            park.prepare(in);
            auto y = loop.step(in);
            check(y.phase != Phase::Invalid && !y.wheelLimited && !y.hipLimited, "invalid parking fixture");
            y.wheelLimited = conflict == 1;
            y.hipLimited = conflict == 2;
            park.commit(y);
        };
        for (int i = 0; i < 650; ++i)
            tick(.1 * sign, .2 * sign, 0.);
        for (int i = 0; i < 240; ++i)
            tick(0., .2 * sign, 0.);
        for (int i = 0; i < 49; ++i)
            tick(0., 0., 0.);
        const double carry = in.stopBias;
        check(in.phase == Phase::Brake && carry * sign > .05, "missing brake integral");
        tick(0., 0., 0.);
        check(in.phase == Phase::Hold && in.stopBias == carry, "step in bias at capture");
        double first = 0., second = 0.;
        for (int i = 1; i <= 1100; ++i) {
            const int age = i + 1;
            const bool pulse = age == 400 || age == 750 || age == 1100;
            in.x[9] = pulse ? sign * .3 : 0.;
            first += .04 * (.20 * in.x[9] - first);
            second += .04 * (first - second);
            tick(0., 0., 0.);
            const double expected = carry * (1. - .20 * std::min(i, 200) / 200.);
            check(std::abs(in.stopBias - expected) < 1e-12, "brake bias not transferred gradually");
            if (pulse) {
                const double fast = age == 400 ? 0. : age == 750 ? .0225 : .045;
                const double gain = 4. + (age == 400 ? 0. : age == 750 ? .5 : 1.) * 11. / 24.;
                check(std::abs(in.stopDamping - gain * second - sign * fast) < 1e-10,
                      "parking pitch correction onset, ramp or cap");
            }
        }
        in.x[9] = 0.;

        // 附加阻尼不允许在实测反向后继续沿旧方向出力，恒定同向时才全量介入。
        for (int i = 0; i < 800; ++i)
            tick(0., 0., .08 * sign);
        check(std::abs(in.yawRateWeight - (4.30 + 5.2 * 11. / 24.)) < 1e-10, "steady parking yaw damping");
        tick(0., .02 * sign, -.08 * sign, 1);
        check(std::abs(in.yawRateWeight - 1.90) < 1e-12 && !in.yawReturnRate, "stale yaw rate after reversal");
        const double frozen = in.stopBias;
        tick(0., .02 * sign, 0., 2);
        check(in.stopBias == frozen, "park wheel conflict integrated");
        tick(0., .02 * sign, 0.);
        check(in.stopBias == frozen, "park hip conflict integrated");
        tick(0., 0., 0.);
        check((in.stopBias - frozen) * sign > 0., "new parking integral was erased");
        tick(sign, .03 * sign, .1 * sign);
        check(in.phase == Phase::Drive && !in.stopDamping && !in.stopBias && in.yawRateWeight == 1.,
              "first driver tick retained parking feedback");
        for (int i = 0; i < 50; ++i)
            tick(0., 0., 0.);
        check(in.phase == Phase::Hold && !in.stopDamping && !in.stopBias, "stale filter after quick release");

        // 零均值正弦只激励低速列。去掉已知位置项，和 H17 的 4 倍低速反馈比幅值。
        constexpr double position = 5. + .5 * 11. / 24.;
        constexpr double speedGain = 4. + 11. / 24.;
        for (double hz : {.5, 10., 12., 15.}) {
            double measured = 0., previous = 0.;
            for (int i = 0; i < 4000; ++i) {
                const double v = sign * .012 * std::sin(2. * std::acos(-1.) * hz * .001 * i);
                tick(0., v, 0.);
                if (i >= 2000) {
                    const double response = in.stopDamping - position * in.x[0];
                    const double old = 4. * v / (1. + std::pow(v / .45, 4.));
                    measured += response * response;
                    previous += old * old;
                }
            }
            const double ratio = std::sqrt(measured / previous);
            check(hz < 1. ? ratio > 1.33 && ratio < 1.38 : ratio < .55, "parking velocity band separation");
        }

        // 俯仰修正只作用于驻车附加反馈，不改写原速度、积分、俯仰速率及其参考。
        in.x[9] = sign * .05;
        const double pos = in.x[0];
        for (int i = 0; i < 800; ++i)
            tick(0., 0., 0.);
        check(std::abs(in.stopDamping - position * pos - sign * .01 * speedGain) < 1e-10 && in.x[0] == pos &&
                  in.x[1] == 0. && in.x[9] == sign * .05 && !in.target[1], "pitch correction leaked into state");
        tick(0., 0., 0.);
        const double atRest = in.stopBias;
        tick(0., 0., 0.);
        check(in.stopBias == atRest, "integrated pitch into speed bias");
        tick(.1 * sign, .2 * sign, 0.);
        tick(0., .2 * sign, 0.);
        const double brakeSlow = .2 / (1. + std::pow(.2 / .45, 4.));
        check(in.phase == Phase::Brake && !in.stopBias &&
                  std::abs(in.stopDamping - sign * .02 * brakeSlow) < 1e-12, "hold filter leaked into brake");
        park.reset();
        for (int i = 0; i < 650; ++i)
            tick(.1 * sign, .2 * sign, 0.);
        in.x[9] = 0.;
        for (int i = 0; i < 1200; ++i) {
            tick(0., 0., 0.);
            check(!in.stopDamping && !in.stopBias, "pitch correction survived reset");
        }
    }
}

// 使用同一位置和航向锁点扫过两腿的实测长度，单独检查回正、阻尼与预算。
void parked_heading_schedule(const lqr14::Bank& bank) {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::Parking park;
        lqr14::Shadow feedback(bank);
        lqr14::Input in{};
        const double anchor = sign * (std::acos(-1.) - .01);
        in.guardActive = true;
        in.yawLimit = 5.;
        auto tick = [&](double left, double right, double error, double rate, double drive = 0.) {
            in.length = {left, right};
            in.reference = {.235, .235};
            in.lengthCommand = .235;
            in.x[12] = in.target[12] = .235;
            in.speed = drive;
            in.x[2] = std::remainder(anchor + error, 2. * std::acos(-1.));
            in.x[3] = rate;
            in.target[2] = anchor;
            park.prepare(in);
            auto y = feedback.step(in);
            check(y.phase != Phase::Invalid && in.length[0] == left && in.length[1] == right,
                  "parking altered geometry");
            park.commit(y);
            return y;
        };
        for (int k = 0; k < 650; ++k)
            tick(.27, .27, 0., 0., .1 * sign);
        for (int k = 0; k < 1200; ++k)
            tick(.27, .27, 0., 0.);
        check(in.phase == Phase::Hold && in.yawCaptured && in.yawAnchor == anchor, "no parked anchor");

        struct Point {
            double left, right, gain, cap, maxWeight;
        };
        const Point cases[] = {{.14, .14, 3., .18, 4.3}, {.17, .19, 3., .18, 4.3},
                               {.23, .25, 5., .38, 6.9}, {.27, .27, 6., .48, 8.2},
                               {.29, .31, 7., .58, 9.5}, {.36, .34, 7., .58, 9.5}};
        for (const auto& p : cases) {
            const auto small = tick(p.left, p.right, .02 * sign, 0.);
            check(std::abs(in.yawReturnRate + sign * .02 * (1. + p.gain)) < 1e-12 &&
                      std::abs(in.yawRateWeight - p.maxWeight) < 1e-12 &&
                      std::abs(small.yawError - sign * .02) < 1e-12, "parking length gain or wrap");
            tick(p.left, p.right, .23 * sign, 0.);
            check(std::abs(in.yawReturnRate + sign * (.23 + p.cap)) < 1e-12 && in.yawAnchor == anchor &&
                      in.target[2] == anchor && !in.stopBias && !in.stopDamping,
                  "parking length cap or reference");
        }
        for (int k = 0; k < 700; ++k)
            tick(.27, .27, .1 * sign, .05 * sign);
        check(std::abs(in.yawRateWeight - 8.2) < 1e-9, "steady aligned damping");
        in.yawLimit = .05;
        const auto reversed = tick(.27, .27, .1 * sign, -.05 * sign);
        check(std::abs(in.yawRateWeight - 1.9) < 1e-12 && reversed.yawScale < 1. &&
                  std::abs(reversed.yawRateError - (in.x[3] * 1.9 - reversed.yawScale * in.yawReturnRate)) < 1e-12,
              "reversal or yaw budget bypassed");
        tick(.27, .27, 0., 0., .1 * sign);
        check(in.phase == Phase::Drive && in.yawRateWeight == 1. && !in.yawReturnRate && !in.yawCaptured,
              "parking yaw feedback leaked into first drive tick");
    }
}

void parked_feedback(const lqr14::Bank& bank) {
    for (double sign : {-1., 1.}) {
        lqr14::Parking state;
        lqr14::Shadow loop(bank);
        lqr14::Input in{};
        in.length = in.reference = {.235, .235};
        in.x[12] = in.target[12] = .235;
        const auto tick = [&](double cmd, double speed, double yaw) {
            in.speed = cmd;
            in.x[1] = speed;
            in.x[2] = yaw;
            in.target[2] = 0.;
            state.prepare(in);
            auto y = loop.step(in);
            check(y.phase != lqr14::Phase::Invalid && std::abs(y.velocityError) <= 4., "parked speed bounds");
            state.commit(y);
        };
        for (int i = 0; i < 650; ++i)
            tick(.1 * sign, sign, 0.);
        for (int i = 0; i < 49; ++i)
            tick(0., 0., 0.);
        check(in.phase == lqr14::Phase::Brake && !in.stopDamping, "premature position assist");
        tick(0., 0., 0.);
        check(in.phase == lqr14::Phase::Hold && in.x[0] == 0., "park capture");
        for (int i = 2; i <= 200; ++i) {
            tick(0., .1 * sign, 0.);
            const double slow = .1 / (1. + std::pow(.1 / .45, 4.));
            const double neutralGain = std::min(1., (49 + i) / 100.);
            // 两个相同一阶低通串联的单位阶跃解析响应。
            const double filtered = slow * (1. - (1. + .04 * (i - 1)) * std::pow(.96, i - 1));
            const double extra = std::clamp(5. * std::abs(in.x[0]) + 4. * filtered - slow, -.45, .45);
            const double expected = neutralGain * (2. * slow + i / 200. * extra);
            check(std::abs(in.stopDamping * sign - expected) < 1e-10, "park blend or drift sign");
        }
        tick(0., 0., .04 * sign);
        constexpr double lengthShare = 11. / 24.;
        constexpr double extra = 2.8 * lengthShare;
        check(in.yawCaptured && std::abs(in.yawReturnRate + (.16 + .16 * lengthShare) * sign) < 1e-10 &&
                  std::abs(in.yawRateWeight - (1.9 + extra + 3.5 * .201)) < 1e-10, "small heading correction or damping");
        tick(0., 0., .2 * sign);
        check(in.yawCaptured && std::abs(in.yawReturnRate + (.38 + .4 * lengthShare) * sign) < 1e-10 &&
                  std::abs(in.yawRateWeight - (1.9 + extra + 3.5 * .202)) < 1e-10, "park yaw gain or cap");
        for (int i = 0; i < 220; ++i)
            tick(0., sign, .2 * sign);
        tick(0., 0., .2 * sign);
        check(std::abs(in.stopDamping - .45 * sign) < 1e-10, "park position cap");
        tick(sign, 0., 0.);
        check(!in.stopBias && !in.stopDamping && !in.yawReturnRate && in.yawRateWeight == 1. &&
                  in.x[0] == 0., "hold leaked into drive");
        // 快速再停车需重新计时，不能继承上一次的驻车位置或偏航阻尼。
        for (int i = 0; i < 50; ++i)
            tick(0., 0., 0.);
        check(in.phase == lqr14::Phase::Hold && in.x[0] == 0. && !in.stopDamping &&
                  in.yawRateWeight == 1.3, "hold history carried across short drive");
        for (int i = 2; i <= 1001; ++i) {
            tick(0., 0., 0.);
            if (in.yawCaptured) {
                const double gain = 1.3 + (.6 + extra) * std::min(1., i / 200.) + 3.5 * std::min(1., i / 1000.);
                check(std::abs(in.yawRateWeight - gain) < 1e-10, "yaw damping ramp boundary");
            }
        }
        check(in.yawCaptured && std::abs(in.yawRateWeight - (5.4 + extra)) < 1e-10, "yaw ramp never completed");
        state.reset();
        for (int i = 0; i < 1700; ++i)
            tick(0., 0., .2 * sign);
        check(!in.yawCaptured && !in.yawReturnRate && in.yawRateWeight == 1. && !in.stopDamping,
              "unsupported idle re-entry inherited Park7");
    }
}

// 未驾驶的 NORMAL 使用投入时航向。双支撑、低速、姿态、腿长斜坡和连续时长需同时满足。
void parking_after_recovery(const lqr14::Bank& bank) {
    for (double sign : {-1., 1.}) {
        lqr14::Parking park;
        lqr14::Shadow loop(bank);
        const double anchor = 3.10 * sign;
        auto tick = [&](bool supported, unsigned transient = 0, bool drive = false) {
            lqr14::Input in{};
            in.length = in.reference = {.27, .27};
            in.x[12] = in.target[12] = in.lengthCommand = .27;
            in.target[2] = anchor;
            in.x[2] = std::remainder(anchor + sign * .21, 2. * std::acos(-1.));
            in.guardActive = true;
            in.yawLimit = .35;
            if (drive)
                in.speed = sign;
            if (transient == 1) in.x[1] = .101 * sign;
            if (transient == 2) in.x[3] = .301 * sign;
            if (transient == 3) in.x[8] = .151 * sign;
            if (transient == 4) in.x[10] = .151 * sign;
            if (transient == 5) in.x[9] = .501 * sign;
            if (transient == 6) in.rate[1] = .011 * sign;
            if (transient == 7) in.x[4] = .151 * sign;
            if (transient == 8) in.x[6] = .151 * sign;
            park.prepare(in, supported);
            const auto y = loop.step(in);
            check(y.phase != lqr14::Phase::Invalid && y.yawScale > 0. && y.yawScale <= 1. &&
                      in.target[2] == anchor && in.yawAnchor == anchor, "startup heading moved");
            park.commit(y);
            return in;
        };
        // 完整交接在第 600 拍，稳定 250 拍的最后一拍为 849。
        for (int i = 0; i < 848; ++i)
            check(!tick(true).yawCaptured, "startup blend or stable dwell bypassed");
        check(tick(true).yawCaptured, "missed first qualified startup tick");
        park.reset();
        for (int i = 0; i < 900; ++i)
            check(!tick(false).yawCaptured, "startup captured without dual support");
        for (unsigned transient = 1; transient <= 8; ++transient) {
            for (int i = 0; i < 249; ++i)
                check(!tick(true).yawCaptured, "interrupted startup dwell leaked");
            check(!tick(true, transient).yawCaptured, "startup transient did not reset dwell");
        }
        for (int i = 0; i < 249; ++i)
            check(!tick(true).yawCaptured, "startup dwell shortened");
        for (int i = 1; i <= 400; ++i) {
            const auto in = tick(true);
            check(in.yawCaptured && in.phase == lqr14::Phase::Hold &&
                      std::abs(in.yawReturnRate + sign * .48 * std::min(i, 200) / 200.) < 1.e-12,
                  "startup yaw ramp, wrap or limit");
        }
        check(!tick(false).yawCaptured, "startup retained after loss of support");
        for (int i = 0; i < 250; ++i)
            tick(true);
        const auto x = tick(true, 0, true);
        check(x.phase == lqr14::Phase::Drive && !x.yawCaptured && x.yawRateWeight == 1. &&
                  !x.yawReturnRate && !x.stopBias && !x.stopDamping && x.x[0] == 0.,
              "startup persisted into first command");
    }
}

// 直行松杆后车头可能先偏向一侧，再回到松杆方向。主动转向、继续转动均不可套用。
void parking_rebound(const lqr14::Bank& bank) {
    using lqr14::Phase;
    const auto wrap = [](double a) { return std::atan2(std::sin(a), std::cos(a)); };
    for (double sign : {-1., 1.}) {
        for (int run = 0; run < 7; ++run) {
            lqr14::Parking park;
            lqr14::Shadow loop(bank);
            const double start = 3.1 * sign;
            double anchor = start;
            auto tick = [&](double speed, double turn, double v, double yaw, double rate) {
                lqr14::Input in{};
                in.speed = speed * sign;
                in.yawRate = in.target[3] = turn * sign;
                in.x[1] = v * sign;
                in.x[2] = wrap(start + yaw * sign);
                in.x[3] = rate * sign;
                in.target[2] = anchor;
                in.length = in.reference = {.27, .27};
                in.lengthCommand = in.x[12] = in.target[12] = .27;
                in.guardActive = true;
                in.yawLimit = 1.;
                park.prepare(in);
                if (in.yawCaptured)
                    anchor = in.yawAnchor;
                const auto y = loop.step(in);
                check(y.phase != Phase::Invalid && std::abs(y.velocityError) <= 4., "rebound input");
                park.commit(y);
                return in;
            };
            for (int i = 0; i < 700; ++i)
                tick(1., run == 1 && i >= 680 ? .4 : 0., 1., 0., 0.);
            const double peak = run == 5 ? .50 : run == 6 ? .04 : .28;
            for (int i = 0; i < 300; ++i)
                tick(0., 0., .85, peak * i / 300., peak / .30);
            for (int i = 0; i < 120; ++i) {
                auto x = tick(0., 0., .65, peak, 0.);
                check(x.phase == Phase::Brake, "yaw change moved brake boundary");
            }
            check(std::abs(wrap(anchor - start) - sign * peak) < 1e-10, "braking yaw candidate");
            const double stop = run == 2 ? .37 : run == 6 ? 0. : .03;
            for (int i = 0; i < 500; ++i)
                tick(0., 0., .2, peak + (stop - peak) * i / 500., 2. * (stop - peak));
            for (int i = 0; i < 49; ++i)
                check(tick(0., 0., 0., stop, 0.).phase == Phase::Brake, "early position lock");
            const bool interrupted = run == 3 || run == 4;
            const int hold = interrupted ? 75 : 500;
            for (int i = 0; i < hold; ++i) {
                const double previous = anchor;
                auto x = tick(0., 0., 0., stop, 0.);
                check(x.phase == Phase::Hold && x.yawCaptured &&
                          std::abs(wrap(anchor - previous)) <= .00016001, "rebound correction discontinuity");
            }
            if (interrupted) {
                const double saved = anchor;
                auto x = tick(.1, run == 4 ? .3 : 0., 0., stop, 0.);
                check(x.phase == Phase::Drive && !x.yawCaptured && !x.yawReturnRate &&
                          x.yawRateWeight == 1. && std::abs(wrap(x.target[2] - saved)) < 1e-10,
                      "interrupted rebound leaked into drive");
                continue;
            }
            const double expected = start + (run == 0 ? .21 : run == 5 ? .42 : peak) * sign;
            check(std::abs(wrap(anchor - expected)) < 1.e-10, "wrong heading after a straight rebound");
            for (int i = 0; i < 500; ++i)
                tick(0., 0., 0., .21, 0.);
            check(std::abs(wrap(anchor - expected)) < 1.e-10, "disturbance resampled the stopped heading");
        }
    }
}

// 长腿反打的速度规划只在车仍往原方向行驶、且预计双腿均角偏大时收小。
void reverse_swing_plan() {
    using lqr14::Input;
    for (double sign : {-1., 1.}) {
        lqr14::SpeedReference speed;
        Input in{};
        in.length = {.28, .28};
        in.speed = -sign * 3.;
        in.x[1] = sign * 1.5;
        in.x[4] = in.x[6] = sign * .37;
        in.x[5] = in.x[7] = sign;
        speed.prepare(in, 1., false);
        check(std::abs(in.speedPlan + sign * 1.5) < 1e-10 && in.target[1] == -sign * .10,
              "large projected swing did not ease the reversal");
        in.x[5] = in.x[7] = 0.;
        in.x[4] = in.x[6] = sign * .35;
        speed.prepare(in, 1., false);
        check(std::abs(in.speedPlan + sign * 2.25) < 1e-10, "reversal did not blend by swing");
        in.x[4] = in.x[6] = sign * .42;
        in.length = {.23, .23};
        speed.prepare(in, 1., false);
        check(std::abs(in.speedPlan + sign * 2.25) < 1e-10, "reversal did not blend by length");
        in.length = {.18, .18};
        speed.prepare(in, 1., false);
        check(in.speedPlan == -2.5 * sign, "low leg reversal lost original window");
        in.length = {.28, .28};
        in.x[6] = -in.x[4];
        speed.prepare(in, 1., false);
        check(in.speedPlan == -2.5 * sign, "differential swing affected reversal");
        in.x[6] = in.x[4];
        speed.prepare(in, 0., false);
        check(in.speedPlan == -2.5 * sign, "startup planner changed");
        in.x[1] = sign * 1.05;
        speed.prepare(in, 1., false);
        check(std::abs(in.speedPlan + sign * 2.475) < 1e-10, "reversal fade near zero");
        in.x[1] = sign * .80;
        speed.prepare(in, 1., false);
        check(in.speedPlan == -3. * sign, "late reversal lost original speed authority");
        in.x[1] = -sign * .6;
        speed.prepare(in, 1., false);
        check(in.speedPlan == -3. * sign, "same direction command reduced");
    }
}

// 在进入 C22 前注入小信号。快慢补偿输入为零，单独核对陷波的稳态幅值和作用范围。
void travel_roll_notch() {
    using lqr14::Phase;
    auto gain = [](double hz) {
        lqr14::TravelDamping damping;
        lqr14::Input in{};
        in.x[1] = 1.;
        in.x[10] = .03;
        double before = 0., after = 0.;
        for (unsigned i = 0; i < 5000; ++i) {
            in.phase = i < 4500 ? Phase::Drive : Phase::Brake;
            const double rate = .10 * std::sin(2. * std::acos(-1.) * hz * i * .001);
            in.x[11] = rate;
            damping.apply(in, 0.);
            check(in.x[10] == .03 && in.x[1] == 1., "roll notch leaked into angle or speed");
            if (i >= 4000) {
                before += rate * rate;
                after += in.x[11] * in.x[11];
            }
        }
        in.phase = Phase::Hold;
        in.x[11] = .3;
        damping.apply(in, 0.);
        check(in.x[11] == .3, "notch in Hold");
        in.phase = Phase::Drive;
        in.x[11] = -.1;
        damping.apply(in, 0.);
        check(in.x[11] == -.1, "notch retained a previous segment");
        return std::sqrt(after / before);
    };
    check(std::abs(gain(9.) - .40) < 1e-8, "LQR 9 Hz notch depth");
    check(gain(5.) > .98 && gain(20.) > .99, "LQR notch too wide");
    check(std::abs(gain(8.) - .778223) < 1e-5 && std::abs(gain(10.) - .747479) < 1e-5,
          "LQR 9 Hz notch shoulders");
}

void travel_damping() {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::TravelDamping damping;
        lqr14::Input in{};
        auto tick = [&](Phase phase, double raw, double speed) {
            in.phase = phase;
            in.x[1] = speed;
            in.x[11] = .2;
            damping.apply(in, sign * raw);
            return (in.x[11] - .2) * sign;
        };
        check(tick(Phase::Brake, 1., 1.) == 0., "pre-drive brake changed");
        check(tick(Phase::Hold, -1., 0.) == 0., "entry hold changed");
        damping = {};
        check(std::abs(tick(Phase::Drive, 1., 1.) - .5 * (.35 - .08) / 50.) < 1e-12,
              "roll correction sign or first tick");
        for (unsigned i = 1; i < 500; ++i)
            check(std::abs(tick(Phase::Drive, 1., 1.)) <= .35 + 1e-12, "roll rate bound");
        // 阶跃引起的 9 Hz 瞬态仍在衰减，核对第 500 拍及稳态直流响应。
        check(std::abs(tick(Phase::Drive, 1., 1.) - .000096802741347) < 1e-12, "notch transient");
        for (unsigned i = 501; i < 5000; ++i)
            check(std::abs(tick(Phase::Drive, 1., 1.)) < .0003, "notch ringing after step");
        check(std::abs(tick(Phase::Drive, 1., 1.)) < 1e-12, "steady roll rate changed");
        const double spike = .35 * (1. - .60 * .00624064691822077);
        check(std::abs(tick(Phase::Brake, 10., .06) - spike) < 1e-12, "brake damping absent");
        for (unsigned k = 1; k <= 50; ++k)
            check(std::abs(tick(Phase::Brake, k % 2 ? -10. : 10., .05)) <= .35 * (50 - k) / 50. + 1e-12,
                  "damping not released by lock");
        check(tick(Phase::Hold, -10., 1.) == 0., "locked feedback changed");
        check(std::abs(tick(Phase::Drive, 10., 1.)) <= .35 / 50. + 1e-12, "re-drive damping step");
    }
}

void brake_handoff(const lqr14::Bank& bank) {
    using lqr14::Phase;
    for (double sign : {-1., 1.}) {
        lqr14::Parking park;
        lqr14::Shadow loop(bank);
        lqr14::Input in{};
        in.length = in.reference = {.235, .235};
        in.x[12] = in.target[12] = .235;
        auto tick = [&](double speed, double drive, double turn, int conflict = 0) {
            in.speed = drive;
            in.yawRate = in.target[3] = turn;
            in.x[1] = speed;
            park.prepare(in);
            auto y = loop.step(in);
            check(y.phase != Phase::Invalid && in.target[0] == 0., "invalid stop reference");
            check(y.velocityError == std::clamp((speed - in.target[1]) * in.velocityWeight +
                                                   in.stopDamping + in.stopBias, -4., 4.),
                  "braking feedback omitted");
            if (conflict == 1) y.wheelLimited = true;
            if (conflict == 2) y.hipLimited = true;
            park.commit(y);
        };
        for (int i = 0; i < 500; ++i) {
            tick(sign * .22, 0., 0.);
            check(!in.stopDamping && !in.stopBias, "entry assist active too soon");
        }
        tick(sign * .22, 0., 0.);
        check(in.stopDamping * sign > 0. && std::abs(in.stopDamping) < .005, "entry ramp");
        for (int i = 0; i < 120; ++i)
            tick(sign * .22, 0., 0.);
        check(in.phase == Phase::Brake && in.x[0] == 0. && in.stopBias * sign > .01, "no-stick creep");
        tick(sign * .22, 0., 0., 1);
        const double frozen = in.stopBias;
        tick(sign * .22, 0., 0., 2);
        check(in.stopBias == frozen, "wheel conflict integrated");
        tick(sign * .22, 0., 0.);
        check(in.stopBias == frozen, "hip conflict integrated");
        for (int i = 0; i < 1500; ++i)
            tick(sign * .22, 0., 0.);
        check(std::abs(in.stopBias - sign * .55) < 1e-10, "unbounded residual");
        for (int i = 0; i < 49; ++i)
            tick(0., 0., 0.);
        check(in.phase == Phase::Brake, "premature lock");
        tick(0., 0., 0.);
        check(in.phase == Phase::Hold && in.x[0] == 0. && in.stopBias * sign > .5, "capture discontinuity");
        tick(.02, 0., 0.);
        check(std::abs(in.x[0] - .00002) < 1e-12, "braking distance became parking error");
        tick(.2, 0., sign);
        check(in.phase == Phase::Drive && !in.stopDamping && !in.stopBias, "steering kept compensation");
        for (int i = 0; i < 250; ++i)
            tick(sign * .3, 0., 0.);
        check(in.stopBias * sign > .1 && in.stopDamping * sign > .4, "turn release ignored");
        for (int i = 0; i < 31; ++i) {
            tick(sign * 2.6, sign * 3., 0.);
            check(in.phase == Phase::Drive && !in.stopDamping && !in.stopBias, "drive kept compensation");
        }
        tick(0., sign * 3., -5.);
        check(in.speedPlan == sign * 2.25 && std::abs(in.target[1] - sign * 2.9) < 1e-10,
              "combined acceleration lost steering reserve or slew");
        tick(sign * 1.5, sign * 3., 5.);
        check(in.speedPlan == sign * 3., "small tracking error lost speed");
        tick(sign * 3., sign * .2, 5.);
        check(in.speedPlan == sign * .2, "same direction slowing changed");
        tick(sign * 3., -sign * .2, 5.);
        check(in.speedPlan == -sign * .1, "counterstick lost direction");
        tick(0., sign * 3., sign * 2.5);
        check(in.speedPlan == sign * 2.625, "half steering request");
        in.x[4] = in.x[6] = -sign * .28;
        tick(0., sign * 3., 5.);
        check(std::abs(in.speedPlan - sign * 2.85) < 1e-12, "lost opposing leg torque reserve");
        in.x[4] = -sign * .28;
        in.x[6] = sign * .28;
        tick(0., sign * 3., 5.);
        check(in.speedPlan == sign * 2.25, "differential leg swing changed common command");
        in.x[4] = in.x[6] = 0.;
        for (int i = 0; i < 31; ++i)
            tick(sign * 2.6, sign * 3., 0.);
        tick(sign * 2.6, 0., 0.);
        check(std::abs(in.speedPlan - sign * 1.64) < 1e-10 && std::abs(in.target[1] - sign * 2.9) < 1e-10 &&
                  !in.stopDamping, "release did not start blending on the first tick");
        for (int k = 2; k <= 600; ++k) {
            const double previous = in.target[1];
            tick(sign * 2.6, 0., 0.);
            check(std::abs(in.target[1] - previous) <= .10 + 1e-12 && in.phase == Phase::Brake,
                  "P33 slew or early lock");
            if (k <= 50) {
                const double base = std::clamp(sign * previous, 0., 1.7);
                const double plan = base + (k / 50.) * (-1.3 - base);
                check(std::abs(sign * in.speedPlan - plan) < 1e-10, "release fraction or timing");
            }
            if (k >= 50 && k <= 450)
                check(std::abs(in.target[1] + sign * 1.3) < 1e-10, "P33 proportional brake");
            if (k > 450) {
                const double wanted = std::min(1.4, 2.6 * (.5 + .3 * (k - 450) / 150.));
                check(std::abs(in.target[1] + sign * wanted) < 1e-10, "late pull or error budget");
            }
        }
        tick(sign * 2., sign * 2., 0.);
        check(in.phase == Phase::Drive && in.speedPlan == sign * 2. &&
                  std::abs(in.target[1] + sign * 1.3) < 1e-10, "P33 re-drive");
        tick(sign * 2., 0., sign);
        check(in.speedPlan == 0. && in.phase == Phase::Drive, "P33 turning");
        for (int i = 0; i < 30; ++i)
            tick(sign * 2., 0., sign);
        for (int i = 1; i <= 50; ++i) {
            tick(sign * 2., 0., 0.);
            check(std::abs(sign * in.target[1] + i / 50.) < 1e-10, "turn release missed 50 ms pull");
        }

        for (int i = 0; i < 30; ++i)
            tick(sign * 2.6, sign * 3., 0.);
        for (int i = 0; i < 45; ++i)
            tick(sign * 2.6, -sign, 0.);
        tick(sign * 2.6, 0., 0.);
        check(std::abs(sign * in.speedPlan + 1.3 / 50.) < 1e-10, "release followed stale stick direction");
        tick(-sign * .6, 0., 0.);
        tick(sign * 2., 0., 0.);
        check(in.speedPlan == 0., "release reversed again after crossing zero");
        for (int k = 0; k < 25; ++k)
            tick(sign * 2., sign, sign);
        tick(sign * 2., 0., 0.);
        check(std::abs(in.speedPlan - sign * .96) < 1e-10, "second release did not restart the 50 ms rise");
        tick(sign * 2., 0., sign);
        check(in.speedPlan == 0. && in.phase == Phase::Drive, "steering did not cancel braking");
        tick(sign * .45, 0., 0.);
        check(in.speedPlan == 0., "low speed release generated pull");

        park.reset();
        for (int i = 0; i < 598; ++i)
            tick(sign * 2., sign * 2., 0.);
        for (int i = 0; i < 450; ++i) {
            tick(sign * 2., 0., 0.);
            check(sign * in.target[1] >= 0., "entry acquired P33");
        }
        for (int i = 0; i < 30; ++i)
            tick(sign * 2., sign * 2., 0.);
        in.x[3] = sign;
        tick(sign * 2., 0., 0.);
        in.x[3] = 0.;
        for (int i = 1; i < 190; ++i)
            tick(sign * 2., 0., 0.);
        check(std::abs(in.target[1] + sign * .5) < 1e-10, "P33 entry yaw attenuation");
        for (int i = 0; i < 15; ++i)
            tick(sign * .35, 0., 0.);
        check(!in.target[1] && in.stopDamping * sign > 0., "P33 low-speed handoff");
        tick(sign * 1., 0., 0.);
        check(!in.target[1], "P33 envelope reopened");
        for (int i = 0; i < 50; ++i)
            tick(0., 0., 0.);
        check(in.phase == Phase::Hold && in.x[0] == 0., "P33 relative lock");
        park.reset();
        tick(sign * .22, 0., 0.);
        check(!in.stopDamping && !in.stopBias && !in.target[1], "stop history crossed reset");
        for (int i = 0; i < 620; ++i)
            tick(3. * sign, 5. * sign, 0.);
        check(in.speedPlan == 3. * sign && in.target[1] == 3. * sign, "target outside 3");
        tick(3. * sign, -5. * sign, 0.);
        check(in.speedPlan == -sign && std::abs(in.target[1] - 2.9 * sign) < 1e-12, "3 then 4 then slew");
        tick(-3. * sign, 5. * sign, 0.);
        check(in.speedPlan == sign && in.x[1] == -3. * sign &&
                  std::abs(in.target[1] - 2.8 * sign) < 1e-12 &&
                  loop.step(in).velocityError == -4. * sign, "feedback spike escaped window");
        tick(8. * sign, 0., 0.);
        check(in.speedPlan == 3. * sign && in.x[1] == 8. * sign &&
                  loop.step(in).velocityError == 4. * sign, "disjoint target and window");
        park.reset();
        tick(3.95 * sign, 0., 0.);
        for (int i = 0; i < 650; ++i)
            tick(3.95 * sign, 0., 0.);
        check(in.stopDamping * sign > 0. && loop.step(in).velocityError == 3.95 * sign + in.stopDamping + in.stopBias,
              "below-window assist changed");
        tick(4. * sign, 0., 0.);
        check(in.stopDamping * sign > 0. && loop.step(in).velocityError == 4. * sign,
              "stop assist escaped window");
    }
}

// 用虚拟发送端核对实际 NORMAL 输出、退出和 CSV。检查两次驻车互不继承历史。
void joint(const std::string& path) {
    using lqr14::Phase;
    parking_logic();
    NewFile log("_joint.csv");
    lqr14::Recorder recorder(path, log.path);
    speed_and_hold(recorder.bank());
    parking_after_recovery(recorder.bank());
    parking_rebound(recorder.bank());
    parked_heading_schedule(recorder.bank());
    parked_settling(recorder.bank());
    parking_heading(recorder.bank());
    reverse_swing_plan();
    travel_roll_notch();
    travel_damping();
    brake_handoff(recorder.bank());
    parked_feedback(recorder.bank());
    axial_range(recorder.bank());
    const auto& air = lqr14::Bank::installedAir();
    check(recorder.bank().id() == 0x4e4c78f6u && air.id() == 0xdb35614cu, "NORMAL/AIR identity");
    bool rejected = false;
    try {
        air.requireJoint();
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    check(rejected, "J1 must not replace C22");
    air_swing(air);
    ChassisConfig cfg;
    ChassisControl core(cfg, recorder.bank());
    MotorOutput output(cfg);
    Sender sender;
    unsigned count = 0, holds = 0;
    Phase last = Phase::Invalid;
    bool displaced = false, sawLock = false, sawRestart = false, sawRamp = false;
    double previousSpeed = 0.;
    // 先连续行驶 600 拍，使后面的制动、交接和记录都实际经过低速补偿。
    for (unsigned tick = 0; tick <= 1100; ++tick) {
        const unsigned i = tick > 600 ? tick - 600 : 0;
        auto f = feedback(1000000000LL + tick * 1000000LL);
        auto r = command();
        if (i < 120)
            r.velocity = .4f;
        if (i >= 110 && i < 175)
            f.wheel_velocity.fill(6.f);
        if (i >= 320 && i < 350)
            r.yaw_rate = .5f;
        if (i >= 350) {
            f.imu.euler_deg[2] = i < 430 ? 12.f : 21.f;
            f.imu.gyro_deg_s[2] = i < 360 ? 30.f : 0.f;
        }
        if (i >= 470)
            r.velocity = -.3f;
        const auto t = core.tick(f, r);
        const auto* live = core.normal14();
        if (i == 500)
            sender.failNext = true;
        const auto out = output.apply(t, sender);
        if (out.fault_latched) {
            core.notify_output_failure(out.fault_status);
            check(i == 500 && out.withdrawn && out.disable_attempts == 4 && !core.normal14(),
                  "failed submission retained feedback");
            break;
        }
        if (t.process.route != BoardRoute::Normal || !t.candidate.valid) {
            check(!live, "stale NORMAL candidate");
            continue;
        }
        check(live && t.permit && out.applied.valid && out.dispatched, "missing live solution");
        const auto& in = live->input;
        const auto& y = live->command;
        sawRamp |= in.speed != in.target[1];
        check(in.target[0] == 0. && in.speed == r.velocity && in.target[3] == r.yaw_rate &&
                  std::abs(in.target[1] - previousSpeed) <= .10 + 1e-12 &&
                  y.velocityError == (in.x[1] - in.target[1]) * in.velocityWeight + in.stopDamping + in.stopBias &&
                  y.positionError == in.x[0], "reference or error mismatch");
        previousSpeed = in.target[1];
        if (r.velocity != 0 || r.yaw_rate != 0) {
            check(y.phase == Phase::Drive && in.x[0] == 0. && in.velocityWeight == 1., "command delayed");
            check(in.yawRateWeight == 1. && !in.yawCaptured, "parking damping reached driving");
            if (i >= 470) {
                check(std::abs(in.target[2] - 12. * pi / 180.) < 1e-6, "NORMAL lost parking heading");
                sawRestart = true;
            }
        } else if (y.phase == Phase::Hold) {
            if (last != Phase::Hold) {
                check(in.x[0] == 0., "braking distance entered hold");
                ++holds;
            }
            displaced |= in.x[0] > 0.;
            if (i >= 455) {
                check(in.yawCaptured && std::abs(in.yawAnchor - 12. * pi / 180.) < 1e-6,
                      "NORMAL recaptured after disturbance");
                sawLock = true;
            }
        } else {
            check(y.phase == Phase::Brake && in.x[0] == 0. &&
                      (in.target[1] == 0. ? in.velocityWeight >= 1. : in.velocityWeight == 1.), "brake reference");
        }
        for (unsigned j = 0; j < 2; ++j)
            check(t.process.axial_force[j] == float(y.axial[j]) &&
                      t.process.swing_torque[j] == float(y.swing[j]) &&
                      t.candidate.wheels[j] == float(y.wheels[j]), "process did not use joint feedback");
        for (unsigned j = 0; j < 4; ++j)
            check(t.candidate.hips[j] == float(y.hips[j]), "hip command mismatch");
        last = y.phase;
        recorder.observe(core, f, t, out, tick);
        ++count;
    }
    // 不退出服务也要能导出末批完整数据，测试线程允许等待后台刷新。
    bool visible = false;
    for (int attempt = 0; attempt < 100 && !visible; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::ifstream pending(log.path);
        std::string row;
        unsigned lines = 0;
        while (std::getline(pending, row) && !pending.eof())
            ++lines;
        visible = lines == count + 1;
    }
    check(visible, "unflushed joint tail while paused");
    const auto stats = recorder.finish();
    check(holds == 2 && displaced && sawLock && sawRestart && sawRamp && count > 350 && stats.written == count &&
              !stats.writeErrors && !stats.invalid && !stats.dropped && !core.normal14(),
          "incomplete joint lifecycle");
    std::ifstream csv(log.path);
    std::string line;
    std::getline(csv, line);
    const auto header = split(line);
    const auto index = [&](const char* key) {
        const auto it = std::find(header.begin(), header.end(), key);
        check(it != header.end(), "missing joint field");
        return static_cast<size_t>(it - header.begin());
    };
    const auto weight = index("v_weight"), radius = index("wheel_radius_m"), active = index("active14");
    const auto v = index("v"), cmd = index("cmd_v"), err = index("v_error");
    const auto yaw = index("yaw"), rate = index("yaw_rate"), yawCmd = index("cmd_yaw_rate");
    const auto target = index("yaw_ref"), rateWeight = index("yaw_rate_weight"), scale = index("yaw_scale");
    const auto yawErr = index("yaw_error"), rateErr = index("yaw_rate_error"), lock = index("yaw_captured");
    const auto anchor = index("yaw_anchor"), limit = index("yaw_limit"), correction = index("yaw_return_rate");
    const auto d2 = index("d2_status"), iterations = index("d2_iterations"), floor = index("force_floor");
    const auto txBegin = index("hip0_tx_begin_ns"), txEnd = index("hip0_tx_end_ns");
    const auto plan = index("v_plan"), vRef = index("v_ref"), park = index("park_wheel_nm");
    const auto damping = index("stop_damping_m_s"), bias = index("stop_bias_m_s");
    check(header.size() == 137 && d2 == 120 && txBegin == 122 && txEnd == 126 && plan == 130 && park == 134 &&
              damping == 135 && bias == 136,
          "joint header changed");
    bool loggedRamp = false, loggedDamping = false, loggedBias = false;
    unsigned rows = 0, captured = 0, brake = 0, corrected = 0;
    while (std::getline(csv, line)) {
        const auto row = split(line);
        check(row.size() == header.size() && row[active] == "1" && row[index("bank_crc32")] == "4e4c78f6" &&
                  std::abs(std::stod(row[radius]) - .06) < 1e-7 &&
                  std::abs((std::stod(row[v]) - std::stod(row[vRef])) * std::stod(row[weight]) +
                           std::stod(row[damping]) + std::stod(row[bias]) - std::stod(row[err])) < 1e-10,
              "misaligned joint CSV");
        const auto number = [&](size_t i) { return std::stod(row[i]); };
        loggedRamp |= number(cmd) != number(vRef);
        loggedDamping |= std::abs(number(damping)) > 1e-6;
        loggedBias |= std::abs(number(bias)) > 1e-6;
        check(std::abs(number(plan)) <= 3. && std::abs(number(park)) <= .30, "ramp or parking log");
        check(number(floor) == 0. && (number(d2) == 0. || number(d2) == 1.) &&
                  (number(d2) == 1.) == (number(iterations) > 0.), "invalid D2 trace");
        for (unsigned j = 0; j < 4; ++j)
            check(number(txBegin + j) > 0. && number(txEnd + j) >= number(txBegin + j) &&
                      (!j || number(txBegin + j) >= number(txEnd + j - 1)), "misaligned hip submission time");
        const double angle = number(yaw) - number(target);
        const double ref = number(yawCmd) + number(correction);
        const double rateError = number(rate) * number(rateWeight) - number(scale) * ref;
        check(std::abs(number(yawErr) - number(scale) * std::atan2(std::sin(angle), std::cos(angle))) < 1e-12 &&
                  std::abs(number(rateErr) - rateError) < 1e-12 && number(limit) > 0. &&
                  std::isfinite(number(anchor)), "misaligned heading CSV");
        corrected += number(correction) != 0.;
        captured += number(lock) != 0.;
        brake += number(rateWeight) > 1. && number(rate) != 0.;
        ++rows;
    }
    check(rows == count && captured && brake && corrected && loggedRamp && loggedDamping && loggedBias,
          "joint log length or missing stop/heading phases");
    std::cout << "PASS joint drive, brake, capture, turn, recapture, withdrawal and CSV rows=" << rows << '\n';
}

void compare(const std::string& table, const char* keep) {
    NewFile log("_pairs.csv");
    const std::string csvPath = keep ? keep : log.path;
    lqr14::Recorder observer(table, csvPath);
    ChassisControl original, enabled;
    MotorOutput a, b;
    Sender oldFrames, newFrames;
    unsigned healthy = 0;
    bool failed = false, asymmetric = false;
    std::array<float, 2> wheelPosition{};
    for (unsigned i = 0; i <= 370; ++i) {
        auto f = feedback(1000000000LL + i * 1000000LL);
        auto r = command();
        if (i >= 105 && i < 132)
            f.wheel_velocity = {4.7f, 5.1f};
        for (unsigned wheel = 0; wheel < 2; ++wheel) {
            f.wheel_position[wheel] = wheelPosition[wheel];
            wheelPosition[wheel] += .001f * f.wheel_velocity[wheel];
        }
        if (i >= 285 && i < 340) {
            // 刻意打破两侧和姿态的对称性，避免左右列互换或使用机体系腿角也能通过。
            f.hip_position = {-.37f, .38f, -.41f, .43f};
            f.hip_velocity = {.03f, -.017f, -.015f, .036f};
            f.imu.euler_deg = {-1.6f, .6f, .25f};
            f.imu.gyro_deg_s = {2.f, -3.f, 5.f};
        }
        if (i >= 100 && i < 125) {
            r.velocity = .6f;
            r.yaw_rate = .2f;
            r.leg_length = .26f;
        }
        if (i >= 145 && i < 149)
            r.mode = Mode::Rl;
        if (i == 225)
            r = {};
        const auto u = original.tick(f, r);
        const auto w = enabled.tick(f, r);
        check(u.status == w.status && u.permit == w.permit && u.fault_latched == w.fault_latched &&
                  u.policy_requested == w.policy_requested && u.generation == w.generation &&
                  u.candidate.valid == w.candidate.valid && u.candidate.hips == w.candidate.hips &&
                  u.candidate.wheels == w.candidate.wheels && u.leg_length_reset == w.leg_length_reset,
              "control result changed");
        if (i == 370)
            oldFrames.failNext = newFrames.failNext = true;
        const auto oa = a.apply(u, oldFrames);
        const auto ob = b.apply(w, newFrames);
        if (ob.fault_latched) {
            check(oa.fault_latched && ob.withdrawn && oa.withdrawn && ob.disable_attempts == 4 &&
                      oa.disable_attempts == 4,
                  "withdrawal mismatch");
            original.notify_output_failure(oa.fault_status);
            enabled.notify_output_failure(ob.fault_status);
            failed = true;
        }
        const uint64_t slot = i + (i >= 85 ? 2 : 0);
        observer.observe(enabled, f, w, ob, slot);
        const bool normal = w.mode == Mode::Lqr && w.status == Status::Running && w.permit &&
                            w.candidate.valid && w.process.route == BoardRoute::Normal && !ob.fault_latched;
        if (!normal)
            continue;
        ++healthy;
        lqr14::Input input;
        check(enabled.read_shadow_input(f.now_ns, input), "normal input missing");
        check(!enabled.read_shadow_input(f.now_ns - 1, input), "stale observation");
        check(input.x[1] == enabled.normal14()->input.x[1] && input.x[12] == w.process.height_estimate &&
                  input.speed == r.velocity && input.yawRate == r.yaw_rate &&
                  input.reference[0] == w.process.length_target[0] &&
                  input.length[1] == w.process.measured_length[1],
              "sample not aligned");
        if (i == 310) {
            check(std::abs(input.length[0] - input.length[1]) > .001 &&
                      std::abs(input.x[4] - input.x[6]) > .001 &&
                      std::abs(input.x[8] - .6 * pi / 180) < 1e-6 &&
                      std::abs(input.x[10] - 1.6 * pi / 180) < 1e-6 &&
                      std::abs(input.x[2] - .25 * pi / 180) < 1e-6 && input.x[9] > 0. && input.x[11] > 0. &&
                      input.x[3] > 0.,
                  "left/right or attitude convention");
            for (unsigned side = 0; side < 2; ++side)
                check(std::abs(input.x[4 + 2 * side] + input.x[8] - w.process.measured_angle[side]) < 1e-6,
                      "leg angle must be in world frame");
            asymmetric = true;
        }
        // 将力映射和补偿代回 F/Tp，独立核对四髋指令。
        for (unsigned j = 0; j < 4; ++j) {
            const double torque = input.forceMap[j] * w.process.axial_force[j / 2] +
                                  input.torqueMap[j] * w.process.swing_torque[j / 2] + input.spring[j] +
                                  input.gravity[j];
            check(std::abs(std::clamp(torque, -40., 40.) - w.candidate.hips[j]) < 2e-5, "VMC/sign mismatch");
        }
        if (i == 103) {
            // 模拟所有权被其他过程夺取，沿用正常帧中的数值亦不能排入日志。
            for (auto route : {BoardRoute::Jump,
                               BoardRoute::Stair,
                               BoardRoute::Fallen,
                               BoardRoute::Flight,
                               BoardRoute::WithdrawWait,
                               BoardRoute::Compensation,
                               BoardRoute::Inverted}) {
                auto diverted = w;
                diverted.process.route = route;
                observer.observe(enabled, f, diverted, ob, slot);
            }
        }
    }
    check(asymmetric, "asymmetric input was not exercised");
    compareFrames(oldFrames, newFrames);
    const auto stats = observer.finish();
    check(failed && healthy > 100 && stats.written == healthy && stats.attempted == healthy &&
              stats.segments >= 3 && stats.dropped == 0 && stats.invalid == 0 && stats.writeErrors == 0,
          "observation boundaries or drain failed");
    std::ifstream csv(csvPath);
    std::string line;
    std::getline(csv, line);
    const auto header = split(line);
    const auto index = [&](const std::string& key) {
        auto where = std::find(header.begin(), header.end(), key);
        check(where != header.end(), "missing CSV field");
        return static_cast<std::size_t>(where - header.begin());
    };
    const auto slot = index("slot"), segment = index("segment"), relative = index("relative_m"),
               speed = index("v");
    const auto mode = index("phase"), ref = index("cmd_v");
    unsigned lines = 0, drive = 0;
    bool gap = false;
    while (std::getline(csv, line)) {
        const auto row = split(line);
        check(row.size() == header.size(), "CSV shape");
        const auto k = std::stoull(row[slot]);
        if (k == 87) {
            check(std::stoull(row[segment]) == 2 && std::stoul(row[mode]) == unsigned(lqr14::Phase::Hold) &&
                      std::abs(std::stod(row[relative]) - .001 * std::stod(row[speed])) < 1e-10,
                  "scheduler gap retained history");
            gap = true;
        }
        if (std::stod(row[ref]) != 0) {
            check(std::stoul(row[mode]) == unsigned(lqr14::Phase::Drive), "drive phase");
            ++drive;
        }
        ++lines;
    }
    check(lines == healthy && gap && drive > 0, "incomplete paired CSV");
    bool refused = false;
    try {
        lqr14::Recorder duplicate(table, csvPath);
    } catch (const std::runtime_error&) {
        refused = true;
    }
    check(refused, "shadow overwrote existing file");
    std::cout << "matched_frames=" << oldFrames.sent.size() << " logged_normal=" << healthy
              << " segments=" << stats.segments << " max_step_ns=" << stats.maxStepNs << '\n';
}

void burst(const std::string& table) {
    // 故意用同一份快照突发提交，检验积压、丢弃与排空计数。不是实车频率测量。
    NewFile log("_burst.csv");
    lqr14::Recorder recorder(table, log.path);
    ChassisControl core;
    FeedbackFrame f;
    TickResult t;
    for (int i = 0; i < 80; ++i) {
        f = feedback(1000000000LL + i * 1000000LL);
        t = core.tick(f, command());
    }
    Sender sender;
    MotorOutput output;
    const auto result = output.apply(t, sender);
    check(result.applied.valid && result.dispatched, "burst fixture");
    constexpr unsigned count = 8192;
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0; i < count; ++i)
        recorder.observe(core, f, t, result, i);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    const auto stats = recorder.finish();
    check(stats.attempted == count && stats.written + stats.dropped == count && stats.written > 0 &&
              stats.invalid == 0 && stats.writeErrors == 0,
          "lost samples unaccounted");
    check(sender.sent.size() == 5 && !output.fault_latched(), "shadow touched sender");
    std::cout << "burst=" << count << " written=" << stats.written << " dropped=" << stats.dropped
              << " producer_total_us="
              << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() << '\n';
}

void scheduled(const std::string& table) {
    struct Source : FeedbackProvider {
        unsigned count = 0;

        bool read(int64_t now, ControlInput& input) override {
            if (count++ == 85)
                return false;
            input.feedback = feedback(now);
            input.request = command();
            return true;
        }
    } source;

    NewFile log("_loop.csv");
    lqr14::Recorder recorder(table, log.path);
    ControlLoop loop;
    Sender sender;
    std::atomic<bool> stop{false};
    unsigned normal = 0;
    const auto stats = loop.run(
        source,
        sender,
        stop,
        nullptr,
        [&](const ControlRecord& rec) {
            if (rec.control.process.route == BoardRoute::Normal && rec.control.candidate.valid &&
                rec.control.permit && rec.control.status == Status::Running && rec.output.applied.valid)
                ++normal;
        },
        {},
        &recorder);
    const auto output = recorder.finish();
    check(normal > 0 && output.written == normal && !output.writeErrors && !output.dropped &&
              stats.exit_zero_accepted == 5 && stats.exit_disable_accepted == 4,
          "scheduled observation or original exit failed");
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 3 && std::string(argv[1]) == "joint") {
            joint(argv[2]);
            return 0;
        }
        NewFile mock("_fixture.bin");
        if (argc == 1)
            fixture(mock.path);
        const std::string path = argc == 1 ? mock.path : argv[1];
        numeric(path, argc == 1);
        compare(path, argc == 3 ? argv[2] : nullptr);
        scheduled(path);
        if (argc > 1)
            burst(path);
        std::cout << "PASS LQR14 read-only path\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
