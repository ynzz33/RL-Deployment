// 主机替身。只向内存保存电机帧，不打开设备。
#include "control/lqr/lqr14_shadow.hpp"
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
        original.notify_output_result(oa);
        enabled.notify_output_result(ob);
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
        check(input.x[1] == enabled.lqr_state().state[1] && input.x[12] == w.process.height_estimate &&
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
        // 将同一份力映射和补偿代回原 F/Tp，逐髋复原 10+4 指令。不可复用旁路作为基准。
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
    core.notify_output_result(result);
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
