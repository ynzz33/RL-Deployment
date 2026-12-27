#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include "diagnostics/rl_capture.hpp"
#include "robot_calibration.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <cstring>

using namespace direct::control;

namespace {
void check(bool ok, const char* text) {
    if (!ok)
        throw std::runtime_error(text);
}

FeedbackFrame feedback(int i) {
    FeedbackFrame f{};
    f.now_ns = int64_t(i + 1) * 1000000;
    f.hip_position = {i > 50 ? -.35f : -.4f, .4f, -.4f, .4f};
    f.motor_received_ns.fill(f.now_ns);
    f.feedback_valid.fill(true);
    f.imu_received_ns = f.remote_received_ns = f.now_ns;
    f.remote_valid = f.motors_valid = f.hips_enabled = f.imu_valid = true;
    f.imu.quaternion = {1, 0, 0, 0};
    f.imu.acc_g = {0, 0, 1};
    f.remote_channels = {-45, 0, 0, 123};
    f.remote_s1 = 1;
    f.remote_s2 = 3;
    f.wheel_current_raw = {-1000, -500};
    f.wheel_hardware_current_raw = {1000, -500};
    f.feedback_can_id = {0x11, 0x13, 0x12, 0x14, 0x202, 0x201};
    f.captured_can_count = 1;
    auto& raw = f.captured_can[0];
    raw.id = 0x202;
    raw.device_index = 1;
    raw.length = 8;
    raw.host_monotonic_ns = f.now_ns - 10;
    raw.data = {1, 0, 0, 60, 3, 232, 26, 0};
    return f;
}

struct Sender : MotorSender {
    bool send(const MotorFrame&) noexcept override {
        return true;
    }
};

std::vector<std::string> split(const std::string& text) {
    std::vector<std::string> out;
    std::istringstream stream(text);
    std::string item;
    while (std::getline(stream, item, ','))
        out.push_back(item);
    return out;
}

std::size_t column(const std::vector<std::string>& names, const std::string& key) {
    auto found = std::find(names.begin(), names.end(), key);
    check(found != names.end(), "required CSV field absent");
    return std::size_t(found - names.begin());
}

void actual_adoption_and_serialization() {
    auto file =
        (std::filesystem::temp_directory_path() /
         ("rl-capture-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())))
            .string();
    ChassisControl core;
    FeedbackEstimator geometry;
    MotorOutput output;
    Sender sender;
    ControlRequest request;
    request.mode = Mode::Rl;
    request.operator_enabled = request.output_permitted = true;
    bool saw_old_cache_with_new_request = false;
    unsigned pd_rows = 0;
    {
        RlCaptureLog log(file, true);
        request.down_observe = true;
        for (int i = 0; i < 150; ++i) {
            auto f = feedback(i);
            auto tick = core.tick(f, request);
            check(!tick.fault_latched, "capture changed healthy core behavior");
            if (tick.capture.pd_tick) {
                ++pd_rows;
                if (tick.capture.applied_valid) {
                    const auto& expected = geometry.update(f);
                    check(expected.valid &&
                              std::abs(expected.legs[0].length - tick.process.measured_length[0]) < 1e-6f,
                          "RL geometry snapshot stale while joints changed");
                    check(tick.process.geometry_height_valid && tick.process.geometry_height > 0,
                          "RL observe did not publish current geometry");
                    check(tick.process.measured_length[0] > 0 && tick.process.measured_length[1] > 0,
                          "RL measured legs stale after mode reset");
                    check(tick.capture.applied.input.sequence != 0, "adopted sequence missing");
                    check(tick.capture.action_used == tick.capture.applied.action,
                          "PD did not use recorded action");
                    if (tick.policy_requested) {
                        check(tick.policy.sequence != tick.capture.applied.input.sequence,
                              "new request mislabeled as already adopted");
                        saw_old_cache_with_new_request = true;
                    }
                }
            }
            ControlRecord r{f, tick, output.apply(tick, sender)};
            r.log_sequence = unsigned(i + 1);
            log.write(r);
            if (tick.policy_requested) {
                PolicyResult answer;
                answer.input = tick.policy;
                answer.action.fill(0.123456791f);
                answer.valid = true;
                answer.inference_begin_ns = f.now_ns + 1;
                answer.inference_end_ns = f.now_ns + 2;
                check(core.accept_policy(answer, f.now_ns + 3), "synthetic policy not accepted");
            }
        }
        log.finish();
    }
    check(saw_old_cache_with_new_request, "test did not exercise pending request versus adopted cache");
    std::ifstream pd(file + ".capture.csv");
    std::string line;
    std::getline(pd, line);
    auto names = split(line);
    unsigned count = 0;
    bool saw_policy = false;
    while (std::getline(pd, line)) {
        auto row = split(line);
        check(row.size() == names.size(), "PD CSV header/value count mismatch");
        ++count;
        check(row[column(names, "current_hardware_raw_lw")] == "1000" &&
                  row[column(names, "current_physical_raw_lw")] == "-1000",
              "wheel raw and transformed signs collapsed");
        check(row[column(names, "rc_ch3")] == "123", "raw RC channel missing");
        check(row[column(names, "bus_voltage_valid")] == "0", "missing voltage falsely valid");
        if (row[column(names, "applied_valid")] == "1") {
            saw_policy = true;
            const auto raw = std::stof(row[column(names, "actions_raw_0")]);
            check(raw == 0.123456791f, "FP32 actions do not roundtrip");
            const auto h = std::stof(row[column(names, "model_height_m")]);
            check(std::abs(h - std::stof(row[column(names, "obs_8")]) / 5) < 1e-7f,
                  "height not tied to actual obs");
        }
    }
    check(saw_policy && count == pd_rows, "PD capture rows lost or synthetic-only");
    std::ifstream policies(file + ".policy.csv");
    std::getline(policies, line);
    auto pnames = split(line);
    bool saw_return = false, saw_request = false;
    while (std::getline(policies, line)) {
        auto row = split(line);
        check(row.size() == pnames.size(), "policy CSV count mismatch");
        saw_return |= row[0] == "return";
        saw_request |= row[0] == "request";
    }
    check(saw_return && saw_request, "request/return events absent");
    std::ifstream raw(file + ".raw_can.csv");
    std::getline(raw, line);
    auto raw_names = split(line);
    unsigned raw_count = 0;
    while (std::getline(raw, line)) {
        auto row = split(line);
        check(row.size() == raw_names.size(), "raw CAN header/value mismatch");
        check(row[column(raw_names, "payload_hex")] == "0100003c03e81a00", "raw CAN payload changed");
        ++raw_count;
    }
    check(raw_count == 150, "raw CAN capture incorrectly subsampled to PD rate");
    raw.close();
    pd.close();
    policies.close();
    std::ifstream down(file + ".down.csv");
    std::getline(down, line);
    const auto columns = split(line);
    unsigned logged = 0;
    while (std::getline(down, line)) {
        const auto row = split(line);
        check(row.size() == columns.size() && row[column(columns, "ground_truth_valid")] == "0" &&
                  row[column(columns, "walk_switch_executed")] == "0",
              "down observation claimed a physical switch");
        ++logged;
    }
    check(logged == 150, "down observer did not log every control sample");
    down.close();
    for (const auto* suffix :
         {".capture.csv", ".policy.csv", ".capture.meta.json", ".raw_can.csv", ".down.csv"})
        std::filesystem::remove(file + suffix);
}

void step_capture() {
    const auto file = (std::filesystem::temp_directory_path() /
                       ("step-capture-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))).string();
    ChassisConfig cfg;
    cfg.rl.step_model_available = true;
    ChassisControl core(cfg);
    MotorOutput output;
    Sender sender;
    RlCaptureLog log(file);
    ControlRequest command;
    command.mode = Mode::Rl;
    command.output_permitted = command.operator_enabled = true;
    command.velocity = 2.f;
    for (int i=0;i<=70;++i) {
        auto f=feedback(i);
        command.step_selected=i>=30 && i<60;
        command.velocity=i==30 ? 0.f : 2.f;
        const auto tick=core.tick(f,command);
        log.write(ControlRecord{f,tick,output.apply(tick,sender)});
        if (tick.policy_requested)
            check(core.accept_policy({tick.policy,{},true},tick.now_ns+1),"Step fixture acceptance");
    }
    log.finish();
    std::ifstream stream(file+".capture.csv");
    std::string line;
    std::getline(stream,line);
    const auto columns=split(line);
    int seen=0;
    while (std::getline(stream,line)) {
        const auto row=split(line);
        check(row.size()==columns.size(),"Step CSV count");
        const auto field=[&](const char* name){return row[column(columns,name)];};
        check(field("step_standby")=="0" && field("step_visual_trigger")=="0" &&
              field("step_confirmed_frames")=="0", "visual fields set for legacy Step");
        const int tick=std::stoi(field("tick"));
        check(field("step_wait_ms")=="0" && field("step_calm_ms")=="0" &&
              field("step_return_reason")== (tick==60 ? "manual" : "none"), "Step return log");
        if (tick==30 || tick==40 || tick==60)
            check(field("step_ready")==(tick==30?"1":"0") &&
                  field("step_auto")==(tick==40?"1":"0") && field("step_aborted")=="0",
                  "Step automatic state missing from capture");
        if (tick==30 || tick==60) {
            const bool up=tick==30;
            check(field("step_requested_profile")== (up?"3":"0") &&
                  field("profile")== (up?"0":"3") && field("applied_valid")=="1" &&
                  field("step_selected")== (up?"1":"0") && field("step_handback")== (up?"0":"1"),
                  "Step request and actual adoption conflated");
            ++seen;
        }
        if (tick==35 || tick==65) {
            check(field("profile")== (tick==35?"3":"0") &&
                  std::abs(std::stof(field("model_height_m"))-.35f)<1.e-5f,
                  "Step transition missing or height clipped");
            ++seen;
        }
    }
    check(seen==4,"missing Step rows");
    stream.close();
    for (const auto* suffix : {".capture.csv",".policy.csv",".capture.meta.json",".raw_can.csv"})
        std::filesystem::remove(file+suffix);
}

void hardware_feedback_preserved() {
    direct::MotorFeedbackDecoder decoder(direct::old_car_h7_profile(), 0, 1);
    direct::DmCanFrame frame{};
    frame.device_index = 1;
    frame.id = 0x202;
    frame.length = 8;
    frame.host_monotonic_ns = 1000000000;
    frame.data = {1, 0, 0, 60, 3, 232, 26, 0};
    check(decoder.feed(frame), "left wheel fixture rejected");
    const auto& wheel = decoder.wheels()[0];
    check(wheel.current_raw == -1000 && wheel.hardware_current_raw == 1000 && wheel.hardware_rpm == 60 &&
              wheel.received_payload[4] == 3 && wheel.received_can_id == 0x202,
          "decoder did not preserve actual hardware payload and physical sign separately");
}
}

void descent_events() {
    using Phase = DownObserver::Phase;
    ControlRecord r{};
    auto& t = r.control;
    t.command.down_observe = t.permit = t.process.air_valid = t.process.geometry_height_valid = true;
    t.status = Status::Running;
    t.mode = Mode::Rl;
    r.feedback.imu_valid = r.feedback.motors_valid = true;
    DownObserver detector;
    unsigned early = 0, edges = 0;
    auto run = [&](int steps, float left, float right, float forward) {
        for (int i = 0; i < steps; ++i) {
            ++r.log_sequence;
            t.now_ns += 1000000;
            t.policy_requested = r.log_sequence % 10 == 0;
            t.process.support_force = {left, right};
            r.feedback.imu_received_ns = t.now_ns;
            r.feedback.motor_received_ns.fill(t.now_ns);
            const float omega = forward / direct::ChassisCalibration::wheel_radius;
            r.feedback.wheel_velocity.fill(omega);
            for (auto& pos : r.feedback.wheel_position)
                pos += omega * .001f;
            const auto event = detector.update(r);
            early += std::strcmp(event, "unload_15ms") == 0;
            edges += std::strcmp(event, "first_edge_candidate") == 0;
        }
    };
    run(100, 70, 70, 1);
    run(40, 0, 0, 1);
    t.command.down_target_ready = true;
    run(40, 0, 0, 1);
    check(detector.phase() == Phase::Approach, "late target qualified an earlier unload");
    run(50, 70, 70, 0);
    run(35, 0, 70, 1);
    run(15, 0, 0, 1);
    check(detector.phase() == Phase::Approach && early == 0, "single wheel or short dip triggered edge");
    run(1, 0, 0, 0);
    check(early == 1 && edges == 0 && detector.phase() == Phase::Approach, "15ms must only mark the log");
    run(1, 70, 70, 0);
    run(30, 0, 0, 0);
    check(early == 2 && edges == 0, "interrupted unload carried time or repeated a marker");
    run(1, 0, 0, 0);
    check(early == 2 && edges == 1 && detector.phase() == Phase::FirstGap, "30ms candidate missing");
    run(280, 70, 70, 1);
    check(detector.phase() == Phase::Middle, "middle landing changed policy or ended descent");
    const auto mid = detector;
    const auto at_mid = r;
    run(60, 0, 0, 1);
    check(detector.phase() == Phase::SecondGap, "second unloading was missed");
    run(120, 70, 70, .3f);
    check(detector.phase() == Phase::Settling, "contact alone marked stable");
    t.process.body_pitch = .2f;
    run(20, 70, 70, .3f);
    t.process.body_pitch = 0;
    run(460, 70, 70, .3f);
    check(detector.phase() == Phase::Settling, "unstable interval counted toward handoff");
    run(80, 70, 70, .3f);
    check(detector.phase() == Phase::Complete, "stable second landing not recorded");
    detector = mid;
    r = at_mid;
    ++r.log_sequence;
    run(1, 70, 70, 1);
    check(detector.phase() == Phase::Invalid, "dropped record carried old state");
    t.command.down_observe = false;
    run(1, 70, 70, 1);
    t.command.down_observe = true;
    run(90, 70, 70, 1);
    run(60, 0, 0, 1);
    run(90, 70, 70, 0);
    run(60, 0, 0, 0);
    check(detector.phase() == Phase::Invalid, "in-place rebound counted as second edge");
}

void down_speed_command() {
    DownRamp ramp;
    TickResult t{};
    t.policy_profile = PolicyProfile::Down;
    FeedbackFrame f{};
    f.motors_valid = f.imu_valid = t.permit = true;
    t.mode = Mode::Rl;
    t.status = Status::Running;
    t.command.down_observe = t.command.down_target_ready = true;
    t.process.air_valid = t.process.geometry_height_valid = true;
    auto step = [&](float force, float vx) {
        ++t.tick;
        t.now_ns += 1000000;
        f.motor_received_ns.fill(t.now_ns);
        f.imu_received_ns = t.now_ns;
        t.process.support_force = {force, force};
        t.command.velocity = vx;
        t.down_ramp_active = false;
        ramp.apply(t);
        ramp.observe(t, f);
        return t.command.velocity;
    };
    for (int i = 0; i < 60; ++i)
        step(70, 1.8f);
    // 同时改变左右腿摆角和俯仰，超过旧门槛也应在连续低载 30 ms 后触发。
    for (int i = 0; i <= 30; ++i) {
        t.process.measured_angle = {-.006f * i, .005f * i};
        t.process.body_pitch = .005f * i;
        check(step(0, 1.8f) == 1.8f && !t.down_ramp_active, "early command change");
    }
    for (int i = 1; i <= 1600; ++i) {
        const float vx = step(70, 1.8f);
        check(t.down_ramp_active && std::abs(vx - std::max(.30f, 1.8f - .001f*i)) < 1.e-5f,
              "down ramp or floor mismatch");
    }
    check(step(70, 0) == 0 && step(70, -.2f) == -.2f, "manual slowdown overridden");
    t.command.down_observe = false;
    check(step(70, 3) == 3 && !t.down_ramp_active, "ordinary Walk capped");
    t.command.down_observe = true;
    check(step(70, 1.5f) == 1.5f && !t.down_ramp_active, "previous ramp leaked");
}

int main() {
    try {
        descent_events();
        down_speed_command();
        hardware_feedback_preserved();
        step_capture();
        actual_adoption_and_serialization();
        std::cout << "PASS capture correlation, FP32, raw feedback and CSV serialization\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
