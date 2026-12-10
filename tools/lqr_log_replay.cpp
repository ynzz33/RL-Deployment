// 离线回放实际台架日志，不打开设备。
#include "control/process/board_controller.hpp"
#include "runtime/motor_output.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using namespace direct::control;

namespace {
std::vector<std::string> split(std::string line) {
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
    std::vector<std::string> v;
    std::stringstream s(line);
    std::string part;
    while (std::getline(s, part, ','))
        v.push_back(part);
    return v;
}
}

int main(int argc, char** argv) {
    try {
        if (argc != 3)
            throw std::invalid_argument("lqr_log_replay input.csv NEW_output.csv");
        // 1. 读取输入列，独占创建输出日志。
        std::ifstream input(argv[1]);
        std::string line;
        if (!std::getline(input, line))
            throw std::runtime_error("Cannot read log");
        const auto columns = split(line);
        std::map<std::string, unsigned> index;
        for (unsigned i = 0; i < columns.size(); ++i)
            index.emplace(columns[i], i);
        FILE* out = std::fopen(argv[2], "wx");
        if (!out)
            throw std::runtime_error("Output must be new");

        struct Close {
            FILE* f;

            ~Close() {
                std::fclose(f);
            }
        } close{out};

        std::fputs(
            "now_ns,t_s,route,phase,left_length,right_length,left_angle,right_angle,L_ref0,L_ref1,height,height_ref,height_trim,body_pitch,body_roll,F0,F1,T0,T1,comp_mask,spring_valid,gravity_valid,comp_saturated,s0,s1,s2,s3,g0,g1,g2,g3,replay_error,addition_error,leg_length_command\n",
            out);
        ChassisConfig cfg;
        BoardController controller(cfg);
        FeedbackEstimator estimator(cfg);
        ControlRequest request;
        request.mode = Mode::Lqr;
        request.operator_enabled = request.output_permitted = true;
        request.leg_length = 0.23f;
        unsigned count = 0, mismatch = 0, resets = 0;
        float max_error = 0, max_addition = 0;
        int64_t origin = -1;
        // 2. 重建逐拍反馈和目标，执行过程控制并比较原候选力矩。
        while (std::getline(input, line)) {
            const auto row = split(line);
            if (row.size() != columns.size())
                throw std::runtime_error("CSV field count mismatch");
            const auto text = [&](const std::string& key) -> const std::string& {
                return row.at(index.at(key));
            };
            const auto number = [&](const std::string& key) {
                return std::stof(text(key));
            };
            const auto integer = [&](const std::string& key) {
                return std::stoll(text(key));
            };
            if (integer("candidate_valid") != 1 || integer("status") != int(Status::Running))
                continue;
            FeedbackFrame f;
            f.now_ns = integer("now_ns");
            if (origin < 0)
                origin = f.now_ns;
            f.imu_received_ns = integer("imu_rx");
            f.remote_valid = integer("rc_valid") != 0;
            // 这些行的健康/使能状态沿用台架出力前检查；回放有效性是推定值，不是新采集反馈。
            f.imu_valid = f.motors_valid = f.hips_enabled = true;
            for (unsigned i = 0; i < 4; ++i) {
                f.hip_position[i] = number("q" + std::to_string(i));
                f.hip_velocity[i] = number("dq" + std::to_string(i));
                f.hip_torque[i] = number("feedback_tau" + std::to_string(i));
                f.motor_received_ns[i] = integer("h" + std::to_string(i) + "_rx");
            }
            for (unsigned i = 0; i < 2; ++i) {
                f.wheel_velocity[i] = number("w" + std::to_string(i));
                f.motor_received_ns[i + 4] = integer("w" + std::to_string(i) + "_rx");
            }
            f.imu.quaternion = {number("qw"), number("qx"), number("qy"), number("qz")};
            f.imu.euler_deg = {number("raw_roll_deg"), number("raw_pitch_deg"), number("raw_yaw_deg")};
            f.imu.gyro_deg_s = {number("raw_gx"), number("raw_gy"), number("raw_gz")};
            f.imu.acc_g = {number("raw_ax"), number("raw_ay"), number("raw_az")};
            const auto end = integer("permit_end_ns");
            const ManualBenchPermit permit{end - 5000000000LL, end};
            const auto& estimated = estimator.update(f);
            const auto torque = controller.step_manual_bench(f, estimated, request, permit);
            const auto& p = controller.diagnostics();
            if (!torque.valid || int(p.route) != integer("route") ||
                p.recovery_phase != integer("recovery_phase"))
                ++mismatch;
            float error = 0, addition = 0;
            for (unsigned i = 0; i < 4; ++i)
                error = std::max(error, std::abs(torque.hips[i] - number("request_tau" + std::to_string(i))));
            for (unsigned i = 0; i < 2; ++i)
                error = std::max(error, std::abs(torque.wheels[i] - number("request_w" + std::to_string(i))));
            if (p.route == BoardRoute::Normal) {
                for (unsigned side = 0; side < 2; ++side) {
                    const auto base = estimated.legs[side].torques(p.axial_force[side], p.swing_torque[side]);
                    for (unsigned j = 0; j < 2; ++j) {
                        const auto i = 2 * side + j;
                        const float sum =
                            std::clamp(base[j] + p.spring_delta[i] + p.gravity_delta[i], -40.0f, 40.0f);
                        addition =
                            std::max(addition, std::abs(sum - number("request_tau" + std::to_string(i))));
                    }
                }
            }
            max_error = std::max(max_error, error);
            max_addition = std::max(max_addition, addition);
            std::fprintf(out,
                         "%lld,%.9g,%d,%u",
                         static_cast<long long>(f.now_ns),
                         double(f.now_ns - origin) / 1e9,
                         int(p.route),
                         unsigned(p.recovery_phase));
            const auto values = [&](const auto& v) {
                for (auto x : v)
                    std::fprintf(out, ",%.9g", double(x));
            };
            values(p.measured_length);
            values(p.measured_angle);
            values(p.length_target);
            std::fprintf(out,
                         ",%.9g,%.9g,%.9g,%.9g,%.9g",
                         p.height_estimate,
                         p.height_reference,
                         p.height_trim,
                         p.body_pitch,
                         p.body_roll);
            values(p.axial_force);
            values(p.swing_torque);
            std::fprintf(out,
                         ",%u,%u,%u,%u",
                         unsigned(p.compensation_requested),
                         unsigned(p.spring_model_valid),
                         unsigned(p.gravity_model_valid),
                         unsigned(p.compensation_saturated));
            values(p.spring_delta);
            values(p.gravity_delta);
            std::fprintf(out, ",%.9g,%.9g,%.9g\n", error, addition, request.leg_length);
            OutputRecord submitted;
            submitted.dispatched = true;
            submitted.withdrawn = integer("withdrawn");
            submitted.fault_latched = integer("output_fault");
            submitted.applied.valid = integer("applied_valid");
            const auto mask = integer("accepted_mask");
            for (unsigned i = 0; i < 5; ++i)
                submitted.accepted[i] = bool(mask & (1LL << i));
            for (unsigned i = 0; i < 4; ++i)
                submitted.applied.hips[i] = number("applied_tau" + std::to_string(i));
            for (unsigned i = 0; i < 2; ++i)
                submitted.applied.wheels[i] = number("applied_w" + std::to_string(i));
            controller.submission(submitted);
            if (auto reset = controller.take_length_reset()) {
                request.leg_length = *reset;
                ++resets;
            }
            ++count;
        }
        // 3. 汇总过程、有效性与力矩差异。
        std::cout << "rows=" << count << " route_or_valid_mismatch=" << mismatch
                  << " max_candidate_error_Nm=" << max_error
                  << " max_normal_addition_error_Nm=" << max_addition << " leg_length_resets=" << resets
                  << '\n';
        return !count || mismatch || max_error > 0.002f || max_addition > 0.002f ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
