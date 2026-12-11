// 从 CSV 重放输入并记录输出，不连接设备。
#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <filesystem>

using namespace direct::control;

namespace {
using File = std::unique_ptr<FILE, decltype(&std::fclose)>;

File new_file(const std::string& path) {
    File file(std::fopen(path.c_str(), "wx"), &std::fclose);
    if (!file)
        throw std::runtime_error("Cannot exclusively create " + path);
    return file;
}

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> values;
    std::stringstream input(line);
    std::string value;
    while (std::getline(input, value, ',')) {
        if (!value.empty() && value.back() == '\r')
            value.pop_back();
        values.push_back(value);
    }
    return values;
}

class Table {
public:
    explicit Table(const std::string& path) : file_(path) {
        std::string header;
        if (!file_ || !std::getline(file_, header))
            throw std::runtime_error("Cannot read header: " + path);
        const auto names = split(header);
        for (unsigned i = 0; i < names.size(); ++i)
            if (!columns_.emplace(names[i], i).second)
                throw std::runtime_error("Duplicate CSV column");
    }

    bool next() {
        std::string line;
        if (!std::getline(file_, line)) {
            if (!file_.eof())
                throw std::runtime_error("CSV read error");
            return false;
        }
        row_ = split(line);
        if (row_.size() != columns_.size())
            throw std::runtime_error("CSV row width mismatch");
        return true;
    }

    std::string cell(const std::string& name) const {
        return row_.at(columns_.at(name));
    }

    bool has(const std::string& name) const {
        return columns_.find(name) != columns_.end();
    }

    float number(const std::string& name) const {
        const auto value = cell(name);
        std::size_t end = 0;
        const float result = std::stof(value, &end);
        if (end != value.size())
            throw std::runtime_error("Invalid number in " + name);
        return result;
    }

    int64_t integer(const std::string& name) const {
        const auto value = cell(name);
        std::size_t end = 0;
        const int64_t result = std::stoll(value, &end);
        if (end != value.size())
            throw std::runtime_error("Invalid integer in " + name);
        return result;
    }

    bool flag(const std::string& name) const {
        const auto value = integer(name);
        if (value != 0 && value != 1)
            throw std::runtime_error("Boolean must be 0 or 1");
        return value == 1;
    }

private:
    std::ifstream file_;
    std::map<std::string, unsigned> columns_;
    std::vector<std::string> row_;
};

struct ReplaySender : MotorSender {
    uint64_t count = 0;

    bool send(const MotorFrame&) noexcept override {
        ++count;
        return true;
    }
};

constexpr const char* schema =
    "now_ns,mode,enabled,permit,normal,vx,yaw_rate,leg_length,q0,q1,q2,q3,dq0,dq1,dq2,dq3,w0,w1,qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,gx,gy,gz,ax,ay,az,motors_valid,hips_enabled,imu_valid,motor_age_ns,imu_age_ns,rc_valid,rc_age_ns\n";

void example(const std::string& directory) {
    if (!std::filesystem::create_directory(directory))
        throw std::runtime_error("Example directory already exists");
    const auto folder = std::filesystem::path(directory);
    auto frames = new_file((folder / "frames.csv").string());
    auto actions = new_file((folder / "actions.csv").string());
    std::fputs(schema, frames.get());
    std::fputs("requested_ns,a0,a1,a2,a3,a4,a5\n", actions.get());
    for (int i = 0; i < 400; ++i) {
        const char* mode = i < 100 ? "lqr" : (i < 350 ? "rl" : "idle");
        std::fprintf(
            frames.get(),
            "%lld,%s,1,1,1,0,0,0.15,-0.4,0.4,-0.4,0.4,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,0,0,1,0\n",
            static_cast<long long>(i + 1) * 1000000,
            mode);
        if (i >= 110 && i < 350 && i % 10 == 0)
            std::fprintf(
                actions.get(), "%lld,0.1,-0.2,0.3,0.4,-0.5,-0.6\n", static_cast<long long>(i + 1) * 1000000);
    }
    if (std::ferror(frames.get()) || std::ferror(actions.get()) || std::fflush(frames.get()) != 0 ||
        std::fflush(actions.get()) != 0)
        throw std::runtime_error("Example write error");
    std::cout << "Synthetic example: " << directory << '\n';
}

FeedbackFrame read_frame(const Table& row) {
    FeedbackFrame in{};
    in.now_ns = row.integer("now_ns");
    const auto motor_age = row.integer("motor_age_ns"), imu_age = row.integer("imu_age_ns");
    if (in.now_ns < 0 || motor_age < 0 || imu_age < 0 || motor_age > in.now_ns || imu_age > in.now_ns)
        throw std::runtime_error("Invalid input timestamp/age");
    for (unsigned i = 0; i < 4; ++i) {
        in.hip_position[i] = row.number("q" + std::to_string(i));
        in.hip_velocity[i] = row.number("dq" + std::to_string(i));
    }
    in.wheel_velocity = {row.number("w0"), row.number("w1")};
    in.imu.quaternion = {row.number("qw"), row.number("qx"), row.number("qy"), row.number("qz")};
    in.imu.euler_deg = {row.number("roll_deg"), row.number("pitch_deg"), row.number("yaw_deg")};
    in.imu.gyro_deg_s = {row.number("gx"), row.number("gy"), row.number("gz")};
    in.imu.acc_g = {row.number("ax"), row.number("ay"), row.number("az")};
    in.motors_valid = row.flag("motors_valid");
    in.hips_enabled = row.flag("hips_enabled");
    in.imu_valid = row.flag("imu_valid");
    in.motor_received_ns.fill(in.now_ns - motor_age);
    in.imu_received_ns = in.now_ns - imu_age;
    if (row.has("rc_valid") && row.has("rc_age_ns")) {
        const auto age = row.integer("rc_age_ns");
        if (age < 0 || age > in.now_ns)
            throw std::runtime_error("Invalid RC timestamp/age");
        in.remote_received_ns = in.now_ns - age;
        in.remote_valid = row.flag("rc_valid");
    } // 兼容读取没有遥控时间戳的旧记录，但这些记录不能授予出力许可。
    if (row.has("hip_fault"))
        in.hip_fault_confirmed = row.flag("hip_fault");
    return in;
}

ControlRequest read_request(const Table& row) {
    ControlRequest request{};
    const auto mode = row.cell("mode");
    if (mode == "lqr")
        request.mode = Mode::Lqr;
    else if (mode == "rl")
        request.mode = Mode::Rl;
    else if (mode == "compensation")
        request.mode = Mode::Compensation;
    else if (mode != "idle")
        throw std::runtime_error("Mode must be idle, lqr, rl or compensation");
    request.operator_enabled = row.flag("enabled");
    request.output_permitted = row.flag("permit");
    request.normal_balance = row.flag("normal");
    request.velocity = row.number("vx");
    request.yaw_rate = row.number("yaw_rate");
    request.leg_length = row.number("leg_length");
    return request;
}
}

int main(int argc, char** argv) {
    try {
        if (argc == 3 && std::string(argv[1]) == "--write-example") {
            example(argv[2]);
            return 0;
        }
        if ((argc != 5 && argc != 7) || std::string(argv[1]) != "--replay" ||
            std::string(argv[3]) != "--output" || (argc == 7 && std::string(argv[5]) != "--actions")) {
            std::cerr
                << "Usage: jetson_control_replay --replay frames.csv --output new.csv [--actions actions.csv]\n"
                << "       jetson_control_replay --write-example new_directory\n";
            return 2;
        }
        // 1. 读取可选策略动作、输入表和输出目标。
        std::map<int64_t, std::array<float, action_size>> actions;
        if (argc == 7) {
            Table recorded(argv[6]);
            while (recorded.next()) {
                std::array<float, action_size> action{};
                for (unsigned i = 0; i < action_size; ++i)
                    action[i] = recorded.number("a" + std::to_string(i));
                if (!actions.emplace(recorded.integer("requested_ns"), action).second)
                    throw std::runtime_error("Duplicate policy timestamp");
            }
        }
        Table source(argv[2]);
        auto destination = new_file(argv[4]);
        std::fputs(
            "now_ns,mode,status,dispatch,permit,candidate_valid,applied_valid,policy_sequence,h0,h1,h2,h3,w0,w1\n",
            destination.get());
        ChassisControl core;
        MotorOutput motors;
        ReplaySender sender;
        uint64_t rows = 0, valid = 0, policies = 0;
        // 2. 逐行推进真实控制代码，通过替身记录输出。
        while (source.next()) {
            const auto frame = read_frame(source);
            const auto result = core.tick(frame, read_request(source));
            const auto output = motors.apply(result, sender);
            if (output.fault_latched)
                core.notify_transport_fault();
            std::fprintf(
                destination.get(),
                "%lld,%d,%d,%u,%u,%u,%u,%llu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                static_cast<long long>(frame.now_ns),
                int(result.mode),
                int(result.status),
                unsigned(result.dispatch),
                unsigned(result.permit),
                unsigned(result.candidate.valid),
                unsigned(output.applied.valid),
                static_cast<unsigned long long>(result.policy_requested ? result.policy.sequence : 0),
                result.candidate.hips[0],
                result.candidate.hips[1],
                result.candidate.hips[2],
                result.candidate.hips[3],
                result.candidate.wheels[0],
                result.candidate.wheels[1]);
            ++rows;
            valid += result.candidate.valid;
            if (result.policy_requested) {
                ++policies;
                const auto found = actions.find(result.policy.requested_ns);
                if (found != actions.end())
                    core.accept_policy({result.policy, found->second, true}, frame.now_ns);
            }
        }
        // 3. 检查日志写入并报告回放统计。
        if (std::ferror(destination.get()) || std::fflush(destination.get()) != 0)
            throw std::runtime_error("Control log write failed");
        std::cout << "replay_rows=" << rows << " valid_candidates=" << valid
                  << " policy_requests=" << policies << " simulated_submissions=" << sender.count << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
