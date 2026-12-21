// 离线读取 step_record.py 的原始记录。用与控制端相同的条件逐帧复算，绝不输出电机指令。
#include "control/rl/step_vision.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

using namespace direct::control;

int main(int argc, char** argv) try {
    if (argc != 3 && argc != 4)
        throw std::invalid_argument("step_depth_replay RECORD_DIR MAX_GAP_MS [RULE_FILE]");
    const std::string dir = std::string(argv[1]) + "/";
    const auto gap = std::stoi(argv[2]);
    if (gap < 1 || gap > 100)
        throw std::invalid_argument("MAX_GAP_MS must be 1..100");
    StepDepthRule rule;
    if (argc == 4) {
        std::ifstream config(argv[3]);
        rule = StepDepthRule::read(config);
    }
    std::ifstream frames(dir + "frames.csv");
    std::ifstream input(dir + "input.f32", std::ios::binary);
    std::string line;
    if (!input || !std::getline(frames, line) || line.find("index,frame,device_ms,domain,arrival_ns,") != 0)
        throw std::runtime_error("missing or invalid depth recording");
    std::cout << "index,frame,arrival_ns,valid_pixels,hits,match,confirmed,first_trigger\n";
    StepVisionGate gate;
    gate.arm(0);
    bool triggered = false;
    int64_t last = 0;
    unsigned count = 0;
    while (std::getline(frames, line)) {
        std::istringstream row(line);
        std::string field;
        auto next = [&]() {
            if (!std::getline(row, field, ','))
                throw std::runtime_error("invalid frame row");
            return field;
        };
        const auto index = std::stoul(next());
        const auto number = std::stoull(next());
        next();
        next();
        const auto arrival = std::stoll(next());
        std::array<float, 48 * 27> depth{};
        if (index != count++ || arrival <= last ||
            !input.read(reinterpret_cast<char*>(depth.data()), sizeof(depth)))
            throw std::runtime_error("depth frame and index mismatch");
        last = arrival;
        // 旧记录没有单调采集时间，离线仅用到帧间隔，不能还原真实线程延迟。
        const auto sample = inspect_step_depth(depth, number, arrival, rule);
        const bool first = !triggered && gate.update(sample, arrival, int64_t(gap) * 1000000, rule.frames);
        triggered |= first;
        std::cout << index << ',' << number << ',' << arrival << ',' << sample.valid_pixels << ','
                  << sample.hits << ',' << sample.match << ',' << gate.consecutive << ',' << first << '\n';
    }
    if (!count || input.peek() != EOF)
        throw std::runtime_error("empty recording or trailing depth data");
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
