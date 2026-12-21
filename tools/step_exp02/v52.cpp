// v52 遥控、策略及 PD 回放，无 CAN 发送器。深度记录使用相对采集时间戳。
#include "../../tests/step_scenario.hpp"
#include "control/rl/exp02_router.hpp"
#include <cstdio>
#include <fstream>
#include <iostream>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#ifdef EXP02_NATIVE
#include "control/rl/exp02_live.hpp"
#include "runtime/policy_worker.hpp"
#include "control/rl/exp02_trt.hpp"
#include "control/rl/policy_router.hpp"
#endif

using namespace step_test;
namespace vision = direct::control::exp02;
static_assert(JumpPolicyConfig::output_scale == 1.f, "Expected v52 Jump");

struct Record {
    int64_t ns;
    vision::Depth depth;
};

// 时间戳从首帧开始，Z16 每张固定 848×480，缩放系数来自相机。
std::vector<Record> load(const char* path) {
    std::ifstream f(path, std::ios::binary);
    std::vector<Record> records;
    std::vector<uint16_t> raw(848 * 480);
    float scale = 0;
    f.read(reinterpret_cast<char*>(&scale), sizeof(scale));
    while (f.peek() != EOF) {
        int64_t ns = 0;
        f.read(reinterpret_cast<char*>(&ns), sizeof(ns));
        f.read(reinterpret_cast<char*>(raw.data()), raw.size() * sizeof(uint16_t));
        check(f && (records.empty() ? ns == 0 : ns > records.back().ns), "bad Z16 stream");
        records.push_back({ns, vision::preprocess(raw.data(), 848, scale)});
    }
    check(!records.empty(), "no depth data");
    return records;
}

template<class Legacy, class Vision>
void replay(Legacy& legacy, Vision& engine, const std::vector<Record>& records, int64_t age_ns) {
    exercise(legacy);
    exercise_combined(legacy);
    for (bool combined : {false, true}) {
        vision::Frames frames;
        vision::Router<Legacy, Vision> route(legacy, engine, frames, age_ns);
        size_t next = 0;
        int64_t start = 0;
        unsigned steps = 0, entries = 0;
        bool selected = false;
        auto infer = [&](const PolicyInput& input) {
            const bool step = input.profile == PolicyProfile::Step;
            if (step && !selected) {
                // 模拟切入后 1 ms 收到第一帧。每次进入重放同一段相机记录。
                start = input.requested_ns;
                route.enter(input.generation, start - 1000000);
                next = 0;
                ++entries;
            }
            selected = step;
            if (step) {
                while (next < records.size() && records[next].ns <= input.requested_ns - start) {
                    frames.publish(records[next].depth, start + records[next].ns);
                    ++next;
                }
                ++steps;
            }
            return route(input);
        };
        if (combined)
            exercise_combined(infer);
        else
            exercise(infer);
        check(entries == (combined ? 2u : 1u) && steps == (combined ? 14u : 40u), "wrong vision count");
        std::cerr << "v52 exp02 entries=" << entries << " steps=" << steps << " device_io=none\n";
    }
}

#ifdef EXP02_NATIVE
// 实际后台线程与控制核心，模拟调度时间。记录同时覆盖无效输入锁定和重新切档。
void worker_replay(PolicyRouter& legacy, vision::Engine& engine,
                   const std::vector<Record>& records, int64_t age_ns) {
    for (bool combined : {false, true}) {
        vision::Live<PolicyRouter, vision::Engine> route(legacy, engine, age_ns);
        vision::Packet packet{};
        PolicyWorker worker([&](const PolicyInput& p) {
            return route.infer(p, [&] { return packet; }, [&] { return p.requested_ns; });
        });
        unsigned calls = 0;
        size_t index = 0;
        int64_t start = 0;
        bool selected = false;
        auto infer = [&](const PolicyInput& in) {
            if (in.profile == PolicyProfile::Step) {
                check(in.step_prepare_ns > 0 && in.step_prepare_ns < in.requested_ns, "missing RC preparation");
                if (!selected)
                    start = in.requested_ns - records.at(index).ns;
                selected = true;
                while (index < records.size() && start + records[index].ns <= in.requested_ns) {
                    packet.magic = vision::packet_magic;
                    packet.arrival_ns = packet.capture_ns = start + records[index].ns;
                    packet.number = index + 1;
                    packet.depth = records[index++].depth;
                }
                ++calls;
            } else {
                selected = false;
            }
            worker.submit(in);
            const auto until = vision::clock_ns() + 1000000000;
            while (vision::clock_ns() < until) {
                if (auto result = worker.take_result()) {
                    check(result->valid && result->input.sequence == in.sequence, "invalid exp02 worker result");
                    return result->action;
                }
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
            throw std::runtime_error("worker stalled");
        };
        if (combined)
            exercise_combined(infer);
        else
            exercise(infer);
        std::cerr << "worker + PD exp02 steps=" << calls << " simulated time, device_io=none\n";
    }
}
#else
template<class T>
void send_data(const T& data) {
    check(std::fwrite(data.data(), sizeof(data), 1, stdout) == 1, "pipe write failed");
}

template<class T>
void receive(T& data) {
    std::fflush(stdout);
    check(std::fread(data.data(), sizeof(data), 1, stdin) == 1, "missing ONNX result");
}

struct HostVision {
    vision::Result run(const vision::Obs& obs, const vision::Depth& depth, const vision::State& state) {
        std::putchar(4);
        send_data(obs);
        send_data(depth);
        send_data(state);
        vision::Result result;
        receive(result.action);
        receive(result.state);
        return result;
    }
};
#endif

int main(int argc, char** argv) try {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
#ifdef EXP02_NATIVE
    check(argc == 11, "depth.bin age_ms walk sha step sha jump sha exp02 sha");
    TensorRtPolicy walk(argv[3], argv[4]), step(argv[5], argv[6]), jump(argv[7], argv[8]);
    PolicyRouter legacy{walk, &jump, nullptr, &step};
    vision::Engine engine(argv[9], argv[10]);
#else
    check(argc == 3, "depth.bin age_ms");
    HostVision engine;
    auto legacy = [](const PolicyInput& input) {
        std::putchar(int(input.profile));
        send_data(input.observation);
        send_data(input.history);
        vision::Action action;
        receive(action);
        return action;
    };
#endif
    const auto age = std::stoi(argv[2]);
    check(age > 0, "invalid replay frame age");
    const auto records = load(argv[1]);
    replay(legacy, engine, records, int64_t(age) * 1000000);
#ifdef EXP02_NATIVE
    worker_replay(legacy, engine, records, int64_t(age) * 1000000);
#endif
    return 0;
} catch (const std::exception& e) {
    std::cerr << "v52 replay failed: " << e.what() << '\n';
    return 1;
}
