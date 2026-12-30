// 无电机入口：逐帧核对 Python 发布端与 C++ 消费端，再验证超龄后恢复。
#include "control/rl/exp02_live.hpp"
#include <fstream>
#include <iostream>
using namespace direct::control;
namespace x = direct::control::exp02;

struct Probe {
    x::Result run(const x::Obs&, const x::Depth&, const x::State& state) {
        x::Result result;
        result.action[0] = state[0];
        result.state[0] = state[0] + 1;
        result.state[x::history_valid] = 1;
        return result;
    }
};

void require(bool condition) {
    if (!condition)
        throw std::runtime_error("packet test failed");
}

int main(int argc, char** argv) try {
    require(argc == 3);
    std::ifstream ref(argv[1], std::ios::binary);
    std::string path;
    x::Packet p;
    int count = 0;
    while (std::getline(std::cin, path)) {
        x::Depth expected;
        require(bool(ref.read(reinterpret_cast<char*>(expected.data()), sizeof(expected))));
        p = x::latest(path);
        require(p.depth == expected && p.capture_ns <= p.arrival_ns && x::finite(p.depth));
        ++count;
        std::cout << "OK" << std::endl;
    }
    require(count == std::stoi(argv[2]) && count > 0 && ref.peek() == EOF);
    auto legacy = [](const PolicyInput&) { return x::Action{}; };
    Probe probe;
    x::Live<decltype(legacy), Probe> route(legacy, probe, 50000000);
    PolicyInput in;
    in.profile = PolicyProfile::Step;
    in.step_prepare_ns = p.capture_ns - 1000000;
    in.requested_ns = p.arrival_ns;
    auto call = [&] {
        ++in.sequence;
        return route.infer(in, [&] { return p; }, [&] { return in.requested_ns; });
    };
    require(call()[0] == 0);
    in.requested_ns += 10000000;
    require(call()[0] == 1);
    auto reject = [&] {
        try { call(); } catch (const std::runtime_error&) { return; }
        throw std::runtime_error("accepted stale input");
    };
    in.requested_ns += 60000000;
    reject();
    in.requested_ns += 10000000;
    p.capture_ns = p.arrival_ns = in.requested_ns;
    ++p.number;
    require(call()[0] == 2);
    in.profile = PolicyProfile::Walk;
    call();
    in.profile = PolicyProfile::Step;
    in.step_prepare_ns = p.capture_ns - 1;
    require(call()[0] == 0);
    std::cerr << "packet equality, expiry, recovery and reentry OK frames=" << count << '\n';
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
