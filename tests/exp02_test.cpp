#include "control/rl/exp02.hpp"
#include <iostream>
#include <vector>

using namespace direct::control::exp02;

void check(bool ok) {
    if (!ok)
        throw std::logic_error("exp02 test failed");
}

template<class F>
void reject(F fn) {
    try {
        fn();
    } catch (const std::runtime_error&) {
        return;
    }
    throw std::logic_error("invalid input accepted");
}

struct Probe {
    int calls = 0;
    bool corrupt = false;
    bool masked = false;
    Result run(const Obs& obs, const Depth& depth, const State& state) {
        check(masked ? depth == Depth{} : depth[3] > .33f && depth[3] < .34f);
        check(state[0] == calls && obs[19] == (calls ? 100.f : 0.f));
        Result result;
        result.action[0] = 101;
        result.state[0] = ++calls;
        result.state[history_valid] = 1;
        check(state[231] == 3 * (calls - 1));
        result.state[231] = 3 * calls;
        if (corrupt)
            result.state[10] = NAN;
        return result;
    }
};

int main() {
    std::vector<uint16_t> raw(480 * 850, 1000);
    raw[8 * 850 + 79] = 2500;
    raw[8 * 850 + 97] = 2501;
    raw[8 * 850 + 114] = 249;
    raw[471 * 850 + 839] = 0;
    const auto d = preprocess(raw.data(), 850, .001f);
    check(d[0] == 0 && d[2] == 0 && d[4] == 1 && d[5] == 0 && d[6] == 0 && d.back() == 0);
    Frames frames;
    Session s;
    Probe p;
    const auto step = [&](int i) { return s.step(p, frames, {}, i, i * 10000000LL, 20000000); };
    s.reset(0);
    reject([&] { step(1); });
    s.reset(0);
    frames.publish(d, 1);
    p.masked = true;
    check(s.step(p, frames, {}, 1, 10000000, 20000000, true)[0] == 100);
    p.masked = false;
    step(2);
    reject([&] { step(3); }); // 帧龄超限
    frames.publish(d, 31000000);
    step(4); // 新帧恢复，沿用第 2 拍状态。
    check(p.calls == 3);
    s.reset(40000000);
    reject([&] { step(5); }); // 复位前缓存
    s.reset(50000000);
    frames.publish(d, 51000000);
    p.calls = 0;
    step(6);
    reject([&] { step(6); });
    s.reset(60000000);
    frames.publish({}, 61000000);
    p.calls = 0;
    p.masked = true;
    step(7); // 非停车时相机本身输出全零。
    frames.publish({}, 71000000);
    check(s.step(p, frames, {}, 8, 80000000, 20000000, true)[0] == 100);
    frames.publish(d, 81000000);
    p.masked = false;
    step(9); // 恢复新图，Probe 校验状态与上拍动作没有重置。
    check(p.calls == 3);
    s.reset(90000000);
    frames.publish(d, 91000000);
    p.calls = 0;
    p.corrupt = true;
    reject([&] { step(10); });
    check(p.calls == 1);
    p.corrupt = false;
    p.calls = 0;
    frames.publish(d, 101000000);
    step(11); // 非有限输出没有污染状态。
    std::cout << "exp02 depth, state, reset and faults OK\n";
}
