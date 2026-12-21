// 只读 25 维实录和时间戳图像。无 CAN、遥控和电机发送入口。
#include "control/rl/exp02_live.hpp"
#include "control/rl/exp02_trt.hpp"
#include "runtime/policy_worker.hpp"
#include <fstream>
#include <iostream>
#include <vector>

using namespace direct::control;

int main(int argc, char** argv) try {
    if (argc != 6)
        throw std::runtime_error("timed engine sha obs.f32 frame age_ms");
    exp02::Engine engine(argv[1], argv[2]);
    std::ifstream obs(argv[3], std::ios::binary);
    if (!obs)
        throw std::runtime_error("observations missing");
    for (int i=0; i<10; ++i)
        engine.run({}, {}, {});
    auto legacy = [](const PolicyInput&) -> exp02::Action { throw std::runtime_error("unexpected profile"); };
    exp02::Live<decltype(legacy),exp02::Engine> route(legacy, engine, std::stoll(argv[5])*1000000);
    exp02::Packet frame;
    PolicyWorker worker([&](const PolicyInput& input) {
        return route.infer(input, [&] {
            frame = exp02::latest(argv[4]);
            return frame;
        }, exp02::clock_ns);
    });
    PolicyInput in;
    in.profile = PolicyProfile::Step;
    in.generation = 1;
    in.step_prepare_ns = exp02::clock_ns();
    auto start = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    std::cout << "seq,frame,age_ms,queue_ms,infer_ms,total_ms,valid\n";
    while (obs.read(reinterpret_cast<char*>(in.observation.data()), sizeof(in.observation))) {
        std::this_thread::sleep_until(start + std::chrono::milliseconds(10*in.sequence));
        in.requested_ns = exp02::clock_ns();
        ++in.sequence;
        worker.submit(in);
        for (;;) {
            if (auto r = worker.take_result()) {
                const auto now = exp02::clock_ns();
                std::cout << in.sequence << ',' << frame.number << ',' << (now-frame.capture_ns)/1.e6 << ','
                          << (r->inference_begin_ns-in.requested_ns)/1.e6 << ','
                          << (r->inference_end_ns-r->inference_begin_ns)/1.e6 << ','
                          << (now-in.requested_ns)/1.e6 << ',' << r->valid << '\n';
                if (!r->valid || in.sequence != r->input.sequence)
                    return 2;
                break;
            }
            if (exp02::clock_ns()-in.requested_ns > 100000000)
                throw std::runtime_error("worker stalled");
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
    }
    return in.sequence && obs.gcount()==0 ? 0 : 1;
} catch(const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
