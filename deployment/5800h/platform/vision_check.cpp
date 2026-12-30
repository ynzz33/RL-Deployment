#include "control/rl/exp02_live.hpp"
#include "control/rl/exp02_trt.hpp"
#include <thread>
#include <iostream>
#include <vector>
using namespace direct::control;
namespace x = direct::control::exp02;
int main(int argc,char**argv) try {
    if(argc!=3) return 2;
    x::Engine engine(argv[1],"a7cfea82fbf41192d423f3ecea3c566d8f556dd1f966c20846a4cef957113702");
    for(int i=0;i<5;++i) engine.run({},{},{});
    auto unused=[](const PolicyInput&)->x::Action {throw std::runtime_error("unexpected profile");};
    x::Live<decltype(unused),x::Engine> live(unused,engine,100000000);
    PolicyInput p{};
    p.generation=1;
    p.profile=PolicyProfile::Step;
    p.step_prepare_ns=x::clock_ns();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    auto next=std::chrono::steady_clock::now();
    std::vector<double> age,latency;
    uint64_t n=0,missing=0,frames=0;
    for(int i=0;i<3000;++i) {
        std::this_thread::sleep_until(next);
        p.requested_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(next.time_since_epoch()).count();
        next+=std::chrono::milliseconds(10);
        p.sequence=i+1;
        auto packet=x::latest(argv[2]);
        age.push_back((x::clock_ns()-packet.capture_ns)/1e6);
        if(packet.number!=n) {
            if(n) missing+=packet.number-n-1;
            n=packet.number; ++frames;
        }
        auto act=live.infer(p,[&]{return packet;},x::clock_ns);
        if(!x::finite(act)) return 3;
        latency.push_back((x::clock_ns()-p.requested_ns)/1e6);
    }
    std::sort(age.begin(),age.end());std::sort(latency.begin(),latency.end());
    std::cout<<"Step ticks=3000 frames="<<frames<<" missed_by_reader="<<missing<<" age_ms_p99="<<age[2970]<<" max="<<age.back()<<" schedule_to_output_ms_p99="<<latency[2970]<<" max="<<latency.back()<<std::endl;
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
