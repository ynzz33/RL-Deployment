#include "step_scenario.hpp"
#include "control/rl/policy_router.hpp"
#include "control/rl/exp02_trt.hpp"
#include "control/rl/exp02_live.hpp"
#include <fstream>
#include <iostream>
using namespace step_test;
namespace v = direct::control::exp02;
static void vectors(PolicyRouter& route,PolicyProfile profile,const char* path) {
    std::ifstream data(path,std::ios::binary);
    float worst=0;
    for(int i=0;i<256;++i){
        PolicyInput p{};
        p.profile=profile;
        v::Action expected{};
        auto read=[&](auto& a){data.read(reinterpret_cast<char*>(a.data()),sizeof(a)); check(bool(data),"bad vector");};
        read(p.observation);read(p.history);read(expected);
        auto out=route(p);
        check(v::finite(expected) && v::finite(out),"nonfinite");
        for(size_t k=0;k<out.size();++k) worst=std::max(worst,std::abs(out[k]-expected[k]));
    }
    std::cout<<"profile="<<int(profile)<<" 256 vectors max_abs="<<worst<<std::endl;
    check(worst<1e-4f && data.peek()==EOF,"vector mismatch");
}
int main(int argc,char** argv) try {
    check(argc==9,"walk sha step sha jump sha walk.bin jump.bin");
    TensorRtPolicy walk(argv[1],argv[2]), jump(argv[5],argv[6]);
    v::Engine step(argv[3],argv[4]);
    for(int i=0;i<5;++i) step.run({}, {}, {});
    PolicyRouter legacy{walk,&jump,nullptr};
    vectors(legacy,PolicyProfile::Walk,argv[7]);
    vectors(legacy,PolicyProfile::Jump,argv[8]);
    v::Live<PolicyRouter,v::Engine> live(legacy,step,100000000);
    ChassisConfig cfg;
    cfg.rl.step_model_available=cfg.rl.jump_model_available=cfg.rl.aa_v20_direct=true;
    cfg.rl.step_vision_max_age_ns=100000000;
    cfg.rl.step_confirm_frames=aa_step_rule.frames;
    ChassisControl core(cfg);
    PolicyResult result{};
    int steps=0,walks=0,applied=0;
    v::Packet packet{};
    packet.magic=v::packet_magic;
    packet.depth.fill((.68f-.25f)/2.25f);
    for(int i=0;i<=300;++i){
        auto f=sample(i);
        f.remote_s1=f.remote_s2=1;
        auto r=request();
        r.step_standby=true;
        r.forward_stick=.5f;
        r.velocity=1.5f;
        if(result.valid){
            check(core.accept_policy(result,f.now_ns),"policy rejected");
            result={};
        }
        auto t=core.tick(f,r);
        check(!t.fault_latched,"fault");
        if(t.capture.pd_tick && t.capture.applied_valid) ++applied;
        if(i%33==5){
            ++packet.number;
            packet.arrival_ns=packet.capture_ns=f.now_ns;
        }
        if(!t.policy_requested) continue;
        auto& p=t.policy;
        result.input=p;
        result.action=live.infer(p,[&]{return packet;},[&]{return f.now_ns;});
        result.valid=true;
        if(packet.number) result.step_depth=inspect_step_depth(packet.depth,packet.number,packet.capture_ns,aa_step_rule);
        if(p.profile==PolicyProfile::Step) ++steps;
        if(p.profile==PolicyProfile::Walk) ++walks;
    }
    std::cout<<"AA v20 synthetic 301 ticks walk="<<walks<<" step="<<steps<<" applied_pd="<<applied<<std::endl;
    check(steps && walks && applied,"missing profiles or PD");
    int jumps=0;
    v::Frames frames;
    v::Router<PolicyRouter,v::Engine> route(legacy,step,frames,100000000);
    bool selected=false;
    exercise_combined([&](const PolicyInput& p){
        if(p.profile==PolicyProfile::Jump) ++jumps;
        if(p.profile==PolicyProfile::Step){
            if(!selected) route.enter(p.generation,p.requested_ns-1);
            frames.publish(packet.depth,p.requested_ns);
        }
        selected=p.profile==PolicyProfile::Step;
        return route(p);
    });
    check(jumps>0,"no Jump");
    std::cout<<"PASS combined selector 901 ticks jump="<<jumps<<" device_io=none\n";
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
