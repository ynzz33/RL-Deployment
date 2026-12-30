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
    const bool compare = argc == 10 && std::string(argv[9]) == "--alt-walk";
    const bool impact = argc == 10 && std::string(argv[9]) == "--impact25";
    check(argc==9 || compare || impact,"walk sha step sha jump_or_walk2 sha walk.bin second.bin [--alt-walk|--impact25]");
    TensorRtPolicy walk(argv[1],argv[2]), second(argv[5],argv[6]);
    v::Engine step(argv[3],argv[4]);
    for(int i=0;i<5;++i) step.run({}, {}, {});
    PolicyRouter legacy{walk,compare ? nullptr : &second,nullptr,nullptr,compare ? &second : nullptr};
    const bool recurrent = walk.recurrent_walk();
    if (!recurrent)
        vectors(legacy,PolicyProfile::Walk,argv[7]);
    vectors(legacy,compare ? PolicyProfile::WalkAlt : PolicyProfile::Jump,argv[8]);
    v::Live<PolicyRouter,v::Engine> live(legacy,step,100000000);
    ChassisConfig cfg;
    cfg.rl.recurrent_walk = recurrent;
    cfg.rl.step_model_available=cfg.rl.aa_v20_direct=true;
    cfg.rl.jump_model_available=!compare;
    cfg.rl.alt_walk_model_available=compare;
    cfg.rl.step_vision_max_age_ns=100000000;
    cfg.rl.step_confirm_frames=aa_step_rule.frames;
    if (impact) {
        cfg.rl.walk8300 = true;
        cfg.rl.step_forward_limit = 1.4f;
    }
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
        r.forward_stick=impact ? 1.f : .5f;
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
        if (impact && p.profile == PolicyProfile::Step)
            check(std::abs(t.command.velocity - 1.4f) < 1.e-6f &&
                      std::abs(p.observation[6] - 2.8f) < 1.e-6f &&
                      p.observation[7] == 0.f && p.observation[8] == 1.75f,
                  "impact25 full stick must request 1.4 m/s");
        if (impact && p.profile == PolicyProfile::Walk)
            check(std::abs(p.observation[6] - .08f * (walks + 1)) < 1.e-5f, "Walk 8300 command ramp");
        result.input=p;
        result.action=live.infer(p,[&]{return packet;},[&]{return f.now_ns;});
        if (impact && p.profile == PolicyProfile::Step) {
            const auto trace = live.trace();
            check(trace.frame == packet.number && trace.capture_ns == packet.capture_ns &&
                  v::finite(trace.impact), "Step trace mismatch");
        }
        if (p.walk_memory)
            result.walk_next = walk.walk_output();
        result.valid=true;
        if(packet.number) result.step_depth=inspect_step_depth(packet.depth,packet.number,packet.capture_ns,aa_step_rule);
        if(p.profile==PolicyProfile::Step) ++steps;
        if(p.profile==PolicyProfile::Walk) ++walks;
    }
    std::cout<<"AA v20 synthetic 301 ticks walk="<<walks<<" step="<<steps<<" applied_pd="<<applied<<std::endl;
    check(steps && walks && applied,"missing profiles or PD");
    if (compare) {
        // 同一会话按真实拨杆确认时序切换两套 Walk，检查实际采用的 PD 动作来源。
        LiveInput input(cfg);
        ChassisControl chassis(cfg);
        Dr16Sample rc{};
        rc.s1 = 1;
        rc.s2 = 3;
        check(input.remote(rc, sample(-120).now_ns) && input.remote(rc, sample(-20).now_ns),
              "confirm primary Walk");
        PolicyResult reply{};
        int alt_pd = 0, primary_pd = 0;
        for (int i=0; i<=400; ++i) {
            auto f = sample(i);
            rc.s2 = i >= 40 && i < 200 ? 2 : 3;
            rc.channels[1] = 660;
            rc.channels[3] = i >= 160 ? 660 : 0;
            check(input.remote(rc, f.now_ns), "comparison switches");
            f.remote_s1 = rc.s1;
            f.remote_s2 = rc.s2;
            if (reply.valid) {
                check(chassis.accept_policy(reply,f.now_ns),"comparison result rejected");
                reply = {};
            }
            auto t = chassis.tick(f,input.request(f.now_ns,true,true));
            check(t.permit && t.candidate.valid && !t.fault_latched && !t.command.jump &&
                      !t.command.spin && t.command.velocity == 3.f, "comparison command changed");
            const auto expected = [](int ms) {
                return ms >= 140 && ms < 300 ? PolicyProfile::WalkAlt : PolicyProfile::Walk;
            };
            if (t.policy_requested) {
                check(t.policy.profile == expected(i),"wrong requested Walk");
                reply.input = t.policy;
                reply.action = live.infer(t.policy,[&]{return packet;},[&]{return f.now_ns;});
                reply.valid = true;
            }
            if (t.capture.pd_tick && t.capture.applied_valid) {
                const auto actual = t.capture.applied.input.profile;
                check(actual == expected(i-1),"wrong applied Walk");
                if (actual == PolicyProfile::WalkAlt) ++alt_pd;
                if (i>300 && actual == PolicyProfile::Walk) ++primary_pd;
            }
        }
        check(alt_pd && primary_pd,"missing 0 -> 4 -> 0 handover");
        std::cout<<"PASS Walk 0 -> 4 -> 0, alt_pd="<<alt_pd<<" device_io=none\n";
        return 0;
    }
    int jumps=0;
    v::Frames frames;
    v::Router<PolicyRouter,v::Engine> route(legacy,step,frames,100000000);
    bool selected=false;
    std::function<WalkMemory()> read_state;
    if (recurrent)
        read_state = [&] { return walk.walk_output(); };
    exercise_combined([&](const PolicyInput& p){
        if(p.profile==PolicyProfile::Jump) ++jumps;
        if(p.profile==PolicyProfile::Step){
            if(!selected) route.enter(p.generation,p.requested_ns-1);
            frames.publish(packet.depth,p.requested_ns);
        }
        selected=p.profile==PolicyProfile::Step;
        return route(p);
    }, read_state);
    check(jumps>0,"no Jump");
    std::cout<<"PASS combined selector 901 ticks jump="<<jumps<<" device_io=none\n";
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
