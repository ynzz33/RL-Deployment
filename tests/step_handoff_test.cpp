#include "step_scenario.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
using namespace step_test;

static void contacts() {
    const StepContact good{true,.15f,.15f,true,true,true,false,1.f};
    for (int fault=0;fault<9;++fault) {
        StepLanding landing;
        for (int i=0;i<296;++i) check(!landing.observe(good),"early landing");
        auto bad=good;
        switch(fault) {
            case 0: bad.valid=false; break;
            case 1: bad.left_past_m=.149f; break;
            case 2: bad.right_past_m=.149f; break;
            case 3: bad.in_lane=false; break;
            case 4: bad.left_top=false; break;
            case 5: bad.right_top=false; break;
            case 6: bad.wheel_side=true; break;
            case 7: bad.body_or_leg_n=1.001f; break;
            case 8: bad.body_or_leg_n=std::numeric_limits<float>::quiet_NaN(); break;
        }
        check(!landing.observe(bad) && landing.ticks()==0,"failed to reset contact streak");
        for (int i=0;i<3;++i) check(!landing.observe(good),"mixed tick accepted");
        for (int i=1;i<=300;++i) check(landing.observe(good)==(i==300),"30 complete policy ticks");
    }
}

static void faults() {
    auto r=request();
    r.step_selected=true;
    ChassisControl missing;
    auto x=missing.tick(sample(0),r);
    check(x.status==Status::PolicyUnavailable && !x.permit && !x.policy_requested,"missing Step engine");
    ChassisConfig cfg;
    cfg.rl.step_model_available=true;
    {
        auto conflict = r;
        conflict.jump_policy_standby = true;
        ChassisControl core(cfg);
        const auto rejected = core.tick(sample(0), conflict);
        check(rejected.status==Status::InvalidRequest && !rejected.permit,"mixed selectors");
        LiveInput ordinary;
        Dr16Sample rc{};
        rc.s1=rc.s2=1;
        rc.channels[3]=500;
        check(ordinary.remote(rc,900000000LL) && ordinary.remote(rc,1000000000LL),"jump fixture");
        const auto jump = ordinary.request(1000000000LL,true,true);
        check(jump.jump_policy_standby && jump.jump && !jump.step_selected,"default Jump changed");
    }
    {
        TickResult q{};
        StepHandoff stage;
        q.command=r;
        q.command.velocity=-1.f;
        stage.apply(q);
        check(q.command.velocity==0 && q.command.step_model_height==.35f,"no forced forward motion");
        q.command.step_selected=false;
        stage.apply(q);
        q.now_ns=600000000;
        q.command.velocity=2.f;
        stage.apply(q);
        check(q.step_wait_center && q.command.velocity==0 && q.leg_length_reset.has_value(),
              "held forward command resumed during handback");
    }
    for (int which=0;which<5;++which) {
        ChassisControl core(cfg);
        auto req=r;
        for (int i=0;i<=22;++i) {
            auto f=sample(i);
            if (i==22) {
                if (which==0) f.remote_valid=false;
                if (which==1) f.transport_fault=true;
                if (which==2) f.motor_received_ns[3]-=101000000;
                if (which==3) req={};
                if (which==4) core.notify_stop();
            }
            auto tick=core.tick(f,req);
            if (tick.policy_requested) {
                auto wrong=tick.policy;
                wrong.profile=PolicyProfile::Walk;
                check(!core.accept_policy({wrong,{},true},f.now_ns+1),"wrong profile accepted");
                check(core.accept_policy({tick.policy,{},true},f.now_ns+2),"test action");
            }
            if (i==20) check(tick.policy_profile==PolicyProfile::Step && tick.permit,"fixture did not enter Step");
            if (i==22) check(!tick.permit && !tick.candidate.valid && !tick.policy_requested,"unsafe fault output");
        }
    }
    ChassisControl core(cfg);
    for (int i=0;i<130;++i) {
        auto tick=core.tick(sample(i),r);
        if (tick.policy_requested) {
            PolicyResult bad{tick.policy,{},true};
            bad.action[0]=std::numeric_limits<float>::quiet_NaN();
            check(!core.accept_policy(bad,tick.now_ns+1),"NaN accepted");
        }
        if (i>=11) check(!tick.permit && !tick.candidate.valid,"invalid action retained");
        if (tick.fault_latched) {
            check(tick.status==Status::PolicyTimeout,"wrong timeout");
            return;
        }
    }
    throw std::runtime_error("missing timeout");
}

static void auto_step() {
    // i=100 碰沿，120 开始卸载，200 首次承重。持续至 300 才能交接。
    for (int test=0;test<12;++test) {
        StepHandoff handoff;
        bool observed=false;
        for (int i=0;i<1000;++i) {
            const auto fwd = i<100 ? 1.f : i<125 ? .1f : (test==2 ? -.6f : test==3 ? 0.f : .6f);
            auto f=sample(i);
            f.wheel_velocity.fill(fwd/ChassisCalibration::wheel_radius);
            f.remote_valid=true;
            if (test==6 && i==180) f.motor_received_ns[2]-=30000000;
            TickResult t{};
            t.tick=i; t.now_ns=f.now_ns; t.mode=Mode::Rl;
            t.command=request(); t.command.step_selected=true; t.command.velocity=1.5f;
            t.permit=t.candidate.valid=true; t.status=Status::Running;
            t.policy_requested=(i%10==0);
            auto& p=t.process;
            p.geometry_height_valid=p.air_valid=true;
            p.geometry_height=.30f;
            p.vertical_accel=i<100 || i>=500 || test==1 ? 0.f : i<300 ? 5.f : -5.f;
            p.support_force.fill(i>=120 && i<200 && test!=5 ? 0.f : 75.f);
            if (test==4 && i>=200) p.support_force[1]=35.f;
            if (test==7 && i==200) p.support_force[1]=0.f;
            if (test==10 && i==299) p.support_force[0]=35.f;
            if (test==11 && i==299) p.support_force[1]=0.f;
            if (test==8 && i>=150) {
                p.body_roll=.7f;
                p.body_pitch=.9f;
                f.wheel_velocity.fill(2.8f/ChassisCalibration::wheel_radius);
            }
            handoff.observe(t,f,(i>=100 && i<120)?1.2f:0.f,test!=9);
            handoff.apply(t);
            const int first = test>=10 ? 400 : test==7 ? 301 : 300;
            if (i<first) check(!t.step_completed,"handoff before 100 ms of dual load");
            if (test==0 && i==299)
                check(t.step_support_ticks==9 && t.step_phase==3,"99 ms boundary");
            if (test>=10 && i==299)
                check(!t.step_support_ticks && t.step_phase==2,"load interruption retained elapsed time");
            if (t.step_completed && !observed)
                check(i==first && t.step_handback && !t.command.step_selected && t.command.velocity==0 &&
                      t.command.yaw_rate==0 && t.step_phase==4 && t.step_support_ticks==10,
                      "Walk not selected at 100 ms of continuous dual load");
            if (t.step_completed) observed=true;
            if (test==0 && i>=800)
                check(!t.command.step_selected && t.step_completed && !t.step_rearmed &&
                      t.command.velocity==0 && t.step_switch_up,"held upper reentered Step");
        }
        check(observed==(test!=4 && test!=5 && test!=6 && test!=9),"automatic handoff classification");
        if (test!=0) continue;
        handoff.interrupt();
        auto select=[&](bool up,bool middle) {
            TickResult t{};t.command=request();t.command.step_selected=up;
            t.command.step_walk_switch=middle;
            handoff.apply(t);return t;
        };
        check(!select(true,false).command.step_selected,"session reset bypassed rearm");
        check(!select(false,false).step_rearmed,"wrong switch rearmed Step");
        check(!select(true,false).command.step_selected,"non-middle reentry");
        const auto mid=select(false,true);
        check(mid.step_rearmed && !mid.step_completed && !mid.command.step_selected,"middle did not rearm");
        check(select(true,false).command.step_selected,"next upper failed to select Step");
        check(select(false,true).step_handback,"manual handback lost");
    }
}

int main(int argc,char** argv) try {
    if (argc==2 && (std::string(argv[1])=="--estimate" || std::string(argv[1])=="--stream-estimate")) {
        const bool stream=std::string(argv[1])=="--stream-estimate";
        StepAscent estimator;
        StepAscent::Sample s{};
        uint64_t tick;
        bool policy;
        float pitch,roll;
        while (std::cin>>tick>>policy>>s.ns>>s.command>>s.left>>s.right>>s.force_l>>s.force_r
               >>pitch>>roll>>s.pitch_rate>>s.az>>s.geometry>>s.valid) {
            const auto prev=estimator.phase;
            estimator.observe(s,tick);
            if (stream) {
                if (tick%10==9) std::cout<<int(estimator.phase)<<std::endl;
                continue;
            }
            if (prev!=estimator.phase || tick%100==99)
                std::cout<<s.ns<<' '<<unsigned(estimator.phase)<<' '<<estimator.support_ticks<<' '
                         <<estimator.rise<<' '<<estimator.travel<<" 0\n";
            if (estimator.phase==StepAscent::Complete || estimator.phase==StepAscent::Rejected)
                break;
        }
        return 0;
    }
    if (argc==2 && std::string(argv[1])=="--contacts") {
        StepLanding observer;
        StepContact s;
        unsigned samples=0;
        while (std::cin>>s.valid>>s.left_past_m>>s.right_past_m>>s.in_lane>>s.left_top>>s.right_top
                       >>s.wheel_side>>s.body_or_leg_n) {
            ++samples;
            if (observer.observe(s)) {
                std::cout<<samples<<'\n';
                return 0;
            }
        }
        check(std::cin.eof() && samples && samples%10==0,"invalid contact replay");
        std::cout<<0<<'\n';
        return 0;
    }
    const bool external=argc==2 && std::string(argv[1])=="--host-onnx";
    if (argc>1 && !external) throw std::invalid_argument("unknown option");
    contacts();
    auto_step();
    faults();
    exercise_combined([](const PolicyInput&) { return std::array<float, action_size>{}; });
    std::cout<<std::setprecision(9);
    exercise([&](const PolicyInput& p) {
        std::array<float,action_size> a{};
        if (external) {
            std::cout<<int(p.profile);
            for (auto v:p.observation) std::cout<<' '<<v;
            for (auto v:p.history) std::cout<<' '<<v;
            std::cout<<std::endl;
            for (auto& v:a) check(bool(std::cin>>v) && std::isfinite(v),"invalid host prediction");
        } else a.fill(p.profile==PolicyProfile::Step ? 8.f : -.15f);
        return a;
    });
    std::cout<<"PASS step_pd=80 walk_pd=512 device_io=none\n";
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"FAIL "<<e.what()<<'\n';
    return 1;
}
