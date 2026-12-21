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
        ChassisControl limits(cfg);
        auto walk=request();
        walk.velocity=3.f;
        auto w=limits.tick(sample(0),walk);
        check(w.command.velocity==3.f,"Walk forward limit is not 3 m/s");
        walk.velocity=-3.f;
        w=limits.tick(sample(1),walk);
        check(w.command.velocity==-3.f,"Walk reverse limit changed");
        auto step=r;
        step.velocity=2.f;
        ChassisControl step_limits(cfg);
        auto s=step_limits.tick(sample(0),step);
        check(s.command.velocity==0 && !s.step_auto,"Step started on entry");
    }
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
    // 接近超过 1500 ms 后仍可碰沿；碰沿后松杆、重复冲击、切档及 299/300 ms 边界。
    for (int test=0; test<7; ++test) {
        const int impact = test==5 ? 2000 : 100;
        const int exit_ms = test==6 ? 125 : 3000;
        StepHandoff handoff;
        for (int i=0;i<=3100;++i) {
            auto f=sample(i);
            const bool shock=i==impact || (test==0 && i==impact+25);
            f.wheel_velocity.fill((shock && test!=3 ? .1f : 1.f)/ChassisCalibration::wheel_radius);
            if (shock && test==4) f.motor_received_ns[0]-=21000000;
            TickResult t{};
            t.tick=i;
            t.now_ns=f.now_ns;
            t.command=request();
            t.command.step_selected=i<exit_ms;
            t.command.step_walk_switch=i>=exit_ms;
            t.command.step_full_forward=i>=1 && i<exit_ms && (test!=0 || i<=impact || i>=1700);
            t.command.velocity=t.command.step_full_forward ? 3.f : 0.f;
            t.process.air_valid=true;
            t.process.vertical_accel=shock && test==1 ? 5.f : 0.f;
            t.process.support_force.fill(75.f);
            handoff.observe(t,f,shock && test!=1 && test!=2 ? .8f : 0.f,true);
            handoff.apply(t);
            const bool hit=(test<2 || test>=5) && i>=impact;
            const bool hold=hit && i>=impact+300 && i<exit_ms;
            const bool drive=i>=1 && !hold && i<exit_ms;
            check(t.command.step_selected==(i<exit_ms) && t.step_handback==(i>=exit_ms && i<=exit_ms+500) &&
                  !t.step_completed && t.step_auto==drive && t.step_zero_hold==hold &&
                  !t.step_aborted && t.step_phase==unsigned(hit && i<exit_ms),
                  "Step impact, held approach or manual exit state");
            check(t.command.velocity==(drive ? 1.4f : 0.f) && t.command.yaw_rate==0 &&
                  (i>=exit_ms || t.command.step_model_height==.35f),
                  "Step 300 ms hold or sustained approach mismatch");
        }
    }
}

static void interrupted_step() {
    for (bool timeout : {false, true}) {
        ChassisConfig cfg;
        cfg.rl.step_model_available = cfg.rl.jump_model_available = true;
        ChassisControl core(cfg);
        bool resumed = false, released = false;
        for (int i = 0; i < 800; ++i) {
            auto f = sample(i);
            auto r = request();
            r.step_selected = i < 700;
            r.step_walk_switch = i >= 700;
            r.velocity = 3.f;
            r.yaw_rate = 1.f;
            if (timeout && i == 50)
                f.motor_received_ns[2] -= 101000000;
            if (!timeout && i >= 50 && i < 200)
                r = {};
            const auto t = core.tick(f, r);
            if (i == 40)
                check(t.permit && t.policy_profile == PolicyProfile::Step, "missing initial Step");
            if (i == 50)
                check(!t.permit && (!timeout || t.status == Status::DmTimeout), "missing interruption");
            if (t.policy_requested)
                check(core.accept_policy({t.policy, {}, true}, f.now_ns + 1), "policy acceptance");
            if (i <= 50 || !t.permit || !t.capture.applied_valid)
                continue;
            const auto& p = t.capture.applied.input;
            if (i < 700) {
                check(!t.step_rearmed && p.profile == PolicyProfile::Walk &&
                      p.observation[6] == 0 && p.observation[7] == 0, "interruption restored motion");
                resumed = true;
            } else if (p.observation[6] == 6.f && p.observation[7] == .25f && t.step_rearmed)
                released = true;
        }
        check(resumed && released, "missing recovery or Walk release");
    }
}

static void independent_limits() {
    for (bool step : {false, true}) {
        ChassisConfig cfg;
        cfg.rl.step_model_available = step;
        cfg.rl.jump_model_available = true;
        cfg.rl.walk_forward_limit = 1.25f;
        cfg.rl.step_forward_limit = .75f;
        cfg.rl.jump_forward_limit = 2.5f;
        ChassisControl core(cfg);
        bool standby = false, crouched = false, jumped = false, walked = false, climbed = false;
        for (int i = 0; i <= 250; ++i) {
            auto f = sample(i);
            auto r = request();
            r.velocity = 3.f;
            r.jump_policy_standby = i < 180;
            r.jump = i >= 100 && i < 180;
            r.step_selected = step && i >= 220;
            if (r.step_selected && i==220) r.velocity=0;
            r.step_full_forward = step && i>=221;
            f.hip_position = {-.04f, .04f, -.04f, .04f};
            for (unsigned h : {0u, 2u}) {
                const auto leg = solve_leg(f.hip_position[h] + pi, f.hip_position[h+1], 0, 0,
                                           cfg.upper_length, cfg.lower_length);
                const auto tau = leg.torques(45.f, 0.f);
                f.hip_torque[h] = tau[0];
                f.hip_torque[h+1] = tau[1];
            }
            const auto t = core.tick(f, r);
            check(t.permit, "unexpected withdrawal");
            if (!t.policy_requested)
                continue;
            const auto& p = t.policy;
            const bool jump = p.profile == PolicyProfile::Jump;
            const float vx = r.step_selected ? (i==220 ? 0.f : .75f) : r.jump_policy_standby ? 2.5f : 1.25f;
            check(t.command.velocity == vx && p.observation[6] == vx * (jump ? 3.f : 2.f) &&
                  p.history[106] == p.observation[6], "wrong forward limit in policy input");
            standby |= i < 100 && p.profile == PolicyProfile::Walk;
            crouched |= t.command.jump_crouching && p.profile == PolicyProfile::Walk;
            jumped |= jump;
            walked |= i >= 180 && i < 220 && p.profile == PolicyProfile::Walk;
            climbed |= p.profile == PolicyProfile::Step;
            check(core.accept_policy({p, {}, true}, f.now_ns + 1), "policy acceptance");
        }
        check(standby && crouched && jumped && walked && climbed == step, "missing policy coverage");
    }
}

static void held_approach() {
    StepHandoff stage;
    for (int i=0; i<=2100; ++i) {
        auto f=sample(i);
        TickResult t{};
        t.tick=i;
        t.now_ns=f.now_ns;
        t.command=request();
        t.command.step_selected=true;
        const bool push = (i>=20 && i<1800) || (i>=1805 && i<1900) || i>=2000;
        t.command.step_full_forward=i<10 || push;
        t.command.velocity=t.command.step_full_forward ? 3.f : (i==1900 ? -3.f : 0.f);
        t.command.yaw_rate=1.f;
        t.process.air_valid=true;
        t.process.support_force.fill(75.f);
        // 松杆同拍冲击和再次前推后早期冲击都不能借用上一段接近历史。
        const bool shock = i==1800 || i==1810;
        f.wheel_velocity.fill((shock ? .1f : 1.f)/ChassisCalibration::wheel_radius);
        stage.observe(t,f,shock ? 1.f : 0.f,true);
        stage.apply(t);
        check(t.step_auto==push && t.step_ready==(i>=10 && !push && i!=1900) &&
              t.command.velocity==(push ? 1.4f : 0.f) && t.command.yaw_rate==0,
              "Step entry, release, reverse or re-push changed");
        check(!t.step_completed && !t.step_aborted && t.command.step_selected && !t.step_zero_hold &&
              t.step_phase==StepAscent::Approach, "unexpected Step lock or stale impact");
    }
}

static void walk_switch_gate() {
    StepHandoff handoff;
    auto tick = [&](int64_t now, bool selected, bool walk_switch, float velocity) {
        TickResult t{};
        t.now_ns = now;
        t.command = request();
        t.command.step_selected = selected;
        t.command.step_walk_switch = walk_switch;
        t.command.velocity = velocity;
        handoff.apply(t);
        return t;
    };
    auto initial = tick(1000000000, true, false, 1.2f);
    check(initial.command.step_selected && initial.command.velocity == 0, "Step standby failed");
    auto exiting = tick(2000000000, false, false, 1.2f);
    check(exiting.step_handback && exiting.command.velocity == 0, "Step exit omitted zero handback");
    auto waiting = tick(2600000000, false, false, 1.2f);
    check(waiting.step_handback && waiting.command.velocity == 0, "holding stick released handback");
    auto centered = tick(2700000000, false, false, 0);
    check(centered.step_handback && centered.command.velocity == 0, "centered handback not held");
    auto before_walk = tick(2800000000, true, false, 1.2f);
    check(before_walk.command.velocity == 0, "Walk target allowed before left-up/right-middle");
    auto after_walk = tick(2900000000, false, true, 1.2f);
    check(after_walk.command.velocity == 1.2f && after_walk.step_rearmed,
          "Walk switch did not release the target-speed gate");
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
                std::cout<<s.ns<<' '<<unsigned(estimator.phase)<<' '<<"0 0 0 0\n";
            if (estimator.phase==StepAscent::Impact)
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
    held_approach();
    walk_switch_gate();
    interrupted_step();
    independent_limits();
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
