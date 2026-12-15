// Jetson 上直接复用实机分发与控制类，不创建设备、CAN 发送器或服务。
#include "control/rl/policy_router.hpp"
#include "runtime/chassis_control.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace direct::control;
static void check(bool ok, const char* msg) {
    if (!ok)
        throw std::runtime_error(msg);
}
int main(int argc, char** argv) try {
    check(argc == 7, "expected Walk path/digest, Down path/digest, input and reference");
    TensorRtPolicy walk(argv[1],argv[2]), down(argv[3],argv[4]);
    PolicyRouter route{walk,nullptr,&down};
    std::ifstream x(argv[5],std::ios::binary), y(argv[6],std::ios::binary);
    float error = 0;
    double worst = 0;
    for (int j=0;j<256;++j) {
        PolicyInput in{};
        in.profile = PolicyProfile::Down;
        std::array<float,action_size> ref{};
        x.read(reinterpret_cast<char*>(in.observation.data()),sizeof(in.observation));
        x.read(reinterpret_cast<char*>(in.history.data()),sizeof(in.history));
        y.read(reinterpret_cast<char*>(ref.data()),sizeof(ref));
        check(bool(x) && bool(y), "short reference");
        auto begin = std::chrono::steady_clock::now();
        auto a = route(in);
        worst = std::max(worst, std::chrono::duration<double,std::micro>(
                        std::chrono::steady_clock::now()-begin).count());
        for (unsigned k=0;k<a.size();++k) {
            check(std::isfinite(a[k]) && std::isfinite(ref[k]), "nonfinite model output");
            error = std::max(error,std::abs(a[k]-ref[k]));
        }
    }
    std::cout<<"vectors=256 error="<<error<<" worst_us="<<worst<<std::endl;
    check(error < 1.e-4f && worst < 10000., "Down reference or timing failure");
    ChassisConfig cfg;
    cfg.rl.down_model_available = cfg.down_observe = true;
    ChassisControl core(cfg);
    PolicyResult result{};
    bool ready=false;
    int used_down=0, used_walk=0;
    for (int i=0;i<=85;++i) {
        FeedbackFrame f{};
        f.now_ns=int64_t(i+1)*1000000;
        f.hip_position={-.4f,.4f,-.4f,.4f};
        f.motor_received_ns.fill(f.now_ns);
        f.remote_received_ns=f.imu_received_ns=f.now_ns;
        f.remote_valid=f.imu_valid=f.motors_valid=f.hips_enabled=true;
        f.imu.quaternion={1,0,0,0};
        f.imu.acc_g={0,0,1};
        ControlRequest req{};
        req.mode=Mode::Rl;
        req.operator_enabled=req.output_permitted=req.normal_balance=true;
        req.down_observe=i<60;
        req.leg_length=.30f;
        req.velocity=(i>=20 && i<40) || (i>=60 && i<70) ? 1.8f : 0.f;
        req.down_target_ready=req.down_observe && req.velocity>=1.5f;
        if (ready) {
            check(core.accept_policy(result,f.now_ns),"rejected result");
            ready=false;
        }
        auto tick=core.tick(f,req);
        check(tick.permit && tick.candidate.valid && !tick.fault_latched,"controller invalid");
        if (i>=60 && i<70)
            check(tick.command.velocity==0,"Walk handback not stopped");
        if (tick.policy_requested) {
            auto expected=i>=20 && i<60 ? PolicyProfile::Down : PolicyProfile::Walk;
            check(tick.policy.profile==expected,"wrong requested profile");
            result.input=tick.policy;
            result.action=route(tick.policy);
            result.valid=ready=true;
        }
        if (tick.capture.pd_tick && i>=15) {
            auto expected=i>=25 && i<65 ? PolicyProfile::Down : PolicyProfile::Walk;
            check(tick.capture.applied_valid && tick.capture.applied.input.profile==expected &&
                  tick.policy_profile==expected, "wrong PD profile");
            if (expected==PolicyProfile::Down) ++used_down;
            else ++used_walk;
        }
    }
    check(used_down==8 && used_walk==7,"adoption count");
    std::cout<<"PASS Walk->Down->Walk down_pd="<<used_down<<" walk_pd="<<used_walk<<" device_io=none\n";
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"FAIL "<<e.what()<<'\n';
    return 1;
}
