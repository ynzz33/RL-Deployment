// 在目标机复验 Walk、Step 和可选的 Jump 引擎及真实控制调度。没有设备入口。
#include "step_scenario.hpp"
#include "control/rl/policy_router.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
using namespace step_test;

static void vectors(PolicyRouter& route, PolicyProfile profile, const char* file) {
    std::ifstream data(file, std::ios::binary);
    double worst=0;
    float err=0;
    for (int i=0;i<256;++i) {
        PolicyInput in{};
        in.profile=profile;
        std::array<float,action_size> ref{};
        for (auto part : {std::make_pair(in.observation.data(),in.observation.size()),
                          std::make_pair(in.history.data(),in.history.size()),
                          std::make_pair(ref.data(),ref.size())}) {
            data.read(reinterpret_cast<char*>(part.first),part.second*sizeof(float));
            check(bool(data),"missing/truncated vector file");
        }
        auto start=std::chrono::steady_clock::now();
        const auto a=route(in);
        const auto us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        worst=std::max(worst,us);
        for (unsigned k=0;k<a.size();++k) {
            check(std::isfinite(ref[k]) && std::isfinite(a[k]),"nonfinite output");
            err=std::max(err,std::abs(a[k]-ref[k]));
        }
    }
    check(data.peek()==std::char_traits<char>::eof(),"extra vector data");
    std::cout<<"profile="<<int(profile)<<" vectors=256 max_abs_error="<<err<<" worst_us="<<worst<<std::endl;
    check(err<1.e-4f && worst<10000.,"vector or timing failure");
}

int main(int argc,char** argv) try {
    check(argc==7 || argc==9 || argc==10,
          "Walk path/digest, Step path/digest, Walk vectors, Step vectors, optional Jump path/digest/vectors");
    TensorRtPolicy walk(argv[1],argv[2]),step(argv[3],argv[4]);
    PolicyRouter route{walk,nullptr,nullptr,&step};
    vectors(route, PolicyProfile::Walk, argv[5]);
    vectors(route, PolicyProfile::Step, argv[6]);
    exercise(route);
    std::cout<<"PASS Walk -> Step -> Walk step_pd=80 walk_pd=512 device_io=none\n";
    if (argc >= 9) {
        TensorRtPolicy jump(argv[7], argv[8]);
        route.jump = &jump;
        if (argc == 10)
            vectors(route, PolicyProfile::Jump, argv[9]);
        exercise_combined(route);
        std::cout << "PASS Walk -> Step -> Walk -> Jump -> Walk -> Step jump_pd=12 device_io=none\n";
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"FAIL "<<e.what()<<'\n';
    return 1;
}
