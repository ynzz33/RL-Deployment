// Offline dual-engine replay of real MuJoCo inputs. No live entry or device interface.
#include "control/rl/tensorrt_policy.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <stdexcept>
using namespace direct::control;
int main(int argc,char** argv) {
    if(argc!=7) return 2;
    TensorRtPolicy down(argv[1],argv[2]),walk(argv[3],argv[4]);
    std::ifstream src(argv[5],std::ios::binary);
    std::ofstream dst(argv[6],std::ios::binary);
    if(!src || !dst) return 3;
    float row[157],err=0;
    unsigned count[2]={},sw=0;
    int prev=-1;
    double worst[2]={};
    while(src.read(reinterpret_cast<char*>(row),sizeof row)){
        const int policy=int(row[0]);
        if(policy!=0 && policy!=1) return 4;
        if(prev==0 && policy==1) ++sw;
        prev=policy;
        PolicyInput in{};
        std::copy_n(row+1,25,in.observation.begin());
        std::copy_n(row+26,125,in.history.begin());
        auto t=std::chrono::steady_clock::now();
        auto y=(policy==0?down:walk).run(in);
        auto us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-t).count();
        worst[policy]=std::max(worst[policy],us);
        for(unsigned i=0;i<6;++i){
            if(!std::isfinite(y[i]) || !std::isfinite(row[i+151])) return 5;
            err=std::max(err,std::abs(y[i]-row[i+151]));
        }
        dst.write(reinterpret_cast<const char*>(y.data()),6*sizeof(float));
        ++count[policy];
    }
    dst.close();
    std::cout<<"down="<<count[0]<<" walk="<<count[1]<<" switches="<<sw<<" max_delta="<<err
             <<" max_down_us="<<worst[0]<<" max_walk_us="<<worst[1]<<std::endl;
    return (src.eof() && !src.gcount() && dst && count[0] && count[1] && sw && err<1e-4f)?0:1;
}
