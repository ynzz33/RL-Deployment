#include "serial.hpp"
#include "dr16.hpp"
#include <chrono>
#include <thread>
#include <algorithm>
#include <iostream>
using namespace std::chrono;
int main(int argc,char**argv) {
    direct::Serial port;
    direct::Dr16 decoder;
    std::string err;
    if(argc!=2 || !port.open(argv[1],100000,true,err)){std::cerr<<err;return 2;}
    auto start=steady_clock::now(),last=start,frame=start,loop=start;
    unsigned bytes=0,frames=0,over=0;
    double maxraw=0,maxframe=0,maxpoll=0;
    int switches=0;
    while(steady_clock::now()-start<seconds(65)){
        uint8_t data[512];
        long n=port.read(data,sizeof(data),0,err);
        auto now=steady_clock::now();
        auto ms=[&](auto t){return duration<double,std::milli>(now-t).count();};
        maxpoll=std::max(maxpoll,ms(loop));loop=now;
        if(n<0){std::cerr<<err;return 3;}
        if(n){
            double gap=bytes?ms(last):0;
            maxraw=std::max(maxraw,gap);last=now;bytes+=n;
            decoder.feed(data,n,[&](const direct::Dr16Sample& s){
                if(frames && ms(frame)>35)
                    std::cout<<"t_ms="<<ms(start)<<" frame_gap="<<ms(frame)<<" raw_gap="<<gap
                    <<" read="<<n<<" decode="<<decoder.decode_errors()<<" skips="<<decoder.sync_skips()
                    <<" poll_max="<<maxpoll<<std::endl;
                if(frames && ms(frame)>100)++over;
                if(frames)maxframe=std::max(maxframe,ms(frame));
                ++frames;frame=now;switches=s.s1*10+s.s2;
            });
        }
        std::this_thread::sleep_for(microseconds(200));
    }
    std::cout<<"bytes="<<bytes<<" frames="<<frames<<" switches="<<switches<<" decode="<<decoder.decode_errors()
        <<" skips="<<decoder.sync_skips()<<" max_poll_ms="<<maxpoll<<" max_raw_ms="<<maxraw
        <<" max_frame_ms="<<maxframe<<" over100="<<over<<" end_age_ms="<<duration<double,std::milli>(steady_clock::now()-frame).count()<<std::endl;
    return !frames || over || steady_clock::now()-frame>milliseconds(100);
}
