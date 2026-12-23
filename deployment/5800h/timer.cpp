#include <algorithm>
#include <cstdio>
#include <ctime>
#include <cerrno>
#include <vector>
int main(){
    std::vector<long> us(32000);
    timespec t{},now{};
    clock_gettime(CLOCK_MONOTONIC,&t);
    for(auto &v:us){
        t.tv_nsec+=1000000;
        if(t.tv_nsec>=1000000000){ t.tv_nsec-=1000000000;++t.tv_sec; }
        int e;
        do { e=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr); } while(e==EINTR);
        if(e) return 1;
        clock_gettime(CLOCK_MONOTONIC,&now);
        v=((now.tv_sec-t.tv_sec)*1000000000L+now.tv_nsec-t.tv_nsec)/1000;
    }
    std::sort(us.begin(),us.end());
    std::printf("32000 wakes: lateness us p50 %ld p99 %ld max %ld >=1ms %ld\n",us[16000],us[31680],us.back(),long(us.end()-std::lower_bound(us.begin(),us.end(),1000)));
}
