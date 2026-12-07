#pragma once
#include <cstdint>
namespace direct::control {
// Fixed, non-renewing authorization for one explicitly approved bench run.
// This is not a DR16 sample and does not make remote_valid true.
struct ManualBenchPermit {
    int64_t begin_ns=-1,end_ns=-1;
    bool valid_at(int64_t now)const{return begin_ns>=0&&end_ns>begin_ns&&now>=begin_ns&&now<end_ns;}
};
}
