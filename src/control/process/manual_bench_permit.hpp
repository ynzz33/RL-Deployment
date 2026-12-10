#pragma once
#include <cstdint>

namespace direct::control {
// 单轮台架的固定期限授权，不自动续期，也不代替真实遥控反馈。
struct ManualBenchPermit {
    int64_t begin_ns = -1, end_ns = -1;

    bool valid_at(int64_t now) const {
        return begin_ns >= 0 && end_ns > begin_ns && now >= begin_ns && now < end_ns;
    }
};
}
