// DR16 候选帧解码与连续范围检查。
#include "dr16.hpp"
#include <cstdlib>

namespace direct {
bool Dr16::decode(const uint8_t* p, Dr16Sample& sample) {
    uint64_t bits = 0;
    for (int i = 0; i < 6; ++i)
        bits |= uint64_t(p[i]) << (8 * i);
    for (int i = 0; i < 4; ++i) {
        sample.channels[i] = int((bits >> (11 * i)) & 0x7ff) - 1024;
        if (std::abs(sample.channels[i]) > 660)
            return false;
    }
    sample.s1 = (p[5] >> 6) & 3;
    sample.s2 = (p[5] >> 4) & 3;
    sample.wheel = 1024 - (p[16] | p[17] << 8);
    return sample.s1 >= 1 && sample.s1 <= 3 && sample.s2 >= 1 && sample.s2 <= 3 &&
           std::abs(sample.wheel) <= 660 && p[12] <= 1 && p[13] <= 1;
}

void Dr16::feed(const uint8_t* data,
                std::size_t size,
                const std::function<void(const Dr16Sample&)>& on_candidate) {
    // 缓存输入字节，逐窗寻找连续范围有效的候选帧，再通过回调交付。
    buffer_.insert(buffer_.end(), data, data + size);
    while (buffer_.size() >= (synchronized_ ? 18u : 54u)) {
        Dr16Sample first{}, second{}, third{};
        bool valid = decode(buffer_.data(), first);
        if (!synchronized_ &&
            !(valid && decode(buffer_.data() + 18, second) && decode(buffer_.data() + 36, third))) {
            ++sync_skips_;
            buffer_.erase(buffer_.begin());
            continue;
        }
        if (!valid) {
            ++decode_errors_;
            synchronized_ = false;
            buffer_.erase(buffer_.begin());
            continue;
        }
        synchronized_ = true;
        buffer_.erase(buffer_.begin(), buffer_.begin() + 18);
        on_candidate(first);
    }
}
}
