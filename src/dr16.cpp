// DR16 候选帧解码与连续范围检查。
#include "dr16.hpp"
#include <algorithm>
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

void Dr16::observe_loss(const uint8_t* data, std::size_t size) noexcept
{
    const auto limit = std::min(size, loss_limit - loss_bytes_);
    for (std::size_t i = 0; i < limit; ++i)
    {
        const auto offset = loss_bytes_++ % 18;
        if (offset < 6 || offset >= 16)
            loss_frame_[offset] = data[i];
        else if (offset == 12 || offset == 13)
            loss_frame_[offset] = data[i] > 1; // 不保留键鼠值。
        if (offset != 17)
            continue;

        // 掩码位 0..3 对应摇杆，4/5 为 S1/S2，6 为拨轮，7 为任一按键字段非法。
        const auto& p = loss_frame_;
        uint64_t bits = 0;
        for (unsigned j = 0; j < 6; ++j)
            bits |= uint64_t(p[j]) << (8 * j);
        uint64_t mask = 0;
        int peak = int(loss_windows_ >> 59);
        const auto axis = [&](unsigned index, int value)
        {
            const int excess = std::abs(value) - 660;
            if (excess > 0)
            {
                mask |= uint64_t{1} << index;
                peak = std::max(peak, std::min(excess, 31));
            }
        };
        for (unsigned j = 0; j < 4; ++j)
            axis(j, int((bits >> (11 * j)) & 0x7ff) - 1024);
        if ((p[5] & 0xc0) == 0)
            mask |= 0x10;
        if ((p[5] & 0x30) == 0)
            mask |= 0x20;
        axis(6, 1024 - (p[16] | p[17] << 8));
        if (p[12] || p[13])
            mask |= 0x80;
        const auto count = loss_bytes_ / 18;
        loss_windows_ = (loss_windows_ & 0x00ffffffffffffffULL) | (mask << (8 * (count - 1))) |
                        (uint64_t(count) << 56) | (uint64_t(peak) << 59);
    }
}

void Dr16::feed(const uint8_t* data,
                std::size_t size,
                const std::function<void(const Dr16Sample&)>& on_candidate) {
    if (loss_bytes_ < loss_limit)
        observe_loss(data, size);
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
            loss_windows_ = 0;
            loss_bytes_ = 0;
            observe_loss(buffer_.data(), buffer_.size());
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
