#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace direct {
struct Dr16Sample {
    std::array<int, 4> channels{};
    int s1 = 0, s2 = 0, wheel = 0;
};

// DR16 无CRC和帧头：连续范围有效仅是候选，不构成通信正确或出力许可。
class Dr16 {
public:
    // data/size 为新增字节及数量；连续范围检查通过后回调 on_candidate。
    void feed(const uint8_t* data,
              std::size_t size,
              const std::function<void(const Dr16Sample&)>& on_candidate);

    // 清空残留字节并重新寻找同步。
    void reset() {
        buffer_.clear();
        synchronized_ = false;
    }

    // 解码 frame 指向的 18 字节候选帧，结果写入 sample；范围不符返回 false。
    static bool decode(const uint8_t* frame, Dr16Sample& sample);
    // 无帧头协议分别统计锁定后的解码失败、未锁定时跳过的候选窗口。
    uint64_t decode_errors() const noexcept { return decode_errors_; }
    static constexpr uint64_t crc_errors() noexcept { return 0; } // DR16 协议不含 CRC。
    uint64_t sync_skips() const noexcept { return sync_skips_; }

private:
    std::vector<uint8_t> buffer_;
    bool synchronized_ = false;
    uint64_t decode_errors_ = 0, sync_skips_ = 0;
};
}
