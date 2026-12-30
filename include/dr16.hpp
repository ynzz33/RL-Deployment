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
        loss_bytes_ = loss_limit;
    }

    // 解码 frame 指向的 18 字节候选帧，结果写入 sample；范围不符返回 false。
    static bool decode(const uint8_t* frame, Dr16Sample& sample);
    // 无帧头协议分别统计锁定后的解码失败、未锁定时跳过的候选窗口。
    uint64_t decode_errors() const noexcept { return decode_errors_; }
    static constexpr uint64_t crc_errors() noexcept { return 0; } // DR16 协议不含 CRC。
    uint64_t sync_skips() const noexcept { return sync_skips_; }

    // 最近一次失锁起沿原边界观察 7 窗。低 56 位每窗一字节，随后 3 位为窗数，最高 5 位为最大越界量。
    uint64_t loss_windows() const noexcept { return loss_windows_; }

private:
    // 仅作取证，跨 read 拼好 18 字节再记一窗。失锁后原边界未必仍正确。
    void observe_loss(const uint8_t* data, std::size_t size) noexcept;
    static constexpr std::size_t loss_limit = 7 * 18;
    std::array<uint8_t, 18> loss_frame_{};
    std::size_t loss_bytes_ = loss_limit;
    uint64_t loss_windows_ = 0;
    std::vector<uint8_t> buffer_;
    bool synchronized_ = false;
    uint64_t decode_errors_ = 0, sync_skips_ = 0;
};
}
