#pragma once
#include "socketcan_identity.hpp"
#include <cstdint>

namespace direct::control {
struct CanLink {
    bool up = false;
    bool fd = false;
    bool unusable = false;
    unsigned mtu = 0;
    uint32_t bitrate = 0;
    uint32_t data_bitrate = 0;
    // rtnetlink 使用千分比。沿用本车 SDK 读回的仲裁/数据采样点。
    uint32_t sample_point = 0;
    uint32_t data_sample_point = 0;

    bool matches(bool hips) const noexcept {
        return up && !unusable && fd == hips && mtu == (hips ? 72u : 16u) && bitrate == 1000000 &&
               sample_point == 750 && (!hips || (data_bitrate == 4000000 && data_sample_point == 700));
    }
};

// 从 rtnetlink 核对实际位时序、模式和接口编号。只在明确允许时配置 DOWN 的端口。
CanLink inspect_can_link(const CanPort& port);
void prepare_can_links(const CanPair& pair, unsigned hip_id, bool configure);

// 通知与周期性身份复核互补，区分同一接口的状态变化和接口消失。
enum class LinkEvent { None, Changed, Interrupted, Removed };
class CanLinkEvents {
public:
    CanLinkEvents() = default;
    CanLinkEvents(const CanLinkEvents&) = delete;
    CanLinkEvents& operator=(const CanLinkEvents&) = delete;
    ~CanLinkEvents();
    void open();
    void close() noexcept;
    LinkEvent read(const CanPair& pair) noexcept;
private:
    int fd_ = -1;
};
}
