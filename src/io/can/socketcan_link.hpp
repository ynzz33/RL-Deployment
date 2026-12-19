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
    bool bus_off = false;

    bool matches(bool hips) const noexcept {
        return up && !unusable && fd == hips && mtu == (hips ? 72u : 16u) && bitrate == 1000000 &&
               sample_point == 750 && (!hips || (data_bitrate == 4000000 && data_sample_point == 700));
    }
};

// 同一条 RTM_GETLINK 回复中的接口累计值，与套接字溢出计数分开。
struct CanRxSnapshot {
    int64_t sampled_ns = 0;
    uint64_t packets = 0, dropped = 0, errors = 0;
    unsigned bits = 0; // 0 表示不可用，不将读取失败解释成零丢弃。
    bool already_up = false;
};
CanLink inspect_can_link(const CanPort& port, CanRxSnapshot* rx = nullptr);
bool restart_bus_off(const CanPort& port, bool hips);
// 按物理 dev_id 返回上线核验时的快照。只在明确允许时配置 DOWN 的端口。
std::array<CanRxSnapshot, 2> prepare_can_links(const CanPair& pair, unsigned hip_id, bool configure);
// 在启动恢复已取得设备独占权时关闭已核对的两路接口。
void quiesce_can_links(const CanPair& pair);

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
