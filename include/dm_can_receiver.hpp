#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace direct {
// 只记录接收到的原始CAN信息，不解析电机协议或发送控制命令。
struct DmCanFrame {
    int device_index = 0;
    uint32_t id = 0;
    uint8_t channel = 0, length = 0;
    bool can_fd = false, brs = false, extended = false, remote = false;
    bool error_state_indicator = false, direction_raw = false, ack_raw = false;
    uint64_t sdk_timestamp_raw = 0;
    int64_t host_monotonic_ns = 0;
    std::array<uint8_t, 64> data{};
};
struct DmCanStats { uint64_t callbacks = 0, errors = 0, queue_drops = 0, invalid = 0; };
struct DmCanDeviceInfo { int index = 0; uint32_t arbitration_bps = 0, data_bps = 0; float arbitration_sample = 0, data_sample = 0; };
class DmCanReceiver {
public:
    DmCanReceiver();
    ~DmCanReceiver();
    DmCanReceiver(const DmCanReceiver&) = delete;
    DmCanReceiver& operator=(const DmCanReceiver&) = delete;
    // 扫描单路设备，不启用CAN通道；SDK列表打印设备身份。
    int discover(std::string& error);
    void show_devices() const;
    // 仅当设备现有配置为 1M/4M CAN FD 时启用接收；不写配置。
    bool start(const std::vector<int>& indices, std::string& error);
    std::vector<DmCanDeviceInfo> device_info() const;
    std::vector<DmCanFrame> take_frames();
    DmCanStats stats() const;
    void close();
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
