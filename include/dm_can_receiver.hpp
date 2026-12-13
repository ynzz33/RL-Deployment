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

struct DmCanStats {
    uint64_t callbacks = 0, errors = 0, queue_drops = 0, invalid = 0, usb_fragmented_blocks = 0,
             usb_pending_bytes = 0;
    uint64_t clock_steps = 0, clock_discards = 0; // SocketCAN 校时诊断，不计入 invalid。
    uint64_t invalid_format = 0, timestamp_missing = 0, timestamp_invalid = 0;
    int last_invalid_role = -1; // SocketCAN 逻辑通道，0 髋、1 轮，-1 尚无拒收。
};

struct DmCanDeviceInfo {
    int index = 0;
    uint32_t arbitration_bps = 0, data_bps = 0;
    float arbitration_sample = 0, data_sample = 0;
    uint8_t channel = 0;
};

class DmCanReceiver {
public:
    enum class ChannelProfile {
        Fd1M4M,
        DjiClassicCompatible
    };
    enum class DeviceType {
        Single,
        Dual
    };

    struct DeviceSelection {
        int index;
        ChannelProfile profile;
        uint8_t channel = 0;
    };

    DmCanReceiver();
    ~DmCanReceiver();
    DmCanReceiver(const DmCanReceiver&) = delete;
    DmCanReceiver& operator=(const DmCanReceiver&) = delete;
    // 扫描单路设备，不启用CAN通道；SDK列表打印设备身份。
    int discover(std::string& error, DeviceType type = DeviceType::Single);
    void show_devices() const;
    // 按 SDK v1.1 序列号查找本次枚举索引；失败原因写入 error。
    int index_for_serial(const std::string& serial, std::string& error) const;
    // 默认要求 1M/4M CAN FD；DJI 观察也允许 1M 经典 CAN。仅读取配置。
    bool start(const std::vector<int>& indices,
               std::string& error,
               ChannelProfile profile = ChannelProfile::Fd1M4M);
    // devices 指定设备/通道/配置要求；核对后启动接收，失败原因写入 error。
    // 直连入口启动失败时先核对 USB 身份，由调用者决定正常关闭或隔离旧句柄。
    bool start_devices(const std::vector<DeviceSelection>& devices, std::string& error,
                       bool defer_failure_close = false);
    // 返回已核对的通道配置快照。
    std::vector<DmCanDeviceInfo> device_info() const;
    // 取走当前接收队列中的全部帧。
    std::vector<DmCanFrame> take_frames();
    DmCanStats stats() const;
    // 向 index/channel 提交一帧；id/data 为报文内容，can_fd/brs 为格式，true 仅表示 SDK 接受。
    bool send_frame(int index,
                    uint32_t id,
                    const std::array<uint8_t, 8>& data,
                    bool can_fd,
                    bool brs,
                    uint8_t channel = 0) noexcept;
    // 结束接收并释放 SDK 资源。
    void close();
    // 仅供即将退出的进程使用。解绑回调，禁止销毁已拔出的 SDK 句柄。
    void retire_disconnected();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
