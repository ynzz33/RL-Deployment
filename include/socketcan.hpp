#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace direct {
struct CanFrame {
    uint32_t id = 0;
    bool extended = false, remote = false, error = false;
    uint8_t length = 0;
    std::array<uint8_t, 64> data{};
    bool can_fd = false, brs = false, error_state_indicator = false;
    bool local_echo = false, own_confirmation = false;
    int64_t host_monotonic_ns = 0;
    // 内核时间戳使用实时时钟，不能与控制单调时钟直接相减。
    int64_t kernel_realtime_ns = 0;
    bool kernel_timestamp_valid = false, drop_counter_valid = false;
    uint32_t socket_drop_count = 0;
};

struct SocketCanStats {
    uint64_t received = 0, sent = 0, error_frames = 0, receive_errors = 0, send_errors = 0;
    uint64_t generation = 0;
    bool kernel_timestamp_enabled = false, drop_counter_enabled = false;
};

// 同一对象由单一 I/O 线程使用，不自动重发；接口须预先配置，本类只负责收发。
class SocketCan {
public:
    ~SocketCan();
    SocketCan() = default;
    SocketCan(const SocketCan&) = delete;
    SocketCan& operator=(const SocketCan&) = delete;
    // interface 为接口名，enable_fd 选择是否支持 FD；失败原因写入 error。
    bool open(const std::string& interface, std::string& error, bool enable_fd = false,
              bool transmit_only = false, unsigned expected_index = 0);
    // 关闭接口，保留累计诊断统计。
    void close();
    // 仅给控制发送端启用本套接字的发送确认。接收端仍独立处理电机反馈。
    bool watch_transmit(const uint32_t* ids, std::size_t count, std::string& error);
    // frame 接收一帧，timeout_ms 为等待毫秒数；0 立即检查，负数不设超时。
    // 返回 1 表示收到帧，0 表示本次无帧，-1 表示错误并填写 error。
    int receive(CanFrame& frame, int timeout_ms, std::string& error);
    // 仅 poll 超时或 recvmsg 返回 EAGAIN 能证明读到队尾。信号中断不算。
    bool observed_empty() const noexcept { return observed_empty_; }
    // 发送一次，不阻塞、不自动重试；成功仅表示内核已接收，并非电机已执行。
    bool send(const CanFrame& frame, std::string& error);

    SocketCanStats stats() const noexcept {
        return stats_;
    }

private:
    int fd_ = -1;
    bool fd_enabled_ = false;
    bool observed_empty_ = false;
    SocketCanStats stats_{};
};
}
