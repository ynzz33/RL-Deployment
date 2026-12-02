#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace direct {
struct CanFrame { uint32_t id = 0; bool extended = false, remote = false, error = false; uint8_t length = 0; std::array<uint8_t, 8> data{}; };
// 标准 Linux SocketCAN 经典CAN传输；不假设 USB-CAN 设备支持此接口。
class SocketCan {
public:
    ~SocketCan();
    SocketCan() = default;
    SocketCan(const SocketCan&) = delete;
    SocketCan& operator=(const SocketCan&) = delete;
    bool open(const std::string& interface, std::string& error);
    void close();
    // 1 收到帧，0 超时，-1 接口错误。
    int receive(CanFrame& frame, int timeout_ms, std::string& error);
    // 发送一次，不阻塞、不自动重试；成功仅表示内核已接收，并非电机已执行。
    bool send(const CanFrame& frame, std::string& error);
private:
    int fd_ = -1;
};
}
