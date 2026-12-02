#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace direct {
// Linux 串口传输：只读、非阻塞；不负责协议解析或自动投入控制。
class Serial {
public:
    Serial() = default;
    ~Serial();
    Serial(const Serial&) = delete;
    Serial& operator=(const Serial&) = delete;
    bool open(const std::string& path, unsigned baud, bool even_parity, std::string& error);
    void close();
    // >0 收到字节，0 超时，-1 设备错误；调用者决定重连。
    long read(uint8_t* data, std::size_t capacity, int timeout_ms, std::string& error);
private:
    int fd_ = -1;
};
}
