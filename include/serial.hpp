#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace direct {

// 串口只读接收，析构时自动关闭；同一对象由单一 I/O 线程使用。
class Serial {
public:
    Serial() = default;
    ~Serial();

    // 禁止复制，避免重复管理同一个文件描述符。
    Serial(const Serial&) = delete;
    Serial& operator=(const Serial&) = delete;

    // 打开并配置串口：path 为设备路径，baud 为波特率（bit/s）。
    // even_parity：true 偶校验，false 无校验；失败返回 false，error 接收原因。
    bool open(const std::string& path, unsigned baud, bool even_parity, std::string& error);

    // 关闭串口；未打开时不操作。
    void close();

    // 读取原始字节：data 为接收地址，capacity 为可写容量（字节）。
    // timeout_ms 为等待毫秒数，0 立即检查，负数不设超时。
    // 返回字节数，0 表示本次无数据，-1 表示错误，error 接收原因。
    long read(uint8_t* data, std::size_t capacity, int timeout_ms, std::string& error);

private:
    int fd_ = -1; // -1 表示未打开。
};

} // namespace direct
