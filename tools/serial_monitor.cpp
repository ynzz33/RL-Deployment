// 只读显示串口原始字节，断开后按间隔重试。
#include "serial.hpp"
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>

namespace {
volatile std::sig_atomic_t running = 1;

void stop(int) {
    running = 0;
}
}

int main(int argc, char** argv) {
    // 核对路径、速率和校验选项，再循环显示原始字节并处理断线重试。
    if (argc != 4 || (std::string(argv[3]) != "8N1" && std::string(argv[3]) != "8E1")) {
        std::cerr << "用法: serial_monitor 设备路径 波特率 8N1|8E1\n";
        return 2;
    }
    char* end = nullptr;
    errno = 0;
    auto baud = std::strtoul(argv[2], &end, 10);
    if (errno || !end || *end || baud == 0 || baud > 4000000) {
        std::cerr << "无效波特率\n";
        return 2;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    direct::Serial port;
    std::string error;
    while (running) {
        if (!port.open(argv[1], static_cast<unsigned>(baud), std::string(argv[3]) == "8E1", error)) {
            std::cerr << "串口打开失败: " << error << '\n';
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }
        std::cout << "串口已打开；显示原始字节，不解析协议\n";
        while (running) {
            uint8_t data[256];
            long count = port.read(data, sizeof data, 100, error);
            if (count < 0) {
                std::cerr << "串口断开: " << error << '\n';
                break;
            }
            if (count == 0)
                continue;
            for (long i = 0; i < count; ++i)
                std::cout << std::hex << std::setw(2) << std::setfill('0') << unsigned(data[i]) << ' ';
            std::cout << std::dec << std::endl;
        }
        port.close();
        if (running)
            std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
