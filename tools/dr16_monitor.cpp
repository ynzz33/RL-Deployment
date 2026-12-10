// 只读观察遥控候选帧，供通道与拨杆映射核对。
#include "dr16.hpp"
#include "serial.hpp"
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

namespace {
volatile std::sig_atomic_t running = 1;

void stop(int) {
    running = 0;
}
}

int main(int argc, char** argv) {
    // 检查设备路径后循环接收遥控候选帧；串口失败时重新建立接收会话。
    if (argc != 2) {
        std::cerr << "用法: dr16_monitor 设备路径\n";
        return 2;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    direct::Serial port;
    direct::Dr16 parser;
    std::string error;
    using Clock = std::chrono::steady_clock;
    auto last = Clock::now(), report = last;
    bool candidate = false;
    while (running) {
        if (!port.open(argv[1], 100000, true, error)) {
            std::cerr << "串口打开失败: " << error << '\n';
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }
        parser.reset();
        candidate = false;
        std::cout << "DR16串口已打开，候选帧须人工验证\n";
        while (running) {
            uint8_t bytes[256];
            long n = port.read(bytes, sizeof bytes, 20, error);
            auto now = Clock::now();
            if (n < 0) {
                std::cerr << "串口断开: " << error << '\n';
                break;
            }
            if (n > 0)
                parser.feed(bytes, static_cast<std::size_t>(n), [&](const direct::Dr16Sample& s) {
                    last = now;
                    candidate = true;
                    if (now - report >= std::chrono::milliseconds(500)) {
                        std::cout << "候选 ch=" << s.channels[0] << ',' << s.channels[1] << ','
                                  << s.channels[2] << ',' << s.channels[3] << " s1=" << s.s1 << " s2=" << s.s2
                                  << " wheel=" << s.wheel << std::endl;
                        report = now;
                    }
                });
            if (candidate && now - last > std::chrono::milliseconds(50)) {
                candidate = false;
                parser.reset();
                std::cout << "超过50ms无候选帧\n";
            }
        }
        port.close();
        if (running)
            std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
