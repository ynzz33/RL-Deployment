// 只读观察 IMU 样本和解析统计。
#include "hi229.hpp"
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
    // 检查设备路径后循环读取和解码 IMU；串口失败时关闭并按间隔重试。
    if (argc != 2) {
        std::cerr << "用法: imu_monitor /dev/serial/by-id/设备名\n";
        return 2;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    direct::Serial port;
    direct::Hi229 parser;
    std::string error;
    using Clock = std::chrono::steady_clock;
    auto last = Clock::now(), report = last;
    bool online = false;
    while (running) {
        if (!port.open(argv[1], 921600, false, error)) {
            std::cerr << "串口打开失败: " << error << '\n';
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }
        parser.reset();
        online = false;
        std::cout << "串口已打开，等待有效IMU帧\n";
        while (running) {
            uint8_t bytes[1024];
            long n = port.read(bytes, sizeof bytes, 50, error);
            auto now = Clock::now();
            if (n < 0) {
                std::cerr << "串口断开: " << error << '\n';
                break;
            }
            if (n > 0)
                parser.feed(bytes, static_cast<std::size_t>(n), [&](const direct::ImuSample& s) {
                    last = now;
                    if (!online) {
                        online = true;
                        std::cout << "IMU在线\n";
                    }
                    if (now - report >= std::chrono::seconds(1)) {
                        const auto& stats = parser.stats();
                        std::cout << "imu_ms=" << s.sensor_ms << " euler_deg=" << s.euler_deg[0] << ','
                                  << s.euler_deg[1] << ',' << s.euler_deg[2] << " frames=" << stats.frames
                                  << " bytes=" << stats.bytes << " crc_errors=" << stats.crc_errors
                                  << " invalid=" << stats.invalid << std::endl;
                        report = now;
                    }
                });
            if (online && now - last > std::chrono::milliseconds(100)) {
                online = false;
                std::cout << "IMU离线：100ms无有效帧\n";
            }
        }
        port.close();
        if (running)
            std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
