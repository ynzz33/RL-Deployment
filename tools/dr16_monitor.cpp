// 只读观察遥控候选帧，供通道与拨杆映射核对。
#include "dr16.hpp"
#include "serial.hpp"
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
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
    const bool all = argc == 3 && std::string(argv[2]) == "--all";
    const bool wait_down = argc == 3 && std::string(argv[2]) == "--wait-down";
    if (argc != 2 && !all && !wait_down) {
        std::cerr << "用法: dr16_monitor 设备路径 [--all|--wait-down]\n";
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
        Clock::time_point centered_since{};
        bool centered = false;
        unsigned received = 0, frames = 0, aligned = 0;
        int last_s1 = -1, last_s2 = -1, min_wheel = 1024, max_wheel = -1024;
        direct::Dr16Sample previous{};
        unsigned switches = 0;
        std::cout << "DR16串口已打开，候选帧须人工验证\n";
        while (running) {
            uint8_t bytes[256];
            long n = port.read(bytes, sizeof bytes, 20, error);
            auto now = Clock::now();
            if (n < 0) {
                std::cerr << "串口断开: " << error << '\n';
                break;
            }
            if (n > 0) {
                const auto errors_before = parser.decode_errors();
                received += static_cast<unsigned>(n);
                // 单次 read 正好一帧时独立核对原始开关位。仅作诊断，不参与解码。
                if (n == 18) {
                    ++aligned;
                    switches |= 1u << (bytes[5] >> 4);
                    const int wheel = 1024 - (bytes[16] | (bytes[17] << 8));
                    min_wheel = std::min(min_wheel, wheel);
                    max_wheel = std::max(max_wheel, wheel);
                }
                parser.feed(bytes, static_cast<std::size_t>(n), [&](const direct::Dr16Sample& s) {
                    ++frames;
                    if (wait_down) {
                        // 只以连续的新遥控帧确认左下和回中。断流、换档或偏杆则重新计时。
                        const bool neutral = s.s1 == 2 && std::abs(s.wheel) <= 80 &&
                            std::all_of(s.channels.begin(), s.channels.end(), [](int v) { return std::abs(v) <= 40; });
                        if (!centered || !candidate || now - last > std::chrono::milliseconds(50) || !neutral)
                            centered_since = now;
                        centered = neutral;
                    }
                    last = now;
                    candidate = true;
                    const bool changed = s.channels != previous.channels || s.wheel != previous.wheel;
                    if (s.s1 != last_s1 || s.s2 != last_s2 || (all && changed) ||
                        now - report >= std::chrono::milliseconds(500)) {
                        std::cout << "候选 ch=" << s.channels[0] << ',' << s.channels[1] << ','
                                  << s.channels[2] << ',' << s.channels[3] << " s1=" << s.s1 << " s2=" << s.s2
                                  << " wheel=" << s.wheel << " frames=" << frames << " errors=" << parser.decode_errors()
                                  << " skips=" << parser.sync_skips() << " bytes=" << received;
                        if (all && n == 18)
                            std::cout << " byte5=" << unsigned(bytes[5]) << " wire5=" << (bytes[16] | (bytes[17] << 8));
                        std::cout << std::endl;
                        previous = s;
                        last_s1 = s.s1;
                        last_s2 = s.s2;
                        report = now;
                    }
                });
                if (wait_down) {
                    if (parser.decode_errors() != errors_before)
                        centered = false;
                    if (running && centered && last == now && now - centered_since >= std::chrono::seconds(1))
                        return 0;
                    continue;
                }
            }
            if (received >= 1260) {
                std::cout << "raw18=" << aligned << " switch_mask=" << switches
                          << " wheel_range=" << min_wheel << ',' << max_wheel
                          << " valid=" << frames << " errors=" << parser.decode_errors() << std::endl;
                aligned = switches = received = frames = 0;
                min_wheel = 1024;
                max_wheel = -1024;
            }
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
    return wait_down ? 1 : 0;
}
