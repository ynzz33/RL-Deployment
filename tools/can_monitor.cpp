#include "socketcan.hpp"
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace { volatile std::sig_atomic_t running = 1; void stop(int) { running = 0; } }
int main(int argc, char** argv) {
    if (argc != 2) { std::cerr << "用法: can_monitor SocketCAN接口名\n"; return 2; }
    std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
    direct::SocketCan port; std::string error;
    while (running) {
        if (!port.open(argv[1], error)) { std::cerr << "CAN打开失败: " << error << '\n'; std::this_thread::sleep_for(std::chrono::seconds(1)); continue; }
        std::cout << "SocketCAN已打开，只读接收\n";
        while (running) {
            direct::CanFrame frame; int result = port.receive(frame, 100, error);
            if (result < 0) { std::cerr << "CAN接收失败: " << error << '\n'; break; }
            if (result == 0) continue;
            std::cout << "id=0x" << std::hex << frame.id << " extended=" << frame.extended << " remote=" << frame.remote << " error=" << frame.error << " data=";
            for (unsigned i=0; i<frame.length; ++i) std::cout << std::setw(2) << std::setfill('0') << unsigned(frame.data[i]) << ' ';
            std::cout << std::dec << std::endl;
        }
        port.close(); if (running) std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
