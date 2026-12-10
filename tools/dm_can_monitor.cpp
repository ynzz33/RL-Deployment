// 达妙 USB2CANFD 接收观察程序；不改变波特率、不发送 CAN 应用帧。
#include "dm_can_receiver.hpp"
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {
volatile std::sig_atomic_t running = 1;

void stop(int) {
    running = 0;
}

bool parse_index(const char* arg, int& result) {
    char* end = nullptr;
    long value = std::strtol(arg, &end, 10);
    if (!arg[0] || !end || *end || value < 0 || value > 1024)
        return false;
    result = static_cast<int>(value);
    return true;
}

std::string read_value(const std::filesystem::path& path) {
    std::ifstream stream(path);
    std::string value;
    std::getline(stream, value);
    return value;
}

int list_usb() {
    std::error_code error;
    std::filesystem::directory_iterator entries("/sys/bus/usb/devices", error);
    if (error) {
        std::cerr << "无法读取 USB 设备列表: " << error.message() << '\n';
        return 1;
    }
    unsigned count = 0;
    for (const auto& entry : entries) {
        const auto path = entry.path();
        if (read_value(path / "idVendor") != "34b7" || read_value(path / "idProduct") != "6877")
            continue;
        ++count;
        std::cout << "单路USB2CANFD: serial=" << read_value(path / "serial")
                  << " bus=" << read_value(path / "busnum") << " device=" << read_value(path / "devnum")
                  << '\n';
    }
    std::cout << "设备数=" << count << "；以上不是SDK索引，开始监控时需再核对SDK列表。\n";
    return 0;
}
}

int main(int argc, char** argv) {
    // 解析枚举/监控模式，核对通道配置后接收打印，结束时关闭接收器。
    if (argc < 2 || (std::string(argv[1]) != "--list" && std::string(argv[1]) != "--monitor")) {
        std::cerr << "用法: dm_can_monitor --list | --monitor 设备索引 [设备索引...]\n";
        return 2;
    }
    const bool list_only = std::string(argv[1]) == "--list";
    if ((list_only && argc != 2) || (!list_only && argc < 3))
        return 2;
    // SDK v1.1 发现但未打开设备时销毁 context 会崩溃；列表使用只读 sysfs。
    if (list_only)
        return list_usb();
    std::vector<int> indices;
    for (int i = 2; i < argc; ++i) {
        int index = 0;
        if (!parse_index(argv[i], index)) {
            std::cerr << "无效设备索引\n";
            return 2;
        }
        indices.push_back(index);
    }
    direct::DmCanReceiver receiver;
    std::string error;
    int count = receiver.discover(error);
    if (count < 0) {
        std::cerr << error << '\n';
        return 1;
    }
    std::cout << "单路USB2CANFD设备数=" << count << '\n';
    receiver.show_devices();
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    if (!receiver.start(indices, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    for (const auto& info : receiver.device_info()) {
        std::cout << "设备=" << info.index << " 仲裁=" << info.arbitration_bps << " 数据=" << info.data_bps
                  << " 采样点=" << info.arbitration_sample << '/' << info.data_sample << '\n';
    }
    std::cout << "已启用CAN通道：不发送应用帧，但硬件可能发送ACK；设备索引可能随插拔变化。\n";
    auto last_report = std::chrono::steady_clock::now();
    while (running) {
        for (const auto& frame : receiver.take_frames()) {
            std::cout << "dev=" << frame.device_index << " ch=" << unsigned(frame.channel) << " id=0x"
                      << std::hex << frame.id << std::dec << " fd=" << frame.can_fd << " brs=" << frame.brs
                      << " ext=" << frame.extended << " rtr=" << frame.remote
                      << " esi=" << frame.error_state_indicator << " dir_raw=" << frame.direction_raw
                      << " ack_raw=" << frame.ack_raw << " sdk_time_raw=" << frame.sdk_timestamp_raw
                      << " host_monotonic_ns=" << frame.host_monotonic_ns << " len=" << unsigned(frame.length)
                      << " data=";
            for (unsigned i = 0; i < frame.length && !frame.remote; ++i)
                std::cout << std::hex << std::setw(2) << std::setfill('0') << unsigned(frame.data[i]) << ' ';
            std::cout << std::dec << '\n';
        }
        auto now = std::chrono::steady_clock::now();
        if (now - last_report >= std::chrono::seconds(1)) {
            const auto s = receiver.stats();
            std::cout << "统计 RX=" << s.callbacks << " ERR=" << s.errors << " 队列丢弃=" << s.queue_drops
                      << " 非法帧=" << s.invalid << std::endl;
            last_report = now;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
