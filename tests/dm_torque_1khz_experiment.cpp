// 单电机限时力矩实机实验，会执行使能、力矩发送和失能。
#include <dmcan.h>
#include "../include/robot_calibration.hpp"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <mutex>
#include <vector>
#include <thread>
#ifndef TEST_DURATION_MS
#define TEST_DURATION_MS 20000
#endif

namespace {
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t running = 1;
std::atomic<unsigned> rx_count{0}, enabled_count{0}, disabled_count{0};
std::atomic<bool> disabling{false};

struct Record {
    int64_t ns;
    uint64_t sdk_time;
    char kind;
    uint32_t id;
    bool accepted;
    uint8_t data[8];
};

std::mutex log_mutex;
std::vector<Record> records;
std::atomic<unsigned> log_dropped{0};

void save(char kind, uint32_t id, const uint8_t* data, bool ok, uint64_t sdk_time = 0) {
    Record r{};
    r.ns = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
    r.kind = kind;
    r.id = id;
    r.accepted = ok;
    r.sdk_time = sdk_time;
    for (int i = 0; i < 8; ++i)
        r.data[i] = data[i];
    std::lock_guard<std::mutex> lock(log_mutex);
    if (records.size() < 65536)
        records.push_back(r);
    else
        ++log_dropped;
}

void stop(int) {
    running = 0;
}

void receive(dmcan_device_handle*, usb_rx_frame_t* f) {
    if (!f || f->head.ext || f->head.rtr || f->head.can_id != 0x11 || f->head.dlc != 8 ||
        (f->payload[0] & 0x0f) != 1)
        return;
    save('R', f->head.can_id, f->payload, true, f->head.time_stamp);
    ++rx_count;
    if ((f->payload[0] >> 4) == 1)
        ++enabled_count;
    if (disabling.load() && (f->payload[0] >> 4) == 0)
        ++disabled_count;
}
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "需要指定新日志文件\n";
        return 2;
    }
    std::ifstream existing(argv[1]);
    if (existing.good()) {
        std::cerr << "日志已存在\n";
        return 2;
    }
    std::ofstream log(argv[1], std::ios::out);
    if (!log) {
        std::cerr << "无法创建日志\n";
        return 2;
    }
    records.reserve(65536);
    std::cout << std::unitbuf;
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    dmcan_context* ctx = nullptr;
    dmcan_context_create(&ctx);
    if (!ctx)
        return 1;
    if (dmcan_find_devices_with_type(ctx, USB2CANFD) != 1) {
        std::cerr << "设备数量不为1，未发送命令\n";
        std::_Exit(2);
    }
    dmcan_device_handle* dev = nullptr;
    if (!dmcan_device_get(ctx, &dev, 0) || !dev || !dmcan_device_open(dev)) {
        std::cerr << "设备打开失败，未发送命令\n";
        std::_Exit(2);
    }
    dmcan_channel_can_info_t cfg{};
    if (!dmcan_device_get_channel_baudrate(dev, 0, &cfg) || !cfg.canfd || cfg.can_baudrate != 1000000 ||
        cfg.canfd_baudrate != 4000000) {
        std::cerr << "位时序不符，未发送命令\n";
        dmcan_context_destroy(ctx);
        return 1;
    }
    dmcan_device_hook_recv_callback(dev, receive);
    if (!dmcan_device_enable_channel(dev, 0)) {
        std::cerr << "CAN通道未启用，未发送命令\n";
        dmcan_context_destroy(ctx);
        return 1;
    }
    uint8_t enable[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc};
    bool enabled = dmcan_device_send_can(dev, 0, 0x01, true, false, false, true, 8, enable);
    save('E', 0x01, enable, enabled);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // 原 H7 纯力矩帧：P/V=0x0fff，Kp=Kd=0，T按 ±40Nm 线性量化。
    constexpr float range = direct::ChassisCalibration::hip_mit_torque_max;
    constexpr uint16_t torque_code = static_cast<uint16_t>((0.8f + range) / (2.f * range) * 4095.0f);
    static_assert(torque_code == 2077, "unexpected torque code");
    uint8_t torque[8] = {0x0f, 0xff, 0xff, 0xf0, 0x00, 0x00, uint8_t(torque_code >> 8), uint8_t(torque_code)};
    uint8_t disable[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd};
    const auto start = Clock::now(), deadline = start + std::chrono::milliseconds(TEST_DURATION_MS);
    auto next = start;
    unsigned sent = 0, failed = 0, late_events = 0;
    while (enabled && enabled_count.load() > 0 && running && Clock::now() < deadline) {
        const bool ok = dmcan_device_send_can(dev, 0, 0x01, true, false, false, true, 8, torque);
        save('T', 0x01, torque, ok);
        if (!ok) {
            ++failed;
            break;
        }
        ++sent;
        next += std::chrono::milliseconds(1);
        if (next < Clock::now()) {
            ++late_events;
            next = Clock::now() + std::chrono::milliseconds(1);
        }
        std::this_thread::sleep_until(next);
    }
    disabling = true;
    unsigned disable_sent = 0;
    for (int i = 0; i < 3 && disabled_count.load() == 0; ++i) {
        const bool ok = dmcan_device_send_can(dev, 0, 0x01, true, false, false, true, 8, disable);
        save('D', 0x01, disable, ok);
        if (ok)
            ++disable_sent;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "torque_code=" << torque_code
              << " decoded_nm=" << (float(torque_code) * (2.f * range) / 4095.0f - range)
              << " torque_submitted=" << sent << " send_failures=" << failed << " late_events=" << late_events
              << " disable_submitted=" << disable_sent << " feedback=" << rx_count.load()
              << " enabled_feedback=" << enabled_count.load()
              << " disabled_feedback=" << disabled_count.load() << '\n';
    log << "monotonic_ns,sdk_timestamp_raw,kind,can_id,accepted,b0,b1,b2,b3,b4,b5,b6,b7\n";
    {
        std::lock_guard<std::mutex> lock(log_mutex);
        for (const auto& r : records) {
            log << r.ns << ',' << r.sdk_time << ',' << r.kind << ',' << r.id << ',' << r.accepted;
            for (auto b : r.data)
                log << ',' << unsigned(b);
            log << '\n';
        }
    }
    log.flush();
    std::cout << "log_dropped=" << log_dropped.load() << '\n';
    const bool valid = sent > 0 && failed == 0 && disable_sent > 0 && disabled_count.load() > 0 &&
                       log.good() && log_dropped.load() == 0;
    dmcan_context_destroy(ctx);
    return valid ? 0 : 1;
}
