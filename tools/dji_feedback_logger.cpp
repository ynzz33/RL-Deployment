// DJI 单电机反馈采集；不发送电机控制帧。
#include "dm_can_receiver.hpp"
#include "dji_test_log.hpp"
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
    // 校验采集参数并独占创建日志，接入电调反馈后按时长或停止信号结束。
    if (argc != 4 && argc != 5) {
        std::cerr << "用法: dji_feedback_logger 设备索引 反馈ID(0=同时观察201和202) 新日志.csv [时长ms]\n";
        return 2;
    }
    long index = 0, id = 0;
    if (!dji_test::number(argv[1], 10, index) || index < 0 || index > 1024)
        return 2;
    if (!dji_test::number(argv[2], 16, id) || (id != 0 && id != 0x201 && id != 0x202))
        return 2;
    long duration = 0;
    if (argc == 5 && (!dji_test::number(argv[4], 10, duration) || duration <= 0 || duration > 3600000))
        return 2;
    dji_test::Csv log(argv[3]);
    if (!log.good()) {
        std::cerr << "无法独占创建日志（路径不可写或文件已存在）\n";
        return 2;
    }
    direct::DmCanReceiver receiver;
    std::string error;
    int count = receiver.discover(error);
    if (count < 0 || index >= count) {
        std::cerr << "设备不可用: " << error << '\n';
        return 1;
    }
    receiver.show_devices();
    if (!receiver.start(
            {static_cast<int>(index)}, error, direct::DmCanReceiver::ChannelProfile::DjiClassicCompatible)) {
        std::cerr << error << '\n';
        return 1;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    uint64_t matched = 0, invalid = 0, id201 = 0, id202 = 0;
    const auto start = std::chrono::steady_clock::now();
    std::cout << "只接收，按 Ctrl+C 停止；请手动确认设备身份。\n";
    auto drain = [&] {
        for (const auto& f : receiver.take_frames()) {
            if ((id ? f.id != static_cast<uint32_t>(id) : (f.id != 0x201 && f.id != 0x202)) || f.extended ||
                f.remote || f.length != 8 || f.channel != 0 || f.can_fd)
                continue;
            unsigned encoder = (unsigned(f.data[0]) << 8) | f.data[1];
            if (encoder >= 8192) {
                ++invalid;
                continue;
            }
            dji_test::Record r{};
            r.begin = r.end = f.host_monotonic_ns;
            r.sdk = f.sdk_timestamp_raw;
            r.id = f.id;
            r.accepted = true;
            for (unsigned i = 0; i < 8; ++i)
                r.bytes[i] = f.data[i];
            log.write(r);
            ++matched;
            if (f.id == 0x201)
                ++id201;
            else
                ++id202;
        }
        log.flush();
    };
    while (running && log.good() &&
           (!duration || std::chrono::steady_clock::now() - start < std::chrono::milliseconds(duration))) {
        drain();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    receiver.close(); // 停止回调后落完最后一批，避免退出尾部丢记录
    drain();
    const auto stats = receiver.stats();
    std::cout << "匹配=" << matched << " id201=" << id201 << " id202=" << id202 << " 编码器无效=" << invalid
              << " SDK错误=" << stats.errors << " 队列丢帧=" << stats.queue_drops
              << " 非法帧=" << stats.invalid << '\n';
    return log.good() && matched && !invalid && !stats.errors && !stats.queue_drops && !stats.invalid ? 0 : 1;
}
