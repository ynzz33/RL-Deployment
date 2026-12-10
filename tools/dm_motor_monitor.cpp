// H7 旧车标定驱动的电机反馈观察工具；不发电机控制帧。
#include "dm_can_receiver.hpp"
#include "motor_feedback.hpp"
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {
volatile std::sig_atomic_t running = 1;

void stop(int) {
    running = 0;
}

bool parse_index(const char* p, int& out) {
    char* end = nullptr;
    const long n = std::strtol(p, &end, 10);
    if (!p[0] || !end || *end || n < 0 || n > 1024)
        return false;
    out = static_cast<int>(n);
    return true;
}
}

int main(int argc, char** argv) {
    // 核对髋/轮设备选择，启动接收后按标定解码并显示反馈状态。
    int hip = -1, wheel = -1;
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if ((option != "--hip" && option != "--wheel") || i + 1 >= argc) {
            std::cerr << "用法: dm_motor_monitor [--hip 设备索引] [--wheel 设备索引]\n";
            return 2;
        }
        int index = -1;
        if (!parse_index(argv[++i], index))
            return 2;
        if (option == "--hip") {
            if (hip >= 0)
                return 2;
            hip = index;
        } else {
            if (wheel >= 0)
                return 2;
            wheel = index;
        }
    }
    if (hip < 0 && wheel < 0) {
        std::cerr << "必须指定髋或轮设备索引\n";
        return 2;
    }
    direct::MotorFeedbackDecoder decoder(direct::old_car_h7_profile(), hip, wheel);
    if (!decoder.configured()) {
        std::cerr << "H7 电机配置无效\n";
        return 1;
    }
    direct::DmCanReceiver receiver;
    std::string error;
    const int count = receiver.discover(error);
    if (count < 0) {
        std::cerr << error << '\n';
        return 1;
    }
    std::cout << "单路转换器=" << count << "；索引只用于观察，必须核对设备身份\n";
    receiver.show_devices();
    std::vector<int> indices;
    if (hip >= 0)
        indices.push_back(hip);
    if (wheel >= 0 && wheel != hip)
        indices.push_back(wheel);
    if (!receiver.start(indices, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::cout << "接收观察模式：应用不发送CAN帧；CAN硬件可能发送ACK。\n";
    using Clock = std::chrono::steady_clock;
    auto last_report = Clock::now();
    uint64_t matched = 0, unmatched = 0, seen_drops = 0, seen_errors = 0, seen_invalid = 0;
    while (running) {
        const auto before = receiver.stats();
        if (before.queue_drops != seen_drops || before.errors != seen_errors ||
            before.invalid != seen_invalid) {
            decoder.mark_discontinuity();
            seen_drops = before.queue_drops;
            seen_errors = before.errors;
            seen_invalid = before.invalid;
        }
        for (const auto& frame : receiver.take_frames()) {
            if (decoder.feed(frame))
                ++matched;
            else
                ++unmatched;
        }
        auto now = Clock::now();
        if (now - last_report >= std::chrono::seconds(1)) {
            const auto ns =
                std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            const auto stats = receiver.stats();
            std::cout << "匹配=" << matched << " 未匹配=" << unmatched << " SDK错误=" << stats.errors
                      << " 接收队列丢弃=" << stats.queue_drops << " 非法帧=" << stats.invalid << '\n';
            if (hip >= 0)
                for (std::size_t i = 0; i < decoder.hips().size(); ++i) {
                    const auto& h = decoder.hips()[i];
                    std::cout << "髋[" << i << "] " << (h.online(ns) ? "在线" : "离线") << " seen=" << h.seen;
                    if (h.seen)
                        std::cout << " age_ms=" << (ns - h.received_ns) / 1000000.0
                                  << " motor_id=" << unsigned(h.motor_id)
                                  << " status=" << unsigned(h.status_raw)
                                  << " fault=" << h.fault_confirmed(ns) << " enabled=" << h.enabled(ns)
                                  << " pos_rad=" << h.position_rad << " zeroed_rad=" << h.zeroed_rad
                                  << " continuous_rad=" << h.continuous_rad
                                  << " continuity_valid=" << h.continuity_valid
                                  << " vel_rad_s=" << h.velocity_rad_s << " torque_nm=" << h.torque_nm
                                  << " temp=" << unsigned(h.temp_mos) << '/' << unsigned(h.temp_rotor);
                    std::cout << '\n';
                }
            if (wheel >= 0)
                for (std::size_t i = 0; i < decoder.wheels().size(); ++i) {
                    const auto& w = decoder.wheels()[i];
                    std::cout << "轮[" << i << "] " << (w.online(ns) ? "在线" : "离线") << " seen=" << w.seen;
                    if (w.seen)
                        std::cout << " age_ms=" << (ns - w.received_ns) / 1000000.0
                                  << " encoder=" << w.encoder_code << " rpm=" << w.speed_rpm
                                  << " current_raw=" << w.current_raw << " angle_rad=" << w.angle_rad
                                  << " continuous_rad=" << w.continuous_rad
                                  << " continuity_valid=" << w.continuity_valid
                                  << " vel_rad_s=" << w.velocity_rad_s << " temp=" << int(w.temperature);
                    std::cout << '\n';
                }
            std::cout << std::flush;
            last_report = now;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
