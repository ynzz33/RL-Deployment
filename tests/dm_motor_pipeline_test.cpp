// 使用 SDK 替身验证接收至电机反馈解析链路。
#include "dm_can_receiver.hpp"
#include "motor_feedback.hpp"
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace {
void stop(int) {
}
}

int main() {
    std::signal(SIGINT, stop);
    direct::DmCanReceiver receiver;
    std::string error;
    if (receiver.discover(error) != 1 || !receiver.start({0}, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    direct::MotorFeedbackDecoder decoder(direct::old_car_h7_profile(), 0, -1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1600));
    auto frames = receiver.take_frames();
    if (frames.size() != 25) {
        std::cerr << "FAIL SDK frame count\n";
        return 1;
    }
    for (const auto& frame : frames)
        if (!decoder.feed(frame)) {
            std::cerr << "FAIL SDK frame decoding\n";
            return 1;
        }
    if (!decoder.hips()[0].seen || decoder.hips()[0].motor_id != 1 || decoder.hips()[0].torque_nm != -40.0f) {
        std::cerr << "FAIL SDK frame to H7 hip feedback\n";
        return 1;
    }
    std::cout << "PASS mock SDK to H7 hip feedback\n";
}
