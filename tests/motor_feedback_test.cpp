// 验证电机反馈解码、故障计时和连续角失效。
#include "motor_feedback.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
void require(bool value, const char* what) {
    if (!value) {
        std::cerr << "FAIL: " << what << '\n';
        std::exit(1);
    }
}

bool near(float a, float b) {
    return std::fabs(a - b) < 0.00002f;
}

direct::DmCanFrame hip(uint32_t id, int64_t ns, uint16_t angle, uint8_t status) {
    direct::DmCanFrame f{};
    f.device_index = 3;
    f.id = id;
    f.length = 8;
    f.host_monotonic_ns = ns;
    const auto motor_id = uint8_t(id >= 0x10 ? id - 0x10 : id);
    f.data[0] = uint8_t(status << 4 | motor_id);
    f.data[1] = uint8_t(angle >> 8);
    f.data[2] = uint8_t(angle);
    f.data[3] = 0;
    f.data[4] = 0;
    f.data[5] = 0;
    f.data[6] = 42;
    f.data[7] = 43;
    return f;
}

direct::DmCanFrame wheel(uint16_t angle, int64_t ns, uint32_t id) {
    direct::DmCanFrame f{};
    f.device_index = 7;
    f.id = id;
    f.length = 8;
    f.host_monotonic_ns = ns;
    f.data[0] = uint8_t(angle >> 8);
    f.data[1] = uint8_t(angle);
    f.data[2] = 0;
    f.data[3] = 60;
    f.data[4] = 0x03;
    f.data[5] = 0xe8;
    f.data[6] = 30;
    return f;
}
}

int main() {
    const auto profile = direct::old_car_h7_profile();
    for (const auto& axis : profile.hips)
        require(axis.torque_max == 54.0f, "MIT torque range on all four hips");
    require(profile.hips[2].sign == -1, "right hip sign");
    direct::MotorFeedbackDecoder decoder(profile, 3, 7);
    require(decoder.configured(), "valid configuration");
    auto f = hip(0x11, 1000000000, 0, 1);
    require(decoder.feed(f), "left-front DM");
    auto h = decoder.hips()[0];
    require(h.motor_id == 1 && h.status_raw == 1 && h.temp_mos == 42 && h.temp_rotor == 43, "DM metadata");
    require(near(h.position_rad, -3.14159f) && near(h.zeroed_rad, -3.14159f + 0.476998f),
            "DM position and zero");
    require(near(h.velocity_rad_s, -45.0f) && near(h.torque_nm, -54.0f), "DM velocity and torque");
    require(h.enabled(1000000000), "DM enabled");
    auto r = hip(0x12, 1000000000, 0, 1);
    require(decoder.feed(r), "right-front DM");
    require(near(decoder.hips()[2].position_rad, 3.14159f) && near(decoder.hips()[2].torque_nm, 54.0f),
            "DM feedback sign and ID mapping");
    f = hip(0x11, 1010000000, 0, 8);
    require(decoder.feed(f), "DM fault sample");
    require(decoder.hips()[0].enabled(1109999999) && !decoder.hips()[0].fault_confirmed(1109999999),
            "pending fault behavior");
    require(decoder.hips()[0].fault_confirmed(1110000000) && !decoder.hips()[0].enabled(1110000000),
            "100ms fault boundary");
    require(decoder.hips()[0].online(1210000000) && !decoder.hips()[0].online(1210000001),
            "200ms online boundary");
    f = hip(0x11, 1120000000, 0, 1);
    require(decoder.feed(f) && !decoder.hips()[0].fault_confirmed(1120000000), "fault reset");
    decoder.reset();
    require(decoder.feed(hip(0x11, 2000000000, 65534, 1)) && decoder.feed(hip(0x11, 2001000000, 2, 1)),
            "DM wrap samples");
    require(decoder.hips()[0].turns == 1 && decoder.hips()[0].continuity_valid, "DM forward wrap");
    require(decoder.feed(hip(0x11, 2202000000, 3, 1)) && !decoder.hips()[0].continuity_valid,
            "DM gap makes continuity uncertain");
    auto w = wheel(1, 3000000000, 0x202);
    require(decoder.feed(w), "left DJI");
    require(decoder.wheels()[0].encoder_code == 8191 && decoder.wheels()[0].speed_rpm == -60 &&
                decoder.wheels()[0].current_raw == -1000,
            "DJI sign and fields");
    require(near(decoder.wheels()[0].velocity_rad_s, -60.0f * (0.1047197551f / 15.3333333f)),
            "DJI gear conversion");
    require(decoder.feed(wheel(8191, 3000000000, 0x201)) && decoder.feed(wheel(1, 3001000000, 0x201)),
            "right DJI wrap samples");
    require(decoder.wheels()[1].turns == 1, "DJI wrap");
    require(!decoder.feed(wheel(8192, 3002000000, 0x201)), "DJI out-of-range encoder rejected");
    decoder.mark_discontinuity();
    require(!decoder.wheels()[0].continuity_valid && !decoder.wheels()[1].continuity_valid,
            "upstream loss marks continuity uncertain");
    f = hip(0x11, 4000000000, 1, 1);
    f.device_index = 7;
    require(!decoder.feed(f), "wrong device rejected");
    f.device_index = 3;
    f.length = 7;
    require(!decoder.feed(f), "short frame rejected");
    f.length = 8;
    f.extended = true;
    require(!decoder.feed(f), "extended frame rejected");
    f.extended = false;
    f.remote = true;
    require(!decoder.feed(f), "remote frame rejected");
    f.remote = false;
    f.data[0] = 0x12;
    require(!decoder.feed(f), "DM payload ID mismatch rejected");
    auto invalid = profile;
    invalid.hips[0].sign = 0;
    direct::MotorFeedbackDecoder bad(invalid, 3, -1);
    require(!bad.configured(), "invalid profile rejected");
    std::cout << "PASS H7 DM/DJI feedback, bus mapping, status, timeout and wrap\n";
}
