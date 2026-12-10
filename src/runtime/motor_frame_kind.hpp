#pragma once
#include "motor_output.hpp"
#include <algorithm>

namespace direct::control {
inline bool dm_state_frame(const MotorFrame& frame, uint8_t command) {
    return frame.bus == BusRole::Hips && frame.data[7] == command &&
           std::all_of(frame.data.begin(), frame.data.begin() + 7, [](uint8_t b) {
               return b == 0xff;
           });
}

inline bool withdrawal_frame(const MotorFrame& frame) {
    if (frame.bus == BusRole::Wheels)
        return frame.id == 0x200 && std::all_of(frame.data.begin(), frame.data.end(), [](uint8_t b) {
                   return b == 0;
               });
    return dm_state_frame(frame, 0xfd) || frame.data == MotorOutput::encode({})[0].data;
}
}
