#pragma once
#include <string>
namespace direct::control {
// Dual converter identity: VID 34b7, PID 6632, exact serial and USB address.
std::string dual_can_usb_address(const std::string& serial);
}
