#pragma once
#include <string>

namespace direct::control {
// 由构建目标绑定对应的设备发现实现，返回指定序列号当前的 USB 总线和设备号。
std::string dual_can_usb_address(const std::string& serial);
}
