#pragma once
#include <string>

namespace direct::control {
// 双路转换器身份：VID 34b7、PID 6632，同时精确匹配序列号和 USB 地址。
std::string dual_can_usb_address(const std::string& serial);
}
