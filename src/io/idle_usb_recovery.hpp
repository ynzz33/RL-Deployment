#pragma once

#include <atomic>
#include <iosfwd>
#include <string>

namespace direct::control {

struct LiveDeviceConfig;

// 串口工作线程只探测本设备。任何身份变化或非超时错误都交回原有重试路径。
bool serial_usb_timed_out(const std::string& serial, const std::string& can_address, bool imu) noexcept;

// 仅供已确认底盘失能、且尚未打开运行期设备的入口调用。
// 两路串口 USB 请求都超时时最多复位一次，要求同组设备重新枚举。
bool prepare_idle_usb(const LiveDeviceConfig& config, const std::atomic<bool>& stop, std::ostream& log);

}
