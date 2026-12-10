// 仅在已确认 1M/4M 后使能接收，观察3秒；正常 CAN 通道可能发送ACK。
// 不发送应用CAN帧，不修改波特率或电机参数。
#include <dmcan.h>
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

namespace {
std::atomic<unsigned> frames{0}, errors{0};

void on_frame(dmcan_device_handle*, usb_rx_frame_t*) {
    ++frames;
}

void on_error(dmcan_device_handle*, usb_rx_frame_t*) {
    ++errors;
}
}

int main() {
    std::cout << std::unitbuf;
    dmcan_context* context = nullptr;
    dmcan_context_create(&context);
    if (!context)
        return 1;
    const int count = dmcan_find_devices_with_type(context, USB2CANFD);
    std::cout << "single-device count=" << count << '\n';
    if (count != 1) {
        std::cerr << "requires exactly one device; SDK cleanup on unopened devices is not yet safe\n";
        return 2;
    }
    dmcan_device_handle* device = nullptr;
    if (!dmcan_device_get(context, &device, 0) || !device || !dmcan_device_open(device)) {
        std::cerr << "open failed; SDK cleanup on unopened device is not yet safe\n";
        return 2;
    }
    dmcan_channel_can_info_t timing{};
    if (!dmcan_device_get_channel_baudrate(device, 0, &timing) || !timing.canfd ||
        timing.can_baudrate != 1000000 || timing.canfd_baudrate != 4000000) {
        std::cerr << "timing unavailable or not 1M/4M; channel remains disabled\n";
        dmcan_context_destroy(context);
        return 1;
    }
    dmcan_device_hook_recv_callback(device, on_frame);
    dmcan_device_hook_err_callback(device, on_error);
    if (!dmcan_device_enable_channel(device, 0)) {
        std::cerr << "enable channel failed\n";
        dmcan_context_destroy(context);
        return 1;
    }
    std::cout << "channel enabled for observation; no application frames sent\n";
    std::this_thread::sleep_for(std::chrono::seconds(3));
    std::cout << "received=" << frames.load() << " errors=" << errors.load() << '\n';
    dmcan_context_destroy(context);
    std::cout << "context destroyed\n";
}
