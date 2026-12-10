// SDK v1.1.0 生命周期诊断：读取设备信息后仅销毁上下文，不单独关闭设备。
// 不启用 CAN 通道、不发送 CAN 帧、不修改设备配置。
#include <dmcan.h>
#include <iostream>

int main() {
    std::cout << std::unitbuf;
    dmcan_context* context = nullptr;
    dmcan_context_create(&context);
    if (!context) {
        std::cerr << "context create failed\n";
        return 1;
    }
    const int count = dmcan_find_devices_with_type(context, USB2CANFD);
    std::cout << "single-device count=" << count << '\n';
    if (count != 1) {
        std::cerr << "requires exactly one device\n";
        dmcan_context_destroy(context);
        return 1;
    }
    dmcan_device_handle* device = nullptr;
    if (!dmcan_device_get(context, &device, 0) || !device || !dmcan_device_open(device)) {
        std::cerr << "device open failed\n";
        dmcan_context_destroy(context);
        return 1;
    }
    char version[128]{};
    dmcan_device_get_version(device, version, sizeof version);
    std::cout << "firmware=" << version << '\n';
    dmcan_channel_can_info_t timing{};
    const bool ok = dmcan_device_get_channel_baudrate(device, 0, &timing);
    std::cout << "query=" << ok << " fd=" << timing.canfd << " arbitration=" << timing.can_baudrate
              << " data=" << timing.canfd_baudrate << " sample=" << timing.can_sp << '/' << timing.canfd_sp
              << '\n';
    std::cout << "destroying context; SDK is responsible for device close\n";
    dmcan_context_destroy(context);
    std::cout << "context destroyed\n";
    return ok ? 0 : 1;
}
