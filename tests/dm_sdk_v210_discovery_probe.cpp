// SDK v2.1.0 只做枚举及版本核对：不打开设备、不启用 CAN、不读写配置。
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
    if (!dmcan_check_version(DMCAN_VERSION_INT)) {
        std::cerr << "SDK header/library version mismatch\n";
        dmcan_context_destroy(context);
        return 1;
    }
    const int count = dmcan_find_devices_with_type(context, USB2CANFD_S);
    std::cout << "single-device count=" << count << '\n';
    for (int i = 0; i < count; ++i) {
        dmcan_device_handle* device = nullptr;
        if (!dmcan_device_get(context, &device, i) || !device) {
            std::cerr << "get failed\n";
            dmcan_context_destroy(context);
            return 1;
        }
        dmcan_device_type_t type{};
        int pid = 0, vid = 0;
        unsigned char* serial = nullptr;
        dmcan_device_get_info(device, &type, &pid, &vid, &serial);
        std::cout << "index=" << i << " type=" << int(type) << " vid=" << std::hex << vid << " pid=" << pid
                  << std::dec << " serial=" << (serial ? reinterpret_cast<const char*>(serial) : "unknown")
                  << '\n';
    }
    std::cout << "destroying context\n";
    dmcan_context_destroy(context);
    std::cout << "context destroyed\n";
    return count < 0 ? 1 : 0;
}
