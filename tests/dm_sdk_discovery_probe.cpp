// 诊断工具：仅按官方通用扫描流程创建、列出和销毁 SDK 上下文。
// 不打开设备、不启用通道、不读写 CAN 帧或配置；调用真实 SDK 时仍会枚举 USB。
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
    std::cout << "context created\n";
    const int count = dmcan_find_devices(context);
    std::cout << "all device count=" << count << '\n';
    if (count >= 0)
        dmcan_show_all_devices(context);
    std::cout << "destroying context\n";
    dmcan_context_destroy(context);
    std::cout << "context destroyed\n";
    return count < 0 ? 1 : 0;
}
