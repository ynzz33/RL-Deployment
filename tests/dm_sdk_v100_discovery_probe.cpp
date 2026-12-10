// 达妙 SDK v1.0.0 诊断：枚举 USB，不启用 CAN 通道或更改配置。
#include <stddef.h>
#include <pub_user.h>
#include <iostream>

int main() {
    std::cout << std::unitbuf;
    damiao_handle* context = damiao_handle_create(DEV_USB2CANFD);
    if (!context) {
        std::cerr << "context create failed\n";
        return 1;
    }
    std::cout << "context created\n";
    const int count = damiao_handle_find_devices(context);
    std::cout << "single-device count=" << count << '\n';
    std::cout << "destroying context\n";
    damiao_handle_destroy(context);
    std::cout << "context destroyed\n";
    return count < 0 ? 1 : 0;
}
