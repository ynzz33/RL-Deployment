// SDK v1.0.0 只读取设备信息和通道现有位时序，不启用CAN、不写配置。
#include <stddef.h>
#include <pub_user.h>
#include <chrono>
#include <iostream>
#include <thread>

int main() {
    std::cout << std::unitbuf;
    damiao_handle* context = damiao_handle_create(DEV_USB2CANFD);
    if (!context) {
        std::cerr << "context create failed\n";
        return 1;
    }
    int count = damiao_handle_find_devices(context);
    std::cout << "device count=" << count << '\n';
    if (count != 1) {
        std::cerr << "inspection requires exactly one device\n";
        damiao_handle_destroy(context);
        return 1;
    }
    device_handle* devices[16]{};
    int list_count = 0;
    damiao_handle_get_devices(context, devices, &list_count);
    if (list_count != 1 || !devices[0]) {
        std::cerr << "device list mismatch\n";
        damiao_handle_destroy(context);
        return 1;
    }
    if (!device_open(devices[0])) {
        std::cerr << "device open failed\n";
        damiao_handle_destroy(context);
        return 1;
    }
    char version[128]{}, serial[128]{};
    device_get_version(devices[0], version, sizeof version);
    device_get_serial_number(devices[0], serial, sizeof serial);
    std::cout << "firmware=" << version << " serial=" << serial << '\n';
    bool got_timing = false;
    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        device_baud_t timing{};
        const bool result = device_channel_get_baudrate(devices[0], 0, &timing);
        std::cout << "query=" << i << " result=" << result << " arbitration=" << timing.can_baudrate
                  << " data=" << timing.canfd_baudrate << " sample=" << timing.can_sp << '/'
                  << timing.canfd_sp << '\n';
        if (result && timing.can_baudrate > 0 && timing.canfd_baudrate > 0) {
            got_timing = true;
            break;
        }
    }
    if (!got_timing)
        std::cerr << "timing query returned no usable timing\n";
    const bool closed = device_close(devices[0]);
    std::cout << "device close=" << closed << '\n';
    damiao_handle_destroy(context);
    std::cout << "context destroyed\n";
    return got_timing && closed ? 0 : 1;
}
