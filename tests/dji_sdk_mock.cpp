// 仅离线测试链接。没有真实USB访问，不链接libdm_device。
#include <dmcan.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <thread>

struct dmcan_context {};

struct dmcan_device_handle {};

namespace {
dmcan_context context;
dmcan_device_handle device;
dev_recv_callback receive = nullptr;
dev_err_callback error = nullptr;
std::atomic<bool> running{false};
std::thread worker;
unsigned sends = 0;

bool env(const char* key) {
    return std::getenv(key) != nullptr;
}

void check(bool valid) {
    if (!valid) {
        std::cerr << "MOCK protocol violation\n";
        std::abort();
    }
}
}

extern "C" {
void dmcan_context_create(dmcan_context** p) {
    *p = &context;
}

void dmcan_context_destroy(dmcan_context*) {
    running = false;
    if (worker.joinable())
        worker.join();
}

int dmcan_find_devices_with_type(dmcan_context*, dmcan_device_type_t) {
    return 1;
}

void dmcan_show_all_devices(dmcan_context*) {
    std::cout << "MOCK SDK, no hardware\n";
}

bool dmcan_device_get(dmcan_context*, dmcan_device_handle** d, int i) {
    *d = &device;
    return i == 0;
}

bool dmcan_device_open(dmcan_device_handle*) {
    return !env("DJI_MOCK_OPEN_FAIL");
}

bool dmcan_device_get_channel_baudrate(dmcan_device_handle*, uint8_t, dmcan_channel_can_info_t* cfg) {
    cfg->canfd = !env("DJI_MOCK_CLASSIC");
    cfg->can_baudrate = env("DJI_MOCK_RATE_FAIL") ? 500000 : 1000000;
    cfg->canfd_baudrate = cfg->canfd ? 4000000 : 0;
    return true;
}

void dmcan_device_hook_recv_callback(dmcan_device_handle*, dev_recv_callback cb) {
    receive = cb;
}

void dmcan_device_hook_err_callback(dmcan_device_handle*, dev_err_callback cb) {
    error = cb;
}

bool dmcan_device_enable_channel(dmcan_device_handle*, uint8_t) {
    running = true;
    worker = std::thread([] {
        while (running) {
            if (!env("DJI_MOCK_NO_RX")) {
                usb_rx_frame_t f{};
                f.head.can_id = env("DJI_MOCK_ID202") ? 0x202 : 0x201;
                f.head.dlc = 8;
                f.head.time_stamp = 123;
                f.payload[0] = 1;
                f.payload[1] = 2;
                f.payload[2] = 0xff;
                f.payload[3] = 0x9c; // -100 rpm
                f.payload[4] = 0xff;
                f.payload[5] = 0x38; // -200 raw
                f.payload[6] = 30;
                if (receive)
                    receive(&device, &f);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    return true;
}

bool dmcan_device_send_can(dmcan_device_handle*,
                           uint8_t ch,
                           uint32_t id,
                           bool fd,
                           bool ext,
                           bool rtr,
                           bool brs,
                           uint8_t len,
                           uint8_t* p) {
    check(ch == 0 && id == 0x200 && !fd && !ext && !rtr && !brs && len == 8);
    const unsigned slot = env("DJI_MOCK_ID202") ? 1 : 0;
    bool zero = true;
    for (unsigned i = 0; i < 8; ++i) {
        if (p[i])
            zero = false;
        if (i / 2 != slot)
            check(p[i] == 0);
    }
    if (!zero) {
        ++sends;
        if (env("DJI_MOCK_SIGNAL") && sends == 5)
            std::raise(SIGINT);
        if (env("DJI_MOCK_ERROR") && sends == 5 && error)
            error(&device, nullptr);
        if (env("DJI_MOCK_SEND_FAIL") && sends == 5)
            return false;
    }
    return true;
}
}
