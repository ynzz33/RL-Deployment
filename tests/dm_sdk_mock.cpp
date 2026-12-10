// 模拟 SDK：仅供离线测试，绝不连接真实 USB/CAN。
#include <dmcan.h>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>

struct dmcan_context {};

struct dmcan_device_handle {};

static dmcan_context context;
static dmcan_device_handle devices[2];
static dev_recv_callback recv_callback = nullptr;
static int mock_count = 1;

extern "C" {
bool dmcan_device_send_can(
    dmcan_device_handle*, uint8_t, uint32_t, bool, bool, bool, bool, uint8_t, uint8_t*) {
    return false;
}

void dmcan_context_create(dmcan_context** ctx) {
    *ctx = &context;
}

void dmcan_context_destroy(dmcan_context*) {
}

int dmcan_find_devices_with_type(dmcan_context*, dmcan_device_type_t) {
    mock_count = std::getenv("DM_MOCK_TWO") ? 2 : 1;
    return mock_count;
}

void dmcan_show_all_devices(dmcan_context*) {
    std::cout << "mock device 0\n";
}

bool dmcan_device_get(dmcan_context*, dmcan_device_handle** d, int index) {
    if (index < 0 || index >= mock_count)
        return false;
    *d = &devices[index];
    return true;
}

bool dmcan_device_open(dmcan_device_handle*) {
    return true;
}

void dmcan_device_hook_recv_callback(dmcan_device_handle*, dev_recv_callback cb) {
    recv_callback = cb;
}

void dmcan_device_hook_err_callback(dmcan_device_handle*, dev_err_callback) {
}

bool dmcan_device_get_channel_baudrate(dmcan_device_handle*, uint8_t ch, dmcan_channel_can_info_t* info) {
    info->channel = ch;
    info->canfd = true;
    info->can_baudrate = 1000000;
    info->canfd_baudrate = std::getenv("DM_MOCK_MISMATCH") ? 5000000 : 4000000;
    info->can_sp = 0.75f;
    info->canfd_sp = 0.8f;
    return true;
}

bool dmcan_device_enable_channel(dmcan_device_handle* d, uint8_t) {
    std::cout << "MOCK_CHANNEL_ENABLED\n";
    int index = d == &devices[0] ? 0 : 1;
    std::thread([d, index] {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        usb_rx_frame_t frame{};
        frame.head.canfd = 1;
        frame.head.brs = 1;
        frame.head.can_id = 0x123 + index;
        frame.head.dlc = 9;
        for (unsigned i = 0; i < 12; ++i)
            frame.payload[i] = static_cast<uint8_t>(i);
        if (std::getenv("DM_MOCK_MOTOR")) {
            frame.head.can_id = 0x11;
            frame.head.dlc = 8;
            std::memset(frame.payload, 0, sizeof frame.payload);
            frame.payload[0] = 0x11;
        }
        const bool motor_test = std::getenv("DM_MOCK_MOTOR") != nullptr;
        for (int i = 0; i < (motor_test ? 25 : 1); ++i) {
            recv_callback(d, &frame);
            std::this_thread::sleep_for(std::chrono::milliseconds(motor_test ? 50 : 100));
        }
        if (index == mock_count - 1)
            std::raise(SIGINT);
    }).detach();
    return true;
}

int dmcan_utils_get_len_from_dlc(int dlc) {
    static const int lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    return dlc >= 0 && dlc < 16 ? lengths[dlc] : -1;
}
}
