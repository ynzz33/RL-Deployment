// 真实接收/传输封装连接同步 SDK 替身，验证发送与撤出路径。
#include "dm_can_receiver.hpp"
#include <dmcan.h>
#include <iostream>
#include <stdexcept>

struct dmcan_context {};

struct dmcan_device_handle {};

namespace {
dmcan_context context;
dmcan_device_handle devices[2];
bool sent = false, fd = false, brs_value = false;
uint32_t identifier = 0;
unsigned selected_channel = 0, open_count = 0;
bool dual = false;
dev_recv_callback receive_callback = nullptr;
std::array<uint8_t, 8> payload{};

void check(bool value, const char* message) {
    if (!value)
        throw std::runtime_error(message);
}
}

extern "C" {
void dmcan_context_create(dmcan_context** out) {
    *out = &context;
}

void dmcan_context_destroy(dmcan_context*) {
}

int dmcan_find_devices_with_type(dmcan_context*, dmcan_device_type_t type) {
    dual = type == USB2CANFD_DUAL;
    return dual ? 1 : 2;
}

void dmcan_show_all_devices(dmcan_context*) {
    std::cout << "Device index:0 Device Type:0 S/N:CanTest\nDevice index:1 Device Type:0 S/N:WheelTest\n";
}

bool dmcan_device_get(dmcan_context*, dmcan_device_handle** out, int index) {
    if (index < 0 || index > 1)
        return false;
    *out = &devices[index];
    return true;
}

bool dmcan_device_open(dmcan_device_handle*) {
    ++open_count;
    return true;
}

void dmcan_device_hook_recv_callback(dmcan_device_handle*, dev_recv_callback callback) {
    receive_callback = callback;
}

void dmcan_device_hook_err_callback(dmcan_device_handle*, dev_err_callback) {
}

bool dmcan_device_get_channel_baudrate(dmcan_device_handle* device,
                                       uint8_t channel,
                                       dmcan_channel_can_info_t* out) {
    out->channel = channel;
    out->canfd = dual ? channel == 0 : device == &devices[0];
    out->can_baudrate = 1000000;
    out->canfd_baudrate = out->canfd ? 4000000 : 0;
    return true;
}

bool dmcan_device_enable_channel(dmcan_device_handle*, uint8_t) {
    return true;
}

bool dmcan_device_send_can(dmcan_device_handle*,
                           uint8_t channel,
                           uint32_t id,
                           bool canfd,
                           bool ext,
                           bool rtr,
                           bool brs,
                           uint8_t length,
                           uint8_t* bytes) {
    if (channel > unsigned(dual ? 1 : 0) || ext || rtr || length != 8)
        return false;
    selected_channel = channel;
    sent = true;
    fd = canfd;
    brs_value = brs;
    identifier = id;
    for (unsigned i = 0; i < 8; ++i)
        payload[i] = bytes[i];
    return true;
}
}

int main() {
    try {
        direct::DmCanReceiver receiver;
        std::string error;
        using Profile = direct::DmCanReceiver::ChannelProfile;
        check(receiver.discover(error) == 2 &&
                  receiver.start_devices({{0, Profile::Fd1M4M}, {1, Profile::DjiClassicCompatible}}, error),
              "mixed FD hip and classic wheel buses opened through real receiver");
        const std::array<uint8_t, 8> bytes{1, 2, 3, 4, 5, 6, 7, 8};
        check(receiver.send_frame(0, 1, bytes, true, true) && sent && fd && brs_value && identifier == 1 &&
                  payload == bytes,
              "DM tested FD/BRS format reaches SDK unchanged");
        check(receiver.send_frame(1, 0x200, bytes, false, false) && !fd && !brs_value && identifier == 0x200,
              "C620 classic format reaches SDK unchanged");
        sent = false;
        check(!receiver.send_frame(7, 1, bytes, true, true) && !sent, "unknown device index rejected");
        check(!receiver.send_frame(0, 0x800, bytes, false, false) && !sent,
              "out-of-range standard ID rejected");
        check(!receiver.send_frame(0, 1, bytes, false, true) && !sent, "classic frame cannot enable BRS");
#ifdef __linux__
        receiver.close();
        check(receiver.discover(error) == 2 && receiver.index_for_serial("CanTest", error) == 0 &&
                  receiver.index_for_serial("WheelTest", error) == 1,
              "SDK stdout identity capture and parse");
#endif
        receiver.close();
        const auto opened_before = open_count;
        check(receiver.discover(error, direct::DmCanReceiver::DeviceType::Dual) == 1 &&
                  receiver.start_devices({{0, Profile::Fd1M4M, 0}, {0, Profile::DjiClassicCompatible, 1}},
                                         error),
              "one dual converter opens both configured channels");
        check(open_count == opened_before + 1, "dual handle opened once rather than twice");
        check(receiver.send_frame(0, 1, bytes, true, true, 0) && selected_channel == 0 && fd && brs_value,
              "hips use dual channel 0");
        check(receiver.send_frame(0, 0x200, bytes, false, false, 1) && selected_channel == 1 && !fd &&
                  !brs_value,
              "wheels use dual channel 1");
        check(receiver.device_info().size() == 2 && receiver.device_info()[1].channel == 1,
              "metadata records both channels");
        check(!receiver.send_frame(0, 1, bytes, true, true, 2), "unconfigured third channel rejected");
        usb_rx_frame_t raw{};
        raw.head.can_id = 0x201;
        raw.head.dlc = 8;
        raw.head.channel = 84;
        const auto invalid_before = receiver.stats().invalid;
        receive_callback(&devices[0], &raw);
        check(receiver.stats().invalid == invalid_before + 1 && receiver.take_frames().empty(),
              "corrupt SDK channel rejected before queueing");
        raw.head.channel = 1;
        receive_callback(&devices[0], &raw);
        check(receiver.take_frames().size() == 1, "valid dual wheel channel still accepted");
        raw.head.channel = 0;
        raw.head.brs = 1;
        receive_callback(&devices[0], &raw);
        check(receiver.stats().invalid == invalid_before + 2 && receiver.take_frames().empty(),
              "classic BRS corruption is not silently normalized");
        std::cout << "PASS actual transport wrapper to SDK flags, payload and device selection\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
