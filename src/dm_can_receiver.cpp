#include "dm_can_receiver.hpp"
#include <dmcan.h>
#include <algorithm>
#include <chrono>
#include <map>
#include <mutex>
#include <sstream>

namespace direct {
struct DmCanReceiver::Impl {
    static std::mutex registry_mutex;
    static std::map<dmcan_device_handle*, Impl*> registry;
    dmcan_context* context = nullptr;
    int count = 0;
    std::vector<dmcan_device_handle*> devices;
    std::vector<DmCanDeviceInfo> device_info;
    std::map<dmcan_device_handle*, int> indices;
    mutable std::mutex mutex;
    std::array<DmCanFrame, 4096> queue{};
    std::size_t head = 0, queued = 0;
    DmCanStats counters{};

    static void on_recv(dmcan_device_handle* handle, usb_rx_frame_t* raw) { callback(handle, raw, false); }
    static void on_error(dmcan_device_handle* handle, usb_rx_frame_t* raw) { callback(handle, raw, true); }
    static void callback(dmcan_device_handle* handle, usb_rx_frame_t* raw, bool error) {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> global_lock(registry_mutex);
        auto found = registry.find(handle);
        if (found == registry.end()) return;
        Impl& self = *found->second;
        std::lock_guard<std::mutex> lock(self.mutex);
        if (error) { ++self.counters.errors; return; }
        ++self.counters.callbacks;
        if (!raw) { ++self.counters.invalid; return; }
        static constexpr uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
        const auto length = lengths[raw->head.dlc];
        if ((!raw->head.canfd && (length > 8 || raw->head.brs)) || (raw->head.canfd && raw->head.rtr) ||
            (!raw->head.ext && raw->head.can_id > 0x7ff)) { ++self.counters.invalid; return; }
        if (self.queued >= self.queue.size()) { ++self.counters.queue_drops; return; }
        DmCanFrame frame{};
        frame.device_index = self.indices.at(handle); frame.id = raw->head.can_id;
        frame.channel = raw->head.channel; frame.length = length;
        frame.can_fd = raw->head.canfd; frame.brs = raw->head.brs;
        frame.extended = raw->head.ext; frame.remote = raw->head.rtr;
        frame.error_state_indicator = raw->head.esi; frame.direction_raw = raw->head.dir; frame.ack_raw = raw->head.ack;
        frame.sdk_timestamp_raw = raw->head.time_stamp;
        frame.host_monotonic_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        if (!frame.remote) std::copy(raw->payload, raw->payload + length, frame.data.begin());
        self.queue[(self.head + self.queued) % self.queue.size()] = frame;
        ++self.queued;
    }
};
std::mutex DmCanReceiver::Impl::registry_mutex;
std::map<dmcan_device_handle*, DmCanReceiver::Impl*> DmCanReceiver::Impl::registry;

DmCanReceiver::DmCanReceiver() : impl_(new Impl) {}
DmCanReceiver::~DmCanReceiver() { close(); }
int DmCanReceiver::discover(std::string& error) {
    close();
    dmcan_context_create(&impl_->context);
    if (!impl_->context) { error = "SDK上下文创建失败"; return -1; }
    impl_->count = dmcan_find_devices_with_type(impl_->context, USB2CANFD);
    if (impl_->count < 0) { error = "SDK设备扫描失败"; return -1; }
    return impl_->count;
}
void DmCanReceiver::show_devices() const { if (impl_->context) dmcan_show_all_devices(impl_->context); }
bool DmCanReceiver::start(const std::vector<int>& indices, std::string& error, ChannelProfile profile) {
    if (!impl_->context || indices.empty() || !impl_->devices.empty()) { error = "必须先扫描，且不能重复启动"; return false; }
    for (int index : indices) {
        if (index < 0 || index >= impl_->count || std::count(indices.begin(), indices.end(), index) != 1) { error = "无效或重复设备索引"; return false; }
    }
    for (int index : indices) {
        dmcan_device_handle* device = nullptr;
        if (!dmcan_device_get(impl_->context, &device, index) || !device || !dmcan_device_open(device)) { error = "打开设备索引 " + std::to_string(index) + " 失败"; close(); return false; }
        impl_->devices.push_back(device);
        {
            std::lock_guard<std::mutex> lock(Impl::registry_mutex);
            impl_->indices[device] = index; Impl::registry[device] = impl_.get();
        }
        dmcan_device_hook_recv_callback(device, Impl::on_recv);
        dmcan_device_hook_err_callback(device, Impl::on_error);
        dmcan_channel_can_info_t info{};
        if (!dmcan_device_get_channel_baudrate(device, 0, &info)) { error = "设备 " + std::to_string(index) + " 无法读取波特率，未启用通道"; close(); return false; }
        std::ostringstream out;
        out << "设备 " << index << " CANFD=" << info.canfd << " 仲裁=" << info.can_baudrate << " 数据=" << info.canfd_baudrate << " 采样点=" << info.can_sp << '/' << info.canfd_sp;
        const bool compatible_mode = info.canfd ? info.canfd_baudrate == 4000000
                                                : profile == ChannelProfile::DjiClassicCompatible;
        if (info.can_baudrate != 1000000 || !compatible_mode) {
            error = out.str() + (profile == ChannelProfile::DjiClassicCompatible
                ? "；需要经典 CAN 1M 或 CAN FD 1M/4M" : "；需要 CAN FD 1M/4M");
            close();
            return false;
        }
        if (!dmcan_device_enable_channel(device, 0)) { error = out.str() + "；通道启用失败"; close(); return false; }
        DmCanDeviceInfo confirmed{};
        confirmed.index = index; confirmed.arbitration_bps = info.can_baudrate; confirmed.data_bps = info.canfd_baudrate;
        confirmed.arbitration_sample = info.can_sp; confirmed.data_sample = info.canfd_sp;
        impl_->device_info.push_back(confirmed);
    }
    return true;
}
std::vector<DmCanDeviceInfo> DmCanReceiver::device_info() const { return impl_->device_info; }
std::vector<DmCanFrame> DmCanReceiver::take_frames() {
    std::vector<DmCanFrame> result;
    result.reserve(4096);
    std::lock_guard<std::mutex> lock(impl_->mutex);
    while (impl_->queued > 0) {
        result.push_back(impl_->queue[impl_->head]);
        impl_->head = (impl_->head + 1) % impl_->queue.size();
        --impl_->queued;
    }
    return result;
}
DmCanStats DmCanReceiver::stats() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->counters; }
void DmCanReceiver::close() {
    // SDK v1.1 文档规定销毁 context 会自动关闭已打开设备。
    // 实机发现先 device_close 再 destroy 会重复释放 libusb 资源。
    if (impl_->context) { dmcan_context_destroy(impl_->context); impl_->context = nullptr; }
    {
        std::lock_guard<std::mutex> lock(Impl::registry_mutex);
        for (auto* device : impl_->devices) Impl::registry.erase(device);
        impl_->indices.clear();
    }
    impl_->devices.clear();
    impl_->device_info.clear();
    impl_->count = 0;
}
}
