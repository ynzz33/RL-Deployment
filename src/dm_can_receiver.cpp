// 管理转换器 SDK、接收队列和单次发送。
#include "dm_can_receiver.hpp"
#include <dmcan.h>
#include <algorithm>
#include <chrono>
#include <map>
#include <mutex>
#include <sstream>
#include <cstdio>
#include <iostream>
#ifdef DIRECT_DM_SDK_STREAM_GUARD
#include "io/can/sdk_stream_guard.hpp"
#endif
#ifdef __linux__
#include <unistd.h>
#include "io/can/device_identity.hpp"
#endif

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
    bool open_failed = false;
    DeviceType type = DeviceType::Single;

    static void on_recv(dmcan_device_handle* handle, usb_rx_frame_t* raw) {
        callback(handle, raw, false);
    }

    static void on_error(dmcan_device_handle* handle, usb_rx_frame_t* raw) {
        callback(handle, raw, true);
    }

    static void callback(dmcan_device_handle* handle, usb_rx_frame_t* raw, bool error) {
        // 1. 定位回调所属实例，检查 SDK 错误和原始帧。
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> global_lock(registry_mutex);
        auto found = registry.find(handle);
        if (found == registry.end())
            return;
        Impl& self = *found->second;
        std::lock_guard<std::mutex> lock(self.mutex);
        if (error) {
            ++self.counters.errors;
            return;
        }
        ++self.counters.callbacks;
        if (!raw) {
            ++self.counters.invalid;
            return;
        }
        // 2. 按 DLC 解码长度并校验通道与 CAN 格式。
        static constexpr uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
        const auto length = lengths[raw->head.dlc];
        if (raw->head.channel >= (self.type == DeviceType::Dual ? 2 : 1) ||
            (!raw->head.canfd && (length > 8 || raw->head.brs)) || (raw->head.canfd && raw->head.rtr) ||
            (!raw->head.ext && raw->head.can_id > 0x7ff)) {
#ifdef DIRECT_CAN_DIAGNOSTICS
            if (self.counters.invalid < 8) {
                std::fprintf(
                    stderr,
                    "invalid_sample id=%x ch=%u dlc=%u fd=%u brs=%u ext=%u rtr=%u dir=%u ack=%u raw=",
                    unsigned(raw->head.can_id),
                    unsigned(raw->head.channel),
                    unsigned(raw->head.dlc),
                    unsigned(raw->head.canfd),
                    unsigned(raw->head.brs),
                    unsigned(raw->head.ext),
                    unsigned(raw->head.rtr),
                    unsigned(raw->head.dir),
                    unsigned(raw->head.ack));
                const auto* bytes = reinterpret_cast<const unsigned char*>(raw);
                for (unsigned i = 0; i < 24; ++i)
                    std::fprintf(stderr, "%02x", unsigned(bytes[i]));
                std::fprintf(stderr, "\n");
            }
#endif
            ++self.counters.invalid;
            return;
        }
        // 3. 检查有界队列容量，记录时间与载荷后入队。
        if (self.queued >= self.queue.size()) {
            ++self.counters.queue_drops;
            return;
        }
        DmCanFrame frame{};
        frame.device_index = self.indices.at(handle);
        frame.id = raw->head.can_id;
        frame.channel = raw->head.channel;
        frame.length = length;
        frame.can_fd = raw->head.canfd;
        frame.brs = raw->head.brs;
        frame.extended = raw->head.ext;
        frame.remote = raw->head.rtr;
        frame.error_state_indicator = raw->head.esi;
        frame.direction_raw = raw->head.dir;
        frame.ack_raw = raw->head.ack;
        frame.sdk_timestamp_raw = raw->head.time_stamp;
        frame.host_monotonic_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        if (!frame.remote)
            std::copy(raw->payload, raw->payload + length, frame.data.begin());
        self.queue[(self.head + self.queued) % self.queue.size()] = frame;
        ++self.queued;
    }
};

std::mutex DmCanReceiver::Impl::registry_mutex;
std::map<dmcan_device_handle*, DmCanReceiver::Impl*> DmCanReceiver::Impl::registry;

DmCanReceiver::DmCanReceiver() : impl_(new Impl) {
}

DmCanReceiver::~DmCanReceiver() {
    close();
}

int DmCanReceiver::discover(std::string& error, DeviceType type) {
    close();
    impl_->type = type;
    impl_->open_failed = false;
#ifdef DIRECT_DM_SDK_STREAM_GUARD
    if (!io::claim_sdk_stream_guard(impl_.get(), error))
        return -1;
#endif
    dmcan_context_create(&impl_->context);
    if (!impl_->context) {
        error = "SDK上下文创建失败";
        return -1;
    }
    impl_->count =
        dmcan_find_devices_with_type(impl_->context, type == DeviceType::Single ? USB2CANFD : USB2CANFD_DUAL);
    if (impl_->count < 0) {
        error = "SDK设备扫描失败";
        return -1;
    }
    return impl_->count;
}

void DmCanReceiver::show_devices() const {
    if (impl_->context)
        dmcan_show_all_devices(impl_->context);
}

int DmCanReceiver::index_for_serial(const std::string& serial, std::string& error) const {
// 捕获 SDK 设备列表并精确匹配序列号；匹配不唯一或列表不符时拒绝。
#ifdef __linux__
    if (!impl_->context || !impl_->devices.empty()) {
        error = "Identity lookup must precede device opening";
        return -1;
    }
    FILE* capture = std::tmpfile();
    if (!capture) {
        error = "Cannot capture SDK identity listing";
        return -1;
    }
    std::cout.flush();
    std::fflush(stdout);
    const int saved = dup(STDOUT_FILENO);
    if (saved < 0 || dup2(fileno(capture), STDOUT_FILENO) < 0) {
        if (saved >= 0)
            ::close(saved);
        std::fclose(capture);
        error = "Cannot redirect SDK listing";
        return -1;
    }
    dmcan_show_all_devices(impl_->context);
    std::cout.flush();
    std::fflush(stdout);
    const int restored = dup2(saved, STDOUT_FILENO);
    ::close(saved);
    if (restored < 0) {
        std::fclose(capture);
        error = "Cannot restore SDK listing output";
        return -1;
    }
    std::rewind(capture);
    std::string listing;
    char buffer[1024];
    while (const auto n = std::fread(buffer, 1, sizeof(buffer), capture))
        listing.append(buffer, n);
    std::fclose(capture);
    try {
        const auto identities = parse_sdk_identities(listing);
        if (int(identities.size()) != impl_->count) {
            error = "SDK listing identities do not match discovery count";
            return -1;
        }
        const auto found = identities.find(serial);
        if (found == identities.end()) {
            error = "Requested serial absent from SDK listing: " + serial;
            return -1;
        }
        return found->second;
    } catch (const std::exception& e) {
        error = e.what();
        return -1;
    }
#else
    (void)serial;
    error = "Serial binding requires Linux";
    return -1;
#endif
}

bool DmCanReceiver::send_frame(int index,
                               uint32_t id,
                               const std::array<uint8_t, 8>& data,
                               bool can_fd,
                               bool brs,
                               uint8_t channel) noexcept {
    if (id > 0x7ff || (brs && !can_fd))
        return false;
    const bool configured =
        std::any_of(impl_->device_info.begin(), impl_->device_info.end(), [&](const DmCanDeviceInfo& info) {
            return info.index == index && info.channel == channel;
        });
    if (!configured)
        return false;
    for (auto* device : impl_->devices) {
        const auto found = impl_->indices.find(device);
        if (found != impl_->indices.end() && found->second == index) {
            auto bytes = data;
            return dmcan_device_send_can(device, channel, id, can_fd, false, false, brs, 8, bytes.data());
        }
    }
    return false;
}

bool DmCanReceiver::start(const std::vector<int>& indices, std::string& error, ChannelProfile profile) {
    std::vector<DeviceSelection> devices;
    for (int index : indices)
        devices.push_back({index, profile});
    return start_devices(devices, error);
}

bool DmCanReceiver::start_devices(const std::vector<DeviceSelection>& selections, std::string& error,
                                  bool defer_failure_close) {
    const auto fail_start = [&] {
        if (!defer_failure_close)
            close();
        return false;
    };
    // 1. 核对扫描状态、设备索引和通道选择。
    std::vector<int> indices;
    for (const auto& selection : selections)
        indices.push_back(selection.index);
    if (!impl_->context || indices.empty() || !impl_->devices.empty()) {
        error = "必须先扫描，且不能重复启动";
        return false;
    }
    for (const auto& selection : selections) {
        const int index = selection.index;
        const auto duplicates =
            std::count_if(selections.begin(), selections.end(), [&](const DeviceSelection& other) {
                return other.index == index && other.channel == selection.channel;
            });
        const unsigned channel_count = impl_->type == DeviceType::Dual ? 2 : 1;
        if (index < 0 || index >= impl_->count || selection.channel >= channel_count || duplicates != 1) {
            error = "无效或重复设备/通道";
            return false;
        }
    }
    for (const auto& selection : selections) {
        const int index = selection.index;
        // 2. 打开所选设备，核对通道现有配置并注册接收回调。
        const auto channel = selection.channel;
        const auto profile = selection.profile;
        dmcan_device_handle* device = nullptr;
        for (auto* opened : impl_->devices)
            if (impl_->indices.at(opened) == index)
                device = opened;
        if (!device &&
            (!dmcan_device_get(impl_->context, &device, index) || !device || !dmcan_device_open(device))) {
            impl_->open_failed = true;
            error = "打开设备索引 " + std::to_string(index) + " 失败；SDK异常清理被隔离，退出进程后由OS释放";
            return fail_start();
        }
        if (std::find(impl_->devices.begin(), impl_->devices.end(), device) == impl_->devices.end()) {
            impl_->devices.push_back(device);
            {
                std::lock_guard<std::mutex> lock(Impl::registry_mutex);
                impl_->indices[device] = index;
                Impl::registry[device] = impl_.get();
            }
            dmcan_device_hook_recv_callback(device, Impl::on_recv);
            dmcan_device_hook_err_callback(device, Impl::on_error);
        }
        dmcan_channel_can_info_t info{};
        if (!dmcan_device_get_channel_baudrate(device, channel, &info)) {
            error = "设备 " + std::to_string(index) + " 无法读取波特率，未启用通道";
            return fail_start();
        }
        std::ostringstream out;
        out << "设备 " << index << " 通道=" << unsigned(channel) << " CANFD=" << info.canfd
            << " 仲裁=" << info.can_baudrate << " 数据=" << info.canfd_baudrate << " 采样点=" << info.can_sp
            << '/' << info.canfd_sp;
        const bool compatible_mode =
            info.canfd ? info.canfd_baudrate == 4000000 : profile == ChannelProfile::DjiClassicCompatible;
        if (info.can_baudrate != 1000000 || !compatible_mode) {
            error = out.str() + (profile == ChannelProfile::DjiClassicCompatible
                                     ? "；需要经典 CAN 1M 或 CAN FD 1M/4M"
                                     : "；需要 CAN FD 1M/4M");
            return fail_start();
        }
        if (!dmcan_device_enable_channel(device, channel)) {
            error = out.str() + "；通道启用失败";
            return fail_start();
        }
        DmCanDeviceInfo confirmed{};
        confirmed.index = index;
        confirmed.arbitration_bps = info.can_baudrate;
        confirmed.data_bps = info.canfd_baudrate;
        confirmed.channel = channel;
        confirmed.arbitration_sample = info.can_sp;
        confirmed.data_sample = info.canfd_sp;
        impl_->device_info.push_back(confirmed);
    }
    return true;
}

std::vector<DmCanDeviceInfo> DmCanReceiver::device_info() const {
    return impl_->device_info;
}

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

DmCanStats DmCanReceiver::stats() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto result = impl_->counters;
#ifdef DIRECT_DM_SDK_STREAM_GUARD
    const auto stream = io::sdk_stream_stats();
    result.errors += stream.errors;
    result.usb_fragmented_blocks = stream.fragmented_blocks;
    result.usb_pending_bytes = stream.pending_bytes;
#endif
    return result;
}

void DmCanReceiver::retire_disconnected() {
    // SDK v1.1 会在 destroy 内再次取消已失效的 libusb transfer，触发 SIGABRT。
    // 本进程不得再打开设备；由 OS 在退出时回收失效上下文。
    impl_->context = nullptr;
    close();
}

void DmCanReceiver::close() {
    // SDK v1.1 文档规定销毁 context 会自动关闭已打开设备。
    // 实机发现先 device_close 再 destroy 会重复释放 libusb 资源。
    if (impl_->context) {
        // 该设备上的 v1.1 曾在发现但未打开时销毁崩溃；启动失败即退出，保留上下文至进程结束。
        if (!impl_->devices.empty() && !impl_->open_failed)
            dmcan_context_destroy(impl_->context);
        impl_->context = nullptr;
    }
    {
        std::lock_guard<std::mutex> lock(Impl::registry_mutex);
        for (auto* device : impl_->devices)
            Impl::registry.erase(device);
        impl_->indices.clear();
    }
    impl_->devices.clear();
    impl_->device_info.clear();
    impl_->count = 0;
#ifdef DIRECT_DM_SDK_STREAM_GUARD
    io::release_sdk_stream_guard(impl_.get());
#endif
}
}
