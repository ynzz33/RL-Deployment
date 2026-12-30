// 使用真实设备管理、输入与输出代码，外部 SDK、USB 身份及串口由替身提供，不打开实机。
#include "io/live_devices.hpp"
#include "io/can/usb_identity.hpp"
#include "runtime/motor_frame_kind.hpp"
#include "serial.hpp"
#ifdef DIRECT_NATIVE_SOCKETCAN
#include "io/can/socketcan_bus.hpp"
#include "diagnostics/can_reject_log.hpp"
#include "io/serial/serial_recovery.hpp"
#include "runtime/feedback_deadlines.hpp"
#ifdef DIRECT_TEST_CAN_CLOCK
namespace direct::control { extern std::atomic<int64_t> test_wall_shift_ns; }
#endif
#include <deque>
#else
#include <dmcan.h>
#endif
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>
#include <unistd.h>
#ifdef DIRECT_DEVICE_OWNER_HOST_TEST
#include <process.h>
#include <map>
#include <set>
#endif
using namespace direct;
using namespace direct::control;

struct dmcan_context {};

struct dmcan_device_handle {};

namespace mock {
struct Sent {
    MotorFrame frame;
    unsigned channel;
    bool fd, brs, after_stop;
};

#ifdef DIRECT_NATIVE_SOCKETCAN
std::array<std::deque<CanFrame>, 2> incoming;
std::atomic<bool> bus_off{false};
std::atomic<bool> replace_link{false};
std::atomic<bool> block_link_probe{false};
std::atomic<bool> link_probe_waiting{false};
#else
dmcan_context context;
dmcan_device_handle device;
dev_recv_callback callback = nullptr;
dev_err_callback error_callback = nullptr;
#endif
std::atomic<unsigned> sdk_errors{0};
std::mutex mutex;
std::array<std::vector<uint8_t>, 2> serial;
std::vector<Sent> sent;
std::atomic<unsigned> address{1};
unsigned destroys = 0;
bool detach_during_start = false;
std::atomic<bool> serial_failure{false};
std::atomic<bool> fail_serial_open{false};
std::atomic<bool> block_imu_open{false}, imu_open_waiting{false};
std::atomic<bool> slow_remote_open{false}, remote_open_waiting{false};
std::atomic<bool> imu_only_failure{false}, remote_only_failure{false};
std::function<void()> after_next_send;
bool fail_next = false, stop_next = false;
unsigned opens = 0, enabled = 0, tick = 0;
unsigned delay_next_ms = 0;
int device_count = 1;
std::atomic<bool>* stop = nullptr;
std::string name;
std::array<std::string, 2> paths;

void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}

int64_t now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void bytes(unsigned port, const std::vector<uint8_t>& value) {
    std::lock_guard<std::mutex> l(mutex);
    serial[port].insert(serial[port].end(), value.begin(), value.end());
}

uint16_t crc(const uint8_t* p, std::size_t n, uint16_t value = 0) {
    while (n--) {
        value ^= uint16_t(*p++) << 8;
        for (unsigned b = 0; b < 8; ++b)
            value = uint16_t(value & 0x8000 ? (value << 1) ^ 0x1021 : value << 1);
    }
    return value;
}

std::vector<uint8_t> imu_packet() {
    std::vector<uint8_t> p(82);
    p[0] = 0x5a;
    p[1] = 0xa5;
    p[2] = 76;
    p[6] = 0x91;
    const uint32_t sensor = ++tick;
    std::memcpy(p.data() + 14, &sensor, 4);
    float one = 1;
    std::memcpy(p.data() + 26, &one, 4);
    std::memcpy(p.data() + 66, &one, 4);
    const auto sum = crc(p.data() + 6, 76, crc(p.data(), 4));
    p[4] = uint8_t(sum);
    p[5] = uint8_t(sum >> 8);
    return p;
}

void imu() {
    bytes(0, imu_packet());
}

void remote(bool engaged, uint8_t right_switch = 3, bool rl = false) {
    std::vector<uint8_t> p(54);
    for (unsigned f = 0; f < 3; ++f) {
        auto* b = p.data() + f * 18;
        uint64_t channels = 0;
        for (unsigned c = 0; c < 4; ++c)
            channels |= uint64_t(1024) << (c * 11);
        for (unsigned j = 0; j < 6; ++j)
            b[j] = uint8_t(channels >> (j * 8));
        b[5] |= uint8_t((rl ? 1 : engaged ? 3 : 2) << 6 | right_switch << 4);
        b[17] = 4;
    }
    bytes(1, p);
}

void motor(unsigned logical, unsigned state = 1, bool wrong_format = false, bool local_tx = false) {
#ifdef DIRECT_NATIVE_SOCKETCAN
    CanFrame frame{};
    frame.id = logical < 4 ? ChassisCalibration::hip_feedback_id[logical]
                           : ChassisCalibration::wheel_feedback_id[logical - 4];
    frame.can_fd = frame.brs = (logical < 4) ^ wrong_format;
    frame.local_echo = local_tx;
    frame.length = 8;
    auto& payload = frame.data;
#else
    usb_rx_frame_t raw{};
    raw.head.channel = logical < 4 ? 0 : 1;
    raw.head.dir = local_tx;
    raw.head.can_id = logical < 4 ? ChassisCalibration::hip_feedback_id[logical]
                                  : ChassisCalibration::wheel_feedback_id[logical - 4];
    raw.head.dlc = 8;
    raw.head.canfd = (logical < 4) ^ wrong_format;
    raw.head.brs = raw.head.canfd;
    auto& payload = raw.payload;
#endif
    if (logical < 4) {
        payload[0] = uint8_t(state << 4 | ChassisCalibration::hip_control_id[logical]);
        payload[1] = 0x7f;
        payload[2] = 0xff;
        payload[3] = 0x7f;
        payload[4] = 0xf7;
        payload[5] = 0xff;
        payload[6] = 25;
        payload[7] = 25;
    } else {
        payload[0] = 0x10;
        payload[6] = 25;
    }
#ifdef DIRECT_NATIVE_SOCKETCAN
    frame.kernel_timestamp_valid = true;
    // 模拟一帧到达的先后顺序，避免 Windows 微秒级实时时钟把请求前后两帧量化到同一时刻。
    const auto arrival = now() + 20000;
    while (now() < arrival)
        std::this_thread::yield();
    frame.kernel_realtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
#ifdef DIRECT_TEST_CAN_CLOCK
    frame.kernel_realtime_ns += test_wall_shift_ns.load();
#endif
    std::lock_guard<std::mutex> lock(mutex);
    incoming[logical < 4 ? 0 : 1].push_back(frame);
#else
    callback(&device, &raw);
#endif
}

void all(bool engaged = true, int omit = -1) {
    if (omit != 0)
        imu();
    if (omit != 1)
        remote(engaged);
    if (omit != 2)
        for (unsigned i = 0; i < 4; ++i)
            motor(i);
    if (omit != 3)
        for (unsigned i = 4; i < 6; ++i)
            motor(i);
}

template <class Predicate> ControlInput wait(LiveDevices& devices, Predicate predicate,
                                            unsigned line = __builtin_LINE()) {
    const auto limit = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
    ControlInput input;
    do {
        devices.read(now(), input);
        if (predicate(input))
            return input;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < limit);
    const auto d = devices.diagnostics();
    throw std::runtime_error("Timed out waiting for mock I/O worker at " + std::to_string(line) +
                             " frames=" + std::to_string(devices.received_motor_frames()) +
                             " invalid=" + std::to_string(d.can_invalid) +
                             " fault=" + std::to_string(unsigned(d.last_fault)));
}

MotorFrame enable(unsigned i = 0) {
    MotorFrame frame;
    frame.id = ChassisCalibration::hip_control_id[i];
    frame.data.fill(255);
    frame.data[7] = 252;
    return frame;
}

TorqueCommand torque() {
    TorqueCommand command;
    command.valid = true;
    command.hips.fill(0.1f);
    command.wheels.fill(0.1f);
    return command;
}

struct Fixture {
    std::atomic<bool> stopping{false};
    LiveDeviceConfig config;
    std::unique_ptr<LiveDevices> devices;

    explicit Fixture(bool recovering = false, bool paced = false,
                     decltype(LiveDeviceConfig::serial_timeout_probe) probe = nullptr,
                     CanRejectQueue* rejects = nullptr, int64_t switch_hold_ns = 0) {
        config.can_rejects = rejects;
        config.serial_timeout_probe = probe;
        config.paced_trial = paced;
#ifdef DIRECT_NATIVE_SOCKETCAN
        config.hip_dev_id = 1; // 验证反向枚举与显式物理映射。
        incoming = {};
        bus_off = false;
        replace_link = false;
        block_link_probe = false;
        link_probe_waiting = false;
#else
        callback = nullptr;
        error_callback = nullptr;
#endif
        sdk_errors = 0;
        sent.clear();
        opens = 0;
        destroys = 0;
        enabled = 0;
        device_count = 1;
        address = 1;
        serial_failure = false;
        fail_serial_open = false;
        imu_only_failure = false;
        remote_only_failure = false;
        after_next_send = {};
        fail_next = false;
        stop_next = false;
        delay_next_ms = 0;
        stop = &stopping;
        name = "DualLiveTest" + std::to_string(getpid());
        config.can_serial = name;
        for (unsigned i = 0; i < 2; ++i) {
            paths[i] = (std::filesystem::temp_directory_path() / (name + (i == 0 ? "imu" : "rc"))).string();
            std::ofstream f(paths[i]);
        }
        config.imu_device = paths[0];
        config.rc_device = paths[1];
        config.rc_verified = true;
        config.recovering_usb = recovering;
        config.normal_pose_confirmed = true;
        // 默认按单帧注入。整环重建测试显式使用正式的开关防抖时间。
        ChassisConfig chassis;
        chassis.rc_switch_hold_ns = switch_hold_ns;
        devices = std::make_unique<LiveDevices>(config, chassis, &stopping);
    }

    ~Fixture() {
        devices.reset();
        for (const auto& p : paths)
            std::filesystem::remove(p);
    }

    ControlInput fresh() {
        imu();
        remote(false);
        wait(*devices, [](const ControlInput& i) {
            return i.feedback.imu_valid && i.feedback.remote_valid;
        });
        const auto before = now();
        all(true);
        return wait(*devices, [&](const ControlInput& i) {
            return i.feedback.remote_received_ns >= before && i.request.operator_enabled &&
                   i.feedback.motors_valid;
        });
    }
};
}

namespace direct {
Serial::~Serial() {
    close();
}

void Serial::close() {
    fd_ = -1;
}

bool Serial::open(const std::string& path, unsigned baud, bool parity, std::string&) {
    if (mock::fail_serial_open.load()) {
        fd_ = -1;
        errno = EIO;
        return false;
    }
    fd_ = path == mock::paths[0] ? 0 : 1;
    if (fd_ == 1 && mock::slow_remote_open.exchange(false)) {
        mock::remote_open_waiting = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(220));
        mock::remote_open_waiting = false;
    }
    if (fd_ == 0 && mock::block_imu_open.load()) {
        mock::imu_open_waiting = true;
        const auto limit = mock::now() + 2000000000LL;
        while (mock::block_imu_open.load() && mock::now() < limit)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        mock::imu_open_waiting = false;
    }
    mock::check(baud == (fd_ == 0 ? 921600u : 100000u) && parity == (fd_ == 1), "serial contracts changed");
    std::lock_guard<std::mutex> l(mock::mutex);
    mock::serial[unsigned(fd_)].clear();
    return true;
}

long Serial::read(uint8_t* data, std::size_t capacity, int, std::string&) {
    if (mock::serial_failure.load() || (fd_ == 0 && mock::imu_only_failure.load()) ||
        (fd_ == 1 && mock::remote_only_failure.load()))
        return -1;
    std::lock_guard<std::mutex> l(mock::mutex);
    auto& q = mock::serial[unsigned(fd_)];
    auto size = std::min(capacity, q.size());
    std::copy_n(q.begin(), size, data);
    q.erase(q.begin(), q.begin() + size);
    return long(size);
}
}

namespace direct::control {
std::string dual_can_usb_address(const std::string& serial) {
    mock::check(serial == mock::name, "wrong USB serial");
    if (!mock::address.load())
        throw std::runtime_error("USB converter absent");
    return "1:" + std::to_string(mock::address.load());
}
}
#ifdef DIRECT_DEVICE_OWNER_HOST_TEST
// 运行真实 I/O 工作线程；文件锁、外部 CAN 接收器和串口使用替身，控制逻辑保持原样。
namespace host_owner {
std::map<int, std::pair<std::string, bool>> descriptors;
std::set<std::string> locks;
int next_descriptor = 20;
#ifndef DIRECT_NATIVE_SOCKETCAN
std::mutex frames_mutex;
std::vector<DmCanFrame> frames;

void receive(dmcan_device_handle*, usb_rx_frame_t* raw) {
    DmCanFrame frame;
    frame.device_index = 0;
    frame.channel = raw->head.channel;
    frame.id = raw->head.can_id;
    frame.can_fd = raw->head.canfd;
    frame.brs = raw->head.brs;
    frame.direction_raw = raw->head.dir;
    frame.length = 8;
    frame.host_monotonic_ns = mock::now();
    std::copy_n(raw->payload, 8, frame.data.begin());
    std::lock_guard<std::mutex> lock(frames_mutex);
    frames.push_back(frame);
}
#endif
}

extern "C" int getpid() {
    return _getpid();
}

extern "C" int open(const char* path, int, ...) {
    const int fd = ++host_owner::next_descriptor;
    host_owner::descriptors[fd] = {path, false};
    return fd;
}

extern "C" int flock(int fd, int) {
    auto& entry = host_owner::descriptors.at(fd);
    if (!host_owner::locks.insert(entry.first).second) {
        errno = EAGAIN;
        return -1;
    }
    entry.second = true;
    return 0;
}

extern "C" int close(int fd) {
    auto found = host_owner::descriptors.find(fd);
    if (found != host_owner::descriptors.end()) {
        if (found->second.second)
            host_owner::locks.erase(found->second.first);
        host_owner::descriptors.erase(found);
    }
    return 0;
}

#ifndef DIRECT_NATIVE_SOCKETCAN
namespace direct {
struct DmCanReceiver::Impl {
    bool closed = false;
};

DmCanReceiver::DmCanReceiver() : impl_(std::make_unique<Impl>()) {
}

DmCanReceiver::~DmCanReceiver() {
    close();
}

void DmCanReceiver::close() {
    if (!impl_->closed)
        ++mock::destroys;
    impl_->closed = true;
}

void DmCanReceiver::retire_disconnected() {
    impl_->closed = true;
}

int DmCanReceiver::discover(std::string&, DeviceType type) {
    mock::check(type == DeviceType::Dual, "host owner did not request dual device");
    return mock::device_count;
}

int DmCanReceiver::index_for_serial(const std::string& serial, std::string&) const {
    mock::check(serial == mock::name, "host owner USB role changed");
    return 0;
}

bool DmCanReceiver::start_devices(const std::vector<DeviceSelection>& devices, std::string&, bool defer_close) {
    mock::check(defer_close, "D11: SDK cleanup must wait for USB identity check");
    if (mock::detach_during_start) {
        mock::address = 0;
        return false;
    }
    mock::check(devices.size() == 2 && devices[0].channel == 0 && devices[1].channel == 1 &&
                    devices[0].profile == ChannelProfile::Fd1M4M &&
                    devices[1].profile == ChannelProfile::DjiClassicCompatible,
                "host owner bus profiles changed");
    ++mock::opens;
    mock::enabled = 3;
    mock::callback = host_owner::receive;
    std::lock_guard<std::mutex> lock(host_owner::frames_mutex);
    host_owner::frames.clear();
    return true;
}

std::vector<DmCanFrame> DmCanReceiver::take_frames() {
    std::lock_guard<std::mutex> lock(host_owner::frames_mutex);
    std::vector<DmCanFrame> result;
    result.swap(host_owner::frames);
    return result;
}

DmCanStats DmCanReceiver::stats() const {
    DmCanStats stats{};
    stats.errors = mock::sdk_errors.load();
    return stats;
}

bool DmCanReceiver::send_frame(
    int index, uint32_t id, const std::array<uint8_t, 8>& data, bool fd, bool brs, uint8_t channel) noexcept {
    if (index != 0)
        return false;
    auto copy = data;
    return dmcan_device_send_can(&mock::device, channel, id, fd, false, false, brs, 8, copy.data());
}
}
#endif
#endif
#ifndef DIRECT_NATIVE_SOCKETCAN
extern "C" {
void dmcan_context_create(dmcan_context** p) {
    *p = &mock::context;
}

void dmcan_context_destroy(dmcan_context*) {
    ++mock::destroys;
}

int dmcan_find_devices_with_type(dmcan_context*, dmcan_device_type_t type) {
    mock::check(type == USB2CANFD_DUAL, "not dual discovery");
    return mock::device_count;
}

void dmcan_show_all_devices(dmcan_context*) {
    std::cout << "Device index:0 Device Type:1 S/N:" << mock::name << '\n';
}

bool dmcan_device_get(dmcan_context*, dmcan_device_handle** p, int index) {
    *p = &mock::device;
    return index == 0;
}

bool dmcan_device_open(dmcan_device_handle*) {
    ++mock::opens;
    return true;
}

void dmcan_device_hook_recv_callback(dmcan_device_handle*, dev_recv_callback callback) {
    mock::callback = callback;
}

void dmcan_device_hook_err_callback(dmcan_device_handle*, dev_err_callback callback) {
    mock::error_callback = callback;
}

bool dmcan_device_get_channel_baudrate(dmcan_device_handle*, uint8_t channel, dmcan_channel_can_info_t* p) {
    if (mock::detach_during_start) {
        mock::address = 0;
        return false;
    }
    p->channel = channel;
    p->canfd = true;
    p->can_baudrate = 1000000;
    p->canfd_baudrate = 4000000;
    return true;
}

bool dmcan_device_enable_channel(dmcan_device_handle*, uint8_t channel) {
    mock::enabled |= 1u << channel;
    return true;
}

#endif
bool dmcan_device_send_can(dmcan_device_handle*,
                           uint8_t channel,
                           uint32_t id,
                           bool fd,
                           bool ext,
                           bool rtr,
                           bool brs,
                           uint8_t size,
                           uint8_t* data) {
    if (size != 8 || ext || rtr)
        return false;
    MotorFrame f;
    f.bus = channel == 0 ? BusRole::Hips : BusRole::Wheels;
    f.id = id;
    std::copy_n(data, 8, f.data.begin());
    mock::sent.push_back({f, channel, fd, brs, mock::stop->load()});
    if (mock::after_next_send)
        std::exchange(mock::after_next_send, {})();
    if (mock::stop_next) {
        mock::stop_next = false;
        *mock::stop = true;
    }
    if (mock::delay_next_ms) {
        const auto delay = mock::delay_next_ms;
        mock::delay_next_ms = 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    }
    const bool result = !mock::fail_next;
    mock::fail_next = false;
    return result;
}
#ifndef DIRECT_NATIVE_SOCKETCAN
}
#else
#include "socketcan_mock.inc"
#endif

namespace {
using namespace mock;

void routing_and_enable() {
    Fixture f;
    check(opens == 1 && enabled == 3, "dual device must open once and activate both channels");
    f.fresh();
    bool locked = false;
    try {
        LiveDevices second(f.config);
    } catch (...) {
        locked = true;
    }
    check(locked && opens == 1, "same serial must have one owner");
    for (unsigned i = 0; i < 4; ++i)
        motor(i);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    TickResult arm;
    arm.enable_requested = true;
    MotorOutput output;
    const auto enabled_record = output.apply(arm, *f.devices, &f.stopping);
    check(enabled_record.enable_accepted == 4, "four enables must route to FD");
    auto old = wait(*f.devices, [](const ControlInput&) {
        return true;
    });
    check(!old.feedback.hips_enabled, "pre-request callbacks confirmed enable");
    const auto before_echo = f.devices->received_motor_frames();
    for (unsigned i = 0; i < 4; ++i)
        motor(i, 1, false, true);
    const auto marker = now();
    motor(4);
    auto echoed = wait(*f.devices, [&](const ControlInput& i) {
        return i.feedback.motor_received_ns[4] >= marker;
    });
    check(!echoed.feedback.hips_enabled && f.devices->received_motor_frames() == before_echo + 1,
          "local TX echo confirmed enable or became feedback");
    check(!f.devices->send(MotorOutput::encode(torque())[0]), "output allowed before enable feedback");
    check(f.devices->last_send_detail().available && !f.devices->last_send_detail().driver_attempted &&
              f.devices->last_send_detail().reason == SendReason::InputRejected,
          "guard rejection must not claim a driver submission");
    for (unsigned i = 0; i < 4; ++i)
        motor(i, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    auto disabled = wait(*f.devices, [](const ControlInput&) {
        return true;
    });
    check(!disabled.feedback.hips_enabled, "disabled state confirmed enable");
    for (unsigned i = 0; i < 4; ++i)
        motor(i, 1);
    wait(*f.devices, [](const ControlInput& i) {
        return i.feedback.hips_enabled;
    });
    TickResult run;
    run.dispatch = true;
    run.permit = true;
    run.candidate = torque();
    auto record = output.apply(run, *f.devices, &f.stopping);
    check(record.accepted[4], "logical wheel feedback failed after channel mapping");
    for (const auto& s : sent)
        check(s.fd == (s.channel == 0) && s.brs == (s.channel == 0), "role-specific CAN frame format wrong");
    check(sent.back().channel == 1 && sent.back().frame.id == 0x200, "wheel output used wrong channel");
    check(record.submission_count == 5 && record.submissions[4].detail.driver_attempted &&
              record.submissions[4].detail.reason == SendReason::Accepted,
          "accepted wheel submit lost driver-call provenance");
}

void repeated_enable_reseeds_feedback() {
    Fixture f;
    f.fresh();
    TickResult arm;
    arm.enable_requested = true;
    MotorOutput output;
    check(output.apply(arm, *f.devices, &f.stopping).enable_accepted == 4, "first enable batch");
    for (unsigned i = 0; i < 4; ++i)
        motor(i);
    const auto initial = wait(*f.devices, [](const ControlInput& input) {
        return input.feedback.hips_enabled && input.feedback.motors_valid;
    });
    // 模拟实车只有髋反馈中断，DJI 轮反馈持续主动回传。
    while (now() - initial.feedback.now_ns <= 205000000) {
        const auto wheels_at = now();
        motor(4);
        motor(5);
        wait(*f.devices, [&](const ControlInput& input) {
            return input.feedback.motor_received_ns[4] >= wheels_at &&
                   input.feedback.motor_received_ns[5] >= wheels_at;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto refreshed = now();
    all(true, 2);
    wait(*f.devices, [&](const ControlInput& input) {
        return input.feedback.imu_received_ns >= refreshed && input.feedback.remote_received_ns >= refreshed &&
               input.feedback.motor_received_ns[4] >= refreshed && input.feedback.motor_received_ns[5] >= refreshed;
    });
    check(output.apply(arm, *f.devices, &f.stopping).enable_accepted == 4, "second enable batch");
    for (unsigned i = 0; i < 4; ++i)
        motor(i);
    const auto renewed = wait(*f.devices, [&](const ControlInput& input) {
        return input.feedback.hips_enabled &&
               std::all_of(input.feedback.motor_received_ns.begin(),
                           input.feedback.motor_received_ns.begin() + 4,
                           [&](int64_t received) {
                               return received - initial.feedback.motor_received_ns[0] > 200000000;
                           });
    });
    check(renewed.feedback.motors_valid, "repeated enable must establish valid post-request hip feedback");
}

void deadlines() {
    for (int source = 0; source < 4; ++source) {
        Fixture f;
        const auto previous = f.fresh().feedback.motor_received_ns;
        std::this_thread::sleep_for(std::chrono::milliseconds(105));
        const auto refreshed_at = now();
        all(true, source);
        auto input = wait(*f.devices, [&](const ControlInput& i) {
            const auto& frame = i.feedback;
            if (source != 0 && (!frame.imu_valid || frame.imu_received_ns < refreshed_at))
                return false;
            if (source != 1 && (!frame.remote_valid || frame.remote_received_ns < refreshed_at))
                return false;
            // CAN 时间戳转换采用保守上界。非缺失轴必须收到比上轮新的、未超时的帧。
            for (unsigned n = 0; n < 6; ++n) {
                if (source == (n < 4 ? 2 : 3))
                    continue;
                const auto stamp = frame.motor_received_ns[n];
                if (stamp <= previous[n] || !source_fresh(frame.now_ns, stamp, ChassisConfig::feedback_timeout_ns))
                    return false;
            }
            return true;
        });
        check(!f.devices->send(MotorOutput::encode(torque())[0]), "stale input reached SDK");
        const Status expected[] = {
            Status::ImuTimeout, Status::RemoteTimeout, Status::DmTimeout, Status::DjiTimeout};
        if (f.devices->failure_status() != expected[source])
            std::cerr << "timeout source=" << source << " actual=" << int(f.devices->failure_status())
                      << " expected=" << int(expected[source]) << " imu_valid=" << input.feedback.imu_valid
                      << " rc_valid=" << input.feedback.remote_valid
                      << " transport=" << input.feedback.transport_fault
                      << " imu_link=" << int(f.devices->diagnostics().imu_state)
                      << " rc_link=" << int(f.devices->diagnostics().remote_state)
                      << " rc_gen=" << f.devices->diagnostics().remote_generation
                      << " rc_age_ms=" << (now() - input.feedback.remote_received_ns) / 1000000 << '\n';
        check(f.devices->failure_status() == expected[source], "wrong final-send timeout reason");
    }
}

void fault_and_stop() {
    {
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult run;
        run.dispatch = true;
        run.permit = true;
        run.candidate = torque();
        fail_next = true;
        auto result = output.apply(run, *f.devices, &f.stopping);
        check(result.fault_latched && !result.attempted[1] && result.disable_attempts == 4,
              "send failure did not abort/withdraw");
        all(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        auto input = wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.transport_fault;
        });
        (void)input;
        check(!f.devices->send(MotorOutput::encode(torque())[0]), "send fault recovered automatically");
        TickResult safe{};
        safe.disable_requested = true;
        fail_next = true;
        const auto incomplete = output.apply(safe, *f.devices);
        check(incomplete.zero_accepted == 4 && incomplete.fault_latched && f.devices->failed(),
              "failed withdrawal must remain inhibited");
        f.devices->read(now(), input);
        const auto retry = output.apply(safe, *f.devices);
        check(retry.zero_accepted == 5 && retry.disable_accepted == 4 && !retry.fault_latched &&
                  !f.devices->failed(), "verified withdrawal did not release the transport barrier");
    }
    {
        Fixture f;
        f.fresh();
        f.stopping = true;
        const auto before = sent.size();
        check(!f.devices->send(enable()) && !f.devices->send(MotorOutput::encode(torque())[0]) &&
                  sent.size() == before,
              "stop reached SDK");
        auto disable = enable();
        disable.data[7] = 253;
        check(f.devices->send(disable), "stop blocked withdrawal");
    }
    {
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult run;
        run.dispatch = true;
        run.permit = true;
        run.candidate = torque();
        stop_next = true;
        const auto result = output.apply(run, *f.devices, &f.stopping);
        check(result.interrupted && !result.attempted[1], "mid-batch stop did not abort");
        for (const auto& s : sent)
            check(!s.after_stop || withdrawal_frame(s.frame), "non-withdrawal after stop");
    }
    {
        Fixture f;
        f.fresh();
        motor(0, 1, true);
        wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.transport_fault;
        });
        all(true);
        check(f.devices->failed() && !f.devices->send(enable()), "wrong CAN format recovered automatically");
#ifdef DIRECT_NATIVE_SOCKETCAN
        const auto diag = f.devices->diagnostics();
        check(diag.can_invalid_format == 1 && !diag.can_timestamp_missing && !diag.can_timestamp_invalid &&
              diag.can_last_invalid_role == 0, "hip format error classified as a time fault");
#endif
    }
    for (unsigned changed : {2u, 0u}) {
        Fixture f;
        f.fresh();
        address = changed;
        wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.transport_fault;
        });
        address = 1;
        all(true);
        check(f.devices->failed() && !f.devices->send(enable()), "USB reconnection auto-resumed");
        ControlInput input{};
        check(f.devices->usb_session_lost() && !f.devices->read(now() + 2500000000LL, input) && opens == 1,
              "D11: same-process rediscovery of disconnected adapter");
        TickResult safe{};
        safe.disable_requested = true;
        const auto record = MotorOutput{}.apply(safe, *f.devices);
        check(record.zero_attempts == 5 && record.disable_attempts == 4 && !record.zero_accepted &&
                  !record.disable_accepted && !f.devices->last_send_detail().driver_attempted &&
                  !f.devices->confirm_withdrawal(), "D11: stale handle reported a successful withdrawal");
        f.devices.reset();
#ifdef DIRECT_NATIVE_SOCKETCAN
        check(!LiveDevices::requires_process_exit() && destroys == 0, "native path invoked SDK cleanup");
#else
        check(destroys == 0 && LiveDevices::requires_process_exit(), "D11: destroyed stale SDK context");
#endif
    }
    {
        Fixture f;
        f.stopping = true;
        address = 0;
        f.devices.reset();
        check(destroys == 0, "D11: simultaneous stop and detach called destroy");
    }
    {
        Fixture f;
        f.devices.reset();
#ifdef DIRECT_NATIVE_SOCKETCAN
        check(destroys == 0, "native shutdown used SDK");
#else
        check(destroys == 1, "healthy teardown must still release SDK once");
#endif
        const auto previous_destroys = destroys;
        detach_during_start = true;
        bool rejected = false;
        try {
            LiveDevices lost_during_open(f.config);
        } catch (const std::runtime_error&) {
            rejected = true;
        }
        detach_during_start = false;
        check(rejected && address == 0 && destroys == previous_destroys, "D11: SDK destroyed during failed startup");
    }
    {
        Fixture f;
        f.fresh();
        serial_failure = true;
        wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.transport_fault;
        });
        serial_failure = false;
        all(true);
        check(f.devices->failed() && !f.devices->send(enable()), "serial recovery auto-resumed");
    }
    {
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult run;
        run.dispatch = true;
        run.permit = true;
        run.candidate = torque();
        delay_next_ms = 105;
        const auto result = output.apply(run, *f.devices, &f.stopping);
        check(result.fault_latched && result.fault_status == Status::RemoteTimeout && result.attempted[1] &&
                  !result.accepted[1] && !result.attempted[2],
              "SDK delay beyond 100ms must stop the remaining batch at final send boundary");
        check(result.zero_attempts == 5 && result.disable_attempts == 4,
              "late batch must withdraw all roles");
        for (unsigned i = 1; i < sent.size(); ++i)
            check(withdrawal_frame(sent[i].frame), "nonzero after delayed SDK submission");
    }
    {
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult arm;
        arm.enable_requested = true;
        stop_next = true;
        const auto result = output.apply(arm, *f.devices, &f.stopping);
        check(result.interrupted && result.enable_attempts == 1 && result.disable_attempts == 4,
              "stop during real-device enable path must abort remaining enables");
        for (const auto& s : sent)
            check(!s.after_stop || withdrawal_frame(s.frame), "enable or torque after stop during arming");
    }
    {
        Fixture f;
        f.fresh();
        motor(0, 8);
        std::this_thread::sleep_for(std::chrono::milliseconds(55));
        const auto halfway = now();
        all(true, 2);
        wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.remote_received_ns >= halfway && i.feedback.imu_received_ns >= halfway &&
                   i.feedback.motor_received_ns[4] >= halfway && i.feedback.motor_received_ns[5] >= halfway;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        motor(0, 8);
        motor(0, 1);
        all(true);
        wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.hip_fault_confirmed;
        });
        const auto before = sent.size();
        const auto accepted = f.devices->send(enable());
        if (accepted || f.devices->failure_status() != Status::MotorFault)
            std::cerr << "fault test accepted=" << accepted << " status=" << int(f.devices->failure_status()) << '\n';
        check(!accepted && f.devices->failure_status() == Status::MotorFault &&
                  sent.size() == before,
              "coalesced confirmed motor fault reached SDK after healthy feedback");
    }
}
}

void receive_only_reconnect() {
    using namespace mock;
    Fixture f;
    f.fresh();
    const auto split = imu_packet();
    bytes(0, {split.begin(), split.begin() + 35});
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    serial_failure = true;
    wait(*f.devices, [&](const ControlInput&) {
        const auto diag = f.devices->diagnostics();
        return diag.imu_state == ReceiveLinkState::Disconnected &&
               diag.remote_state == ReceiveLinkState::Disconnected;
    });
    serial_failure = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto d = f.devices->diagnostics();
        if (d.imu_reopen_attempts && d.remote_reopen_attempts &&
            d.imu_state == ReceiveLinkState::WaitingValid && d.remote_state == ReceiveLinkState::WaitingValid)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    auto d = f.devices->diagnostics();
    check(d.valid && d.fault_latched && d.imu_reopen_attempts && d.remote_reopen_attempts &&
              d.imu_generation && d.remote_generation,
          "serial receiver did not reopen with fresh epochs while retaining fault");
    check(d.imu_state == ReceiveLinkState::WaitingValid && d.remote_state == ReceiveLinkState::WaitingValid,
          "open alone must not report ready");
    bytes(0, {split.begin() + 35, split.end()});
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    check(f.devices->diagnostics().imu_state == ReceiveLinkState::WaitingValid,
          "old partial frame survived reconnection");
    imu();
    remote(false);
    for (unsigned i = 0; i < 6; ++i)
        motor(i);
    wait(*f.devices, [&](const ControlInput&) {
        const auto current = f.devices->diagnostics();
        return current.imu_state == ReceiveLinkState::Ready &&
               current.remote_state == ReceiveLinkState::Ready;
    });
    const auto before = sent.size();
    check(f.devices->failed() && !f.devices->send(enable()) &&
              !f.devices->send(MotorOutput::encode(torque())[0]) && sent.size() == before,
          "receive recovery must never clear enable/output fault");
    serial_failure = true;
    wait(*f.devices, [&](const ControlInput&) {
        return f.devices->diagnostics().imu_state == ReceiveLinkState::Disconnected;
    });
    const auto before_stop = std::chrono::steady_clock::now();
    f.stopping = true;
    f.devices.reset();
    check(std::chrono::steady_clock::now() - before_stop < std::chrono::milliseconds(200),
          "shutdown waited for reconnect interval");
}

void serial_rx_diagnostics() {
    Fixture f;
    f.fresh();
    const auto good = imu_packet();
    bytes(0, good);
    const auto initial = wait(*f.devices, [&](const ControlInput& in) {
        return in.feedback.imu.sensor_ms == mock::tick;
    });
    const auto start = f.devices->diagnostics();
    check(start.imu_rx.decoded && start.remote_rx.decoded && start.imu_rx.accepted && start.remote_rx.accepted,
          "fresh samples missing diagnostics");
    auto corrupt = good;
    corrupt[4] ^= 1;
    bytes(0, corrupt);
    bytes(0, good); // 合法帧但传感器计数重复。
    bytes(1, std::vector<uint8_t>(90, 0xff));
    auto input = wait(*f.devices, [&](const ControlInput&) {
        auto d = f.devices->diagnostics();
        return d.imu_rx.rejected > start.imu_rx.rejected && d.remote_rx.sync_skips > start.remote_rx.sync_skips;
    });
    auto d = f.devices->diagnostics();
    check(d.imu_rx.bytes == start.imu_rx.bytes + good.size() * 2 &&
              d.imu_rx.decode_errors == start.imu_rx.decode_errors + 1 &&
              d.imu_rx.crc_errors == start.imu_rx.crc_errors + 1 &&
              d.imu_rx.invalid_payloads == start.imu_rx.invalid_payloads &&
              d.imu_rx.decoded == start.imu_rx.decoded + 1 && d.imu_rx.accepted == start.imu_rx.accepted &&
              d.imu_rx.last_byte_ns > start.imu_rx.last_byte_ns &&
              input.feedback.imu_received_ns == initial.feedback.imu_received_ns,
          "CRC or duplicate refreshed IMU");
    check(d.remote_rx.bytes == start.remote_rx.bytes + 90 &&
              d.remote_rx.last_byte_ns > start.remote_rx.last_byte_ns &&
              d.remote_rx.decode_errors > start.remote_rx.decode_errors &&
              d.remote_rx.dr16_loss_windows == 0xfd0000cfcfcfcfcfULL &&
              d.remote_rx.decoded == start.remote_rx.decoded && d.remote_rx.accepted == start.remote_rx.accepted &&
              input.feedback.remote_received_ns == initial.feedback.remote_received_ns,
          "DR16 noise refreshed RC or lacked diagnostics");
    remote(false);
    wait(*f.devices, [&](const ControlInput& in) {
        return in.feedback.remote_received_ns > initial.feedback.remote_received_ns;
    });
    check(f.devices->diagnostics().remote_rx.accepted > start.remote_rx.accepted, "DR16 could not resync");
}

// 只有遥控停更，端口一直可读且不报错。首次静默、重开后持续收到无效字节。
void remote_silence_reconnect() {
    // 控制器首次加载联合表可能超过反馈期限。先完成构造，再注入本次模拟的实时输入。
    ChassisControl core;
    Fixture f;
    f.fresh();
    f.devices->monitor_runtime_serial();
    MotorOutput output;
    remote(true, 1);
    auto input = wait(*f.devices, [](const ControlInput& i) { return i.request.prearm_only; });
    auto decision = core.tick(input.feedback, input.request);
    check(decision.enable_requested && output.apply(decision, *f.devices).enable_accepted == 4,
          "prearm before RC loss");
    all(true, 1);
    input = wait(*f.devices, [](const ControlInput& i) { return i.feedback.hips_enabled; });
    check(core.tick(input.feedback, input.request).status == Status::ArmedNoTorque, "prearm not confirmed");
    const auto last = input.feedback.remote_received_ns;
    const auto last_rc = f.devices->diagnostics().remote_rx;
    int64_t first_open = -1, first_complete = -1;
    bool withdrawn = false;
    unsigned fresh_while_blocked = 0;
    slow_remote_open = true;
    while (now() - last < 3500000000LL) {
        const auto mark = now();
        // 轮帧经实时时钟到单调时钟转换，可能比注入前的 mark 小数十微秒。
        // 本轮必须看到两侧各自的新帧，同时保留正式控制器的反馈期限检查。
        const auto left = input.feedback.motor_received_ns[4];
        const auto right = input.feedback.motor_received_ns[5];
        imu();
        motor(4);
        motor(5);
        if (first_complete >= 0)
            bytes(1, std::vector<uint8_t>(54, 0xff));
        input = wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.imu_received_ns >= mark && i.feedback.motor_received_ns[4] > left &&
                   i.feedback.motor_received_ns[5] > right;
        });
        const auto d = f.devices->diagnostics();
        const auto elapsed = now() - last;
        check(!d.imu_reopen_attempts && !d.remote_serial_errors && !f.devices->serial_restart_requested(),
              "RC silence disturbed IMU or requested Hub recovery");
        decision = core.tick(input.feedback, input.request);
        if (decision.disable_requested) {
            check(!withdrawn && decision.status == Status::RemoteTimeout && elapsed > 100000000 &&
                  !d.remote_reopen_attempts, "RC did not withdraw independently of reopening");
            const auto off = output.apply(decision, *f.devices);
            check(off.zero_accepted == 5 && off.disable_accepted == 4, "RC withdrawal incomplete");
            withdrawn = true;
        }
        if (withdrawn)
            check(!decision.permit && !decision.enable_requested && input.feedback.remote_received_ns == last,
                  "silent or invalid RC refreshed control");
        if (remote_open_waiting)
            ++fresh_while_blocked;
        if (d.remote_reopen_attempts) {
            check(withdrawn && elapsed >= 200000000LL && !input.feedback.remote_valid, "early RC reopen");
            if (first_open < 0) {
                check(d.remote_rx.bytes == last_rc.bytes && d.remote_rx.last_byte_ns == last_rc.last_byte_ns,
                      "quiet RC port reported fabricated bytes");
                first_open = elapsed;
            }
            if (first_complete < 0 && !remote_open_waiting && !slow_remote_open &&
                d.remote_state == ReceiveLinkState::WaitingValid)
                first_complete = elapsed;
            if (d.remote_reopen_attempts == 2 && d.remote_state == ReceiveLinkState::WaitingValid) {
                check(d.remote_rx.bytes > last_rc.bytes && d.remote_rx.sync_skips > last_rc.sync_skips &&
                      d.remote_rx.accepted == last_rc.accepted, "reopen lost invalid-byte history");
                check(first_complete > 0 && elapsed - first_complete > 80000000LL,
                      "reopened RC retried too soon");
                break;
            }
        }
        if (elapsed > 1800000000LL && first_open < 0)
            throw std::runtime_error("silent RC alone never reopened");
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(f.devices->diagnostics().remote_reopen_attempts == 2 && fresh_while_blocked >= 3,
          "retry stalled or slow RC open blocked CAN/IMU");
    const auto start = now();
    do {
        const auto mark = now();
        imu();
        motor(4);
        motor(5);
        remote(true, 1);
        input = wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.remote_valid && i.feedback.remote_received_ns >= mark;
        });
        decision = core.tick(input.feedback, input.request);
        check(!decision.permit && !decision.candidate.valid, "RC recovery reused old output");
        if (decision.enable_requested)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (now() - start < 1000000000LL);
    check(decision.enable_requested && now() - start >= 100000000 &&
          f.devices->diagnostics().remote_reopen_attempts == 2, "RC recovery bypassed stability check");
    std::cout << "PASS RC-only reopen at " << first_open / 1000000 << " ms, CAN/IMU updates during open="
              << fresh_while_blocked << '\n';
}

void imu_silence_reconnect() {
    using namespace mock;
    // 与遥控静默用例相同，联合表加载不计入注入帧的年龄。
    ChassisControl core;
    Fixture f;
    f.fresh();
    MotorOutput output;
    remote(true, 1);
    auto input = wait(*f.devices, [](const ControlInput& i) { return i.request.prearm_only; });
    auto tick = core.tick(input.feedback, input.request);
    check(tick.enable_requested && output.apply(tick, *f.devices).enable_accepted == 4,
          "standalone enable begins before IMU silence");

    const auto fresh_imu_at = now();
    const auto last_packet = imu_packet();
    bytes(0, last_packet);
    for (unsigned i = 0; i < 4; ++i)
        motor(i);
    input = wait(*f.devices, [&](const ControlInput& i) {
        return i.feedback.hips_enabled && i.feedback.imu_valid && i.feedback.imu_received_ns >= fresh_imu_at;
    });
    tick = core.tick(input.feedback, input.request);
    check(tick.status == Status::ArmedNoTorque, "standalone enable is confirmed");
    const auto last_imu = input.feedback.imu_received_ns;
    bool withdrawn = false;
    const auto end = now() + 2200000000LL;
    while (now() < end) {
        const auto refreshed = now();
        const auto left = input.feedback.motor_received_ns[4];
        const auto right = input.feedback.motor_received_ns[5];
        remote(true, 1);
        motor(4);
        motor(5);
        // 短时间重复旧数据；已有字节不代表姿态计数前进。
        if (refreshed - last_imu < 120000000)
            bytes(0, last_packet);
        input = wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.remote_received_ns >= refreshed &&
                   i.feedback.motor_received_ns[4] > left && i.feedback.motor_received_ns[5] > right;
        });
        tick = core.tick(input.feedback, input.request);
        const auto d = f.devices->diagnostics();
        if (now() - last_imu < 200000000LL)
            check(d.imu_reopen_attempts == 0, "IMU reopened before timeout plus retry interval");
        if (tick.disable_requested) {
            check(!withdrawn && tick.status == Status::ImuTimeout && d.imu_reopen_attempts == 0,
                  "IMU timeout withdraws before any reopen");
            check(output.apply(tick, *f.devices).disable_accepted == 4, "all hips disabled before reopening");
            withdrawn = true;
        }
        if (d.imu_reopen_attempts && d.imu_state == ReceiveLinkState::WaitingValid) {
            check(d.imu_reopen_attempts == 1 && d.remote_reopen_attempts == 0 &&
                      d.imu_serial_errors == 0 && !input.feedback.imu_valid,
                  "only IMU reopens after silence, and an open tty is not valid feedback");
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    check(withdrawn && f.devices->diagnostics().imu_reopen_attempts == 1,
          "silence triggers a receive-only reopen");
    const auto received_after_open = now();
    imu();
    input = wait(*f.devices, [&](const ControlInput& i) {
        return i.feedback.imu_valid && i.feedback.imu_received_ns >= received_after_open;
    });
    tick = core.tick(input.feedback, input.request);
    check(tick.fault_latched && !tick.enable_requested && !tick.permit,
          "the first resumed packet cannot immediately enable with the same remote position");
}

// 传感器复位，USB 串口仍有连续的合法报文。只允许重开后重新建立计数基线。
void imu_counter_restart_connected() {
    using namespace mock;
    Fixture f;
    mock::tick = 100000;
    const auto initial = f.fresh().feedback;
    f.devices->monitor_runtime_serial();
    mock::tick = 0;
    imu();
    auto input = wait(*f.devices, [](const ControlInput& i) { return i.feedback.imu_sensor_counter_fault; });
    check(input.feedback.imu_counter_backwards == 1 && !input.feedback.imu_valid &&
          input.feedback.imu_received_ns == initial.imu_received_ns, "counter reset refreshed IMU age");
    check(!f.devices->send(enable()) && f.devices->failure_status() == Status::ImuTimeout,
          "backward counter allowed enable");
    const auto deadline = now() + 2400000000LL;
    while (now() < deadline) {
        all(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        check(f.devices->read(now(), input), "IMU reset requested group restart");
        const auto d = f.devices->diagnostics();
        if (!d.imu_reopen_attempts)
            check(input.feedback.imu_sensor_counter_fault && !input.feedback.imu_valid &&
                  initial.imu_received_ns == input.feedback.imu_received_ns,
                  "new packet cleared IMU reset before port was reopened");
        if (input.feedback.imu_valid) {
            check(!input.feedback.imu_sensor_counter_fault && input.feedback.imu_counter_backwards == 1 &&
                  input.feedback.imu.sensor_ms < initial.imu.sensor_ms && d.imu_reopen_attempts == 1 &&
                  !d.imu_serial_errors && !d.remote_reopen_attempts && !f.devices->serial_restart_requested(),
                  "IMU reset did not recover with one isolated reopen");
            std::cout << "IMU counter reset to fresh sample (ms): "
                      << (input.feedback.imu_received_ns - initial.imu_received_ns) / 1000000 << '\n';
            return;
        }
    }
    throw std::runtime_error("continuous serial input blocked IMU counter reset recovery");
}

void serial_disconnect_held_switch(bool imu_failure) {
    using namespace mock;
    Fixture f;
    f.fresh();
    ChassisControl core;
    MotorOutput output;
    // 在当前拍第一条驱动提交后制造单路断开，第二条应在调用驱动前被拒绝。
    after_next_send = [&] {
        (imu_failure ? imu_only_failure : remote_only_failure) = true;
        const auto deadline = now() + 200000000;
        while (now() < deadline) {
            const auto d = f.devices->diagnostics();
            if (imu_failure ? d.imu_serial_errors : d.remote_serial_errors)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    TickResult run{};
    run.dispatch = run.permit = true;
    run.candidate = torque();
    const auto rejected = output.apply(run, *f.devices);
    check(rejected.accepted[0] && rejected.attempted[1] && !rejected.accepted[1] && !rejected.attempted[2] &&
              !rejected.submissions[1].detail.driver_attempted && rejected.fault_status == Status::TransportFault,
          "late serial read error did not block the remaining batch before the driver");
    check(rejected.withdrawn && rejected.zero_accepted == 5 && rejected.disable_accepted == 4 &&
              output.fault_latched() && f.devices->failed(),
          "read failure must withdraw and block output pending confirmation");
    const auto fault = f.devices->diagnostics();
    check(fault.last_fault == (imu_failure ? DeviceFaultSource::ImuSerial : DeviceFaultSource::RemoteSerial),
          "serial fault source lost");
    core.notify_output_failure(rejected.fault_status);
    (imu_failure ? imu_only_failure : remote_only_failure) = false;
    auto failed = wait(*f.devices, [](const ControlInput& i) { return i.feedback.transport_fault; });
    const auto off = core.tick(failed.feedback, failed.request);
    check(off.disable_requested && !off.permit, "serial fault did not request confirmed withdrawal");
    const auto ack = output.apply(off, *f.devices);
    check(ack.zero_accepted == 5 && ack.disable_accepted == 4 && !ack.fault_latched,
          "complete withdrawal did not release the output latch");

    const auto reopened_by = now() + 1800000000;
    while (now() < reopened_by) {
        const auto d = f.devices->diagnostics();
        if (imu_failure ? (d.imu_reopen_attempts && d.imu_state == ReceiveLinkState::WaitingValid)
                        : (d.remote_reopen_attempts && d.remote_state == ReceiveLinkState::WaitingValid))
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto reopened = f.devices->diagnostics();
    check(reopened.imu_reopen_attempts == unsigned(imu_failure) &&
              reopened.remote_reopen_attempts == unsigned(!imu_failure) && !reopened.fault_latched,
          "hard serial read error must reopen only its own port");

    const auto refresh = [&](bool left_middle) {
        const auto issued = now();
        imu();
        remote(left_middle, 1);
        motor(4);
        motor(5);
        return wait(*f.devices, [&](const ControlInput& input) {
            return input.feedback.imu_received_ns >= issued && input.feedback.remote_received_ns >= issued &&
                   input.feedback.motor_received_ns[4] >= issued && input.feedback.motor_received_ns[5] >= issued;
        });
    };
    auto input = refresh(true);
    auto tick = core.tick(input.feedback, input.request);
    check((imu_failure ? input.feedback.imu_recovery_pending : !input.feedback.remote_valid) &&
              tick.fault_latched && !tick.enable_requested,
          "first frame after reopen does not establish recovery");
    const auto first = input.feedback.now_ns;
    const auto stable_by = now() + 650000000;
    do {
        input = refresh(true);
        tick = core.tick(input.feedback, input.request);
        check(!tick.permit, "recovery must not skip new hip enable confirmation");
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    } while (!tick.enable_requested && now() < stable_by);
    check(input.feedback.imu_valid && input.feedback.remote_valid &&
              (!imu_failure || input.feedback.imu_recovery_ready_ns > 0) &&
              input.feedback.now_ns - first >= 190000000,
          "hard loss requires fresh stream and stable control inputs");
    check(!tick.fault_latched && tick.enable_requested && !tick.permit &&
              output.apply(tick, *f.devices).enable_accepted == 4,
          "stable serial recovery follows the held switch and requests all four confirmations");
}

// 以真实主循环验证首次撤出失败、重试、连续反馈和再次断开。
void usb_session_lifecycle() {
    using namespace mock;
    Fixture f(true);
    all(true);
    fail_next = true;
    ControlLoop loop;
    const auto started = now();
    int64_t withdrawn_at = -1, enabled_at = -1;
    bool partial = false, confirmed = false, lost = false;
    const auto stats = loop.run(*f.devices, *f.devices, f.stopping, nullptr, [&](const ControlRecord& r) {
        if (!r.timing.valid)
            return;
        const auto current = now();
        check(current - started < 3500000000LL, "D11: session failed to terminate");
        if (r.output.withdrawn && withdrawn_at < 0) {
            if (!partial) {
                check(r.output.zero_accepted == 4 && r.output.fault_latched && f.devices->failed(),
                      "D11: incomplete withdrawal did not inhibit output");
                partial = true;
            } else if (r.output.zero_accepted == 5 && r.output.disable_accepted == 4) {
                check(!f.devices->failed(), "D11: complete withdrawal failed to clear transport epoch");
                withdrawn_at = current;
            }
        }
        if (r.output.enable_attempts) {
            check(withdrawn_at >= 0 && current - withdrawn_at >= 100000000 && !r.control.permit &&
                      r.output.enable_accepted == 4, "D11: premature enable or missing confirmations");
            enabled_at = current;
        }
        if (r.control.permit) {
            check(enabled_at >= 0 && r.feedback.hips_enabled, "D11: retained old motor permission");
            confirmed = true;
            address = 0;
        }
        if (f.devices->usb_session_lost() && r.feedback.transport_fault) {
            lost = true;
            check(!r.control.permit && !r.output.zero_accepted && !r.output.disable_accepted,
                  "D11: dead device accepted withdrawal or output");
        }
        if (!lost)
            all(true);
    });
    f.devices->stop_receiver();
    check(partial && confirmed && lost && opens == 1 && destroys == 0 &&
              stats.exit_zero_attempts == 5 && stats.exit_disable_attempts == 4 &&
              !stats.exit_zero_accepted && !stats.exit_disable_accepted,
          "D11: incomplete lifecycle or stale SDK cleanup");
}

void communication_recovery_without_switch_change() {
    using namespace mock;
    for (bool serial : {false, true}) {
        Fixture f;
        ChassisControl core;
        MotorOutput output;
        all(true);
        auto input = wait(*f.devices, [](const ControlInput& i) {
            return i.feedback.imu_valid && i.request.operator_enabled && i.feedback.motors_valid;
        });
        auto result = core.tick(input.feedback, input.request);
        check(result.enable_requested && !result.permit && output.apply(result, *f.devices).enable_accepted == 4,
              "current RC mode can request enable directly after startup");
        if (serial) {
            serial_failure = true;
        } else {
#if defined(DIRECT_DEVICE_OWNER_HOST_TEST) || defined(DIRECT_NATIVE_SOCKETCAN)
            ++sdk_errors;
#else
            check(error_callback != nullptr, "missing SDK error callback");
            error_callback(&device, nullptr);
#endif
        }
        input = wait(*f.devices, [&](const ControlInput& i) {
            const auto diag = f.devices->diagnostics();
            return i.feedback.transport_fault && (!serial ||
                   (diag.remote_state == ReceiveLinkState::Disconnected &&
                    diag.imu_state == ReceiveLinkState::Disconnected));
        });
        serial_failure = false;
        result = core.tick(input.feedback, input.request);
        check(result.disable_requested && !result.permit, "fault did not withdraw");
        const auto withdrawn = output.apply(result, *f.devices);
        check(withdrawn.zero_accepted == 5 && withdrawn.disable_accepted == 4,
              "all withdrawal submissions must precede recovery");
        const auto expected_epoch = f.devices->diagnostics().transport_fault_epoch;
        if (serial) {
            const auto deadline = now() + 1800000000;
            while (now() < deadline &&
                   (f.devices->diagnostics().remote_state == ReceiveLinkState::Disconnected ||
                    f.devices->diagnostics().imu_state == ReceiveLinkState::Disconnected))
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const auto stable_start = now();
        do {
            const auto sample_time = now();
            imu();
            remote(true);
            motor(4);
            motor(5);
            input = wait(*f.devices, [&](const ControlInput& i) {
                return i.feedback.remote_received_ns >= sample_time && i.feedback.imu_received_ns >= sample_time &&
                       i.feedback.motor_received_ns[4] >= sample_time && i.feedback.motor_received_ns[5] >= sample_time;
            });
            result = core.tick(input.feedback, input.request);
            check(!result.permit && !result.candidate.valid, "stale enable or torque reused during recovery");
            if (result.enable_requested)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } while (now() - stable_start < 900000000);
        check(result.enable_requested && now() - stable_start >= 100000000 &&
                  f.devices->diagnostics().transport_fault_epoch == expected_epoch,
              "stable links should re-enable once without counting an old SDK error again");
        check(output.apply(result, *f.devices).enable_accepted == 4, "recovery enable failed");
        all(true);
        input = wait(*f.devices, [](const ControlInput& i) { return i.feedback.hips_enabled; });
        result = core.tick(input.feedback, input.request);
        check(!result.fault_latched && !result.enable_requested, "fresh hip confirmations did not resume control");
    }
}

int main(int argc, char** argv) {
    try {
        // 与实车入口一致，读取并校验表后才启动接收线程和反馈时钟。
        (void)lqr14::Bank::installed();
#ifdef DIRECT_NATIVE_SOCKETCAN
        if (argc == 2 && std::string(argv[1]) == "--startup-recovery") {
            service_startup_recovery();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--serial-diagnostics") {
            serial_rx_diagnostics();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--can-reject-retry") {
            can_reject_retry();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--can-runtime-rebind") {
            can_runtime_rebind();
            can_control_loop_rebind();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--remote-silence") {
            remote_silence_reconnect();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--imu-counter-reset") {
            imu_counter_restart_connected();
            return 0;
        }
#ifdef DIRECT_TEST_CAN_CLOCK
        if (argc == 2 && std::string(argv[1]) == "--clock-transition") {
            clock_transition_cases();
            return 0;
        }
#endif
        if (argc == 2 && std::string(argv[1]) == "--measure-paired-recovery") {
            measure_paired_recovery();
            return 0;
        }
#else
        (void)argc;
        (void)argv;
#endif
        routing_and_enable();
        repeated_enable_reseeds_feedback();
        deadlines();
        fault_and_stop();
        receive_only_reconnect();
        imu_silence_reconnect();
        serial_disconnect_held_switch(true);
        serial_disconnect_held_switch(false);
        communication_recovery_without_switch_change();
        usb_session_lifecycle();
#ifdef DIRECT_NATIVE_SOCKETCAN
        bus_off_recovery();
        native_socket_cases();
#endif
        std::cout
            << "PASS live device routing, 100ms guards, serial and CAN recovery with current RC mode\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
