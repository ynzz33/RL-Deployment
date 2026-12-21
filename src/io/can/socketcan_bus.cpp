#include "socketcan_bus.hpp"
#include "robot/config/chassis_config.hpp"
#include "io/recovery_timing.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace direct::control {
#ifdef DIRECT_TEST_CAN_CLOCK
std::atomic<int64_t> test_wall_shift_ns{0};
#endif
namespace {
template <typename Clock> int64_t clock_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
#ifdef DIRECT_TEST_CAN_CLOCK
template <> int64_t clock_ns<std::chrono::system_clock>() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch()).count() + test_wall_shift_ns.load();
}
#endif
constexpr unsigned burst_per_port = 32;
constexpr auto period_ns = int64_t(ChassisConfig::dt * 1000000000.0f);

struct ClockPair { int64_t steady, wall; };

ClockPair sample_clocks() noexcept {
    // 读两个时钟之间若被抢占一拍，重采一次。取 wall 之前的 steady，保守估计帧龄。
    using Steady = std::chrono::steady_clock;
    using Wall = std::chrono::system_clock;
    const ClockPair pair{clock_ns<Steady>(), clock_ns<Wall>()};
    if (clock_ns<Steady>() - pair.steady >= period_ns)
        return {clock_ns<Steady>(), clock_ns<Wall>()};
    return pair;
}
}

void CanTxWindow::submitted(uint32_t id, const std::array<uint8_t, 8>& data, int64_t now) noexcept {
    if (!full())
        pending_[size_++] = {id, data, now};
}

bool CanTxWindow::confirm(const CanFrame& frame) noexcept {
    if (!frame.own_confirmation || !frame.local_echo || frame.error || frame.remote || frame.extended ||
        frame.length != 8)
        return false;
    for (unsigned i = 0; i < size_; ++i) {
        const auto& item = pending_[i];
        if (frame.id != item.id || !std::equal(item.data.begin(), item.data.end(), frame.data.begin()))
            continue;
        for (unsigned j = i + 1; j < size_; ++j)
            pending_[j - 1] = pending_[j];
        --size_;
        return true;
    }
    return false;
}

int64_t CanReceiveClock::convert(const CanFrame& frame, int64_t steady, int64_t wall, unsigned role) noexcept {
    const auto stamp = frame.kernel_realtime_ns;
    if (!frame.kernel_timestamp_valid || stamp <= 0 || frame.host_monotonic_ns < floor_ ||
        frame.host_monotonic_ns > steady)
        return invalid;
    const auto offset = wall - steady;
    const auto previous = offset_;
    offset_ = offset;
    // 回拨时旧帧可能刚好落进新时间范围。两路分别读到空队列才解除隔离。
    if (offset - previous >= period_ns || previous - offset >= period_ns) {
        ++steps_;
        old_floor_ = floor_;
        old_offset_ = previous;
        floor_ = steady;
        draining_.fill(true);
    }
    if (draining_[role]) {
        const bool before = stamp >= old_floor_ + old_offset_ && stamp <= floor_ + old_offset_;
        const bool after = stamp >= old_floor_ + offset && stamp <= wall;
        return before || after ? discarded : invalid;
    }
    const auto upper = std::max(previous, offset);
    if (stamp > wall || stamp < upper + floor_)
        return invalid;
    return std::min(frame.host_monotonic_ns, stamp - upper);
}

SocketCanBus::~SocketCanBus() {
    stop_monitor();
}

std::array<CanRxSnapshot, 2> SocketCanBus::sample_rx() const noexcept {
    std::array<CanRxSnapshot, 2> samples{};
    for (unsigned id : {hip_ ^ 1u, hip_}) { // 先取持续上报的轮组。
        try {
            inspect_can_link(pair_.ports[id], &samples[id]);
        } catch (...) {
            samples[id].bits = 0; // 诊断失败不改变原链路核验或恢复行为。
        }
    }
    return samples;
}

void SocketCanBus::report_rx(const char* stage, const std::array<CanRxSnapshot, 2>& samples) const noexcept {
    for (unsigned id = 0; id < samples.size(); ++id) {
        const auto& port = pair_.ports[id];
        const auto& s = samples[id];
        if (!s.bits) {
            std::fprintf(stderr, "D16 net_rx stage=%s role=%s iface=%s ifindex=%u dev_id=%u mono_ns=%lld "
                         "bits=0 unavailable=1\n", s.already_up ? "already_up" : stage,
                         id == hip_ ? "hip" : "wheel", port.name.c_str(), port.index, id,
                         static_cast<long long>(s.sampled_ns));
            continue;
        }
        std::fprintf(stderr, "D16 net_rx stage=%s role=%s iface=%s ifindex=%u dev_id=%u mono_ns=%lld "
                     "bits=%u rx_packets=%llu rx_dropped=%llu rx_errors=%llu\n",
                     s.already_up ? "already_up" : stage, id == hip_ ? "hip" : "wheel",
                     port.name.c_str(), port.index, id, static_cast<long long>(s.sampled_ns), s.bits,
                     static_cast<unsigned long long>(s.packets), static_cast<unsigned long long>(s.dropped),
                     static_cast<unsigned long long>(s.errors));
    }
}

void SocketCanBus::report_ready_rx() const noexcept {
    report_rx("pre_ready", sample_rx());
}

void SocketCanBus::open(const std::string& serial, const std::string& address, int hip_id, bool configure) {
    if (hip_id != 0 && hip_id != 1)
        throw std::invalid_argument("Missing physical hip dev_id");
    pair_ = discover_can_pair(serial);
    if (pair_.adapter.address != address)
        throw std::runtime_error("CAN USB address changed before bind");
    hip_ = unsigned(hip_id);
    allow_restart_ = configure;
    restarted_mask_ = 0;
    for (auto& stamp : last_motor_rx_)
        stamp = 0;
    const auto link_up = prepare_can_links(pair_, hip_, configure);
    events_.open();
    frames_.reserve(2 * burst_per_port);
    std::string error;
    // 先记录会话起点，再绑定 RX；第二路初始化期间第一路就可能收到反馈。
    const auto opened = sample_clocks();
    clock_.reset(opened.steady, opened.wall);
    std::array<CanRxSnapshot, 2> bound{};
    for (unsigned role = 0; role < 2; ++role) {
        const auto& port = pair_.ports[hip_ ^ role];
        if (!rx_[role].open(port.name, error, role == 0, false, port.index))
            throw std::runtime_error(port.name + ": " + error);
        if (role == 1)
            bound = sample_rx(); // 两路 RX 均绑定后才追加查询，避免延长绑定前窗口。
        if (!tx_[role].open(port.name, error, role == 0, true, port.index))
            throw std::runtime_error(port.name + ": " + error);
        constexpr uint32_t wheel_id = 0x200;
        const auto& ids = ChassisCalibration::hip_control_id;
        if (!tx_[role].watch_transmit(role == 0 ? ids.data() : &wheel_id, role == 0 ? ids.size() : 1, error))
            throw std::runtime_error(port.name + ": " + error);
        const auto options = rx_[role].stats();
        if (!options.kernel_timestamp_enabled || !options.drop_counter_enabled)
            throw std::runtime_error("SocketCAN RX timestamp or overflow diagnostics unavailable");
    }
    report_rx("link_up", link_up);
    report_rx("rx_bound", bound);
    if (!same_session(serial))
        throw std::runtime_error("SocketCAN identity changed while binding");
    if (!links_match())
        throw std::runtime_error("SocketCAN link changed while binding");
    verification_.store({0, LinkState::Valid});
    monitor_stopping_ = false;
    monitor_ = std::thread(&SocketCanBus::monitor_links, this, serial);
}

void SocketCanBus::close() {
    stop_monitor();
    verification_.store({});
    events_.close();
    for (auto& socket : rx_)
        socket.close();
    for (auto& socket : tx_)
        socket.close();
    // 只有停止监测、收发双方都交还旧会话后才能清空待确认帧。
    windows_ = {};
    drops_ = {};
    frames_.clear();
    restarted_mask_ = 0;
}

bool SocketCanBus::same_session(const std::string& serial) const {
    return pair_.matches(discover_can_pair(serial));
}

bool SocketCanBus::interface_removed() noexcept {
    const auto event = events_.read(pair_);
    auto current = verification_.load();
    if (event == LinkEvent::None)
        return current.state == LinkState::Removed;
    const auto next_state = event == LinkEvent::Removed ? LinkState::Removed :
                            event == LinkEvent::Interrupted ? LinkState::Invalid : LinkState::Pending;
    while (current.state != LinkState::Removed) {
        if (!verification_.compare_exchange_weak(current, {current.generation + 1, next_state}))
            continue;
        if (event == LinkEvent::Interrupted)
            ++counters_.errors;
        return next_state == LinkState::Removed;
    }
    return true;
}

bool SocketCanBus::links_match() const noexcept {
    try {
        return inspect_can_link(pair_.ports[hip_]).matches(true) &&
               inspect_can_link(pair_.ports[hip_ ^ 1]).matches(false);
    } catch (...) {
        return false;
    }
}

bool SocketCanBus::healthy() const noexcept {
    return verification_.load().state == LinkState::Valid;
}

DmCanStats SocketCanBus::stats() const noexcept {
    auto snapshot = counters_;
    snapshot.errors += monitor_errors_.load();
    return snapshot;
}

void SocketCanBus::monitor_links(const std::string& serial) {
    using Clock = std::chrono::steady_clock;
    constexpr auto periodic_check = std::chrono::milliseconds(100);
    constexpr auto event_check = std::chrono::milliseconds(10);
    auto next_check = Clock::now() + periodic_check;
    uint32_t checked_generation = 0;
    struct Recovery {
        int64_t since = -1;
        unsigned attempts = 0;
        Clock::time_point due{};
    };
    std::array<Recovery, 2> recovery{};
    std::unique_lock lock(monitor_mutex_);
    while (!monitor_stopping_) {
        auto current = verification_.load();
        if (current.state == LinkState::Removed)
            return;
        const auto now = Clock::now();
        if (current.generation == checked_generation && now < next_check) {
            monitor_wait_.wait_until(lock, std::min(next_check, now + event_check),
                                     [this] { return monitor_stopping_; });
            continue;
        }
        lock.unlock();
        auto state = LinkState::Removed;
        auto wake = now + periodic_check;
        try {
            if (same_session(serial)) {
                state = LinkState::Valid;
                for (unsigned role = 0; role < 2; ++role) {
                    const auto& port = pair_.ports[hip_ ^ role];
                    auto& r = recovery[role];
                    CanLink link;
                    try {
                        link = inspect_can_link(port);
                    } catch (...) {
                        state = LinkState::Invalid;
                        continue;
                    }
                    if (link.matches(role == 0)) {
                        if (r.since >= 0 && last_motor_rx_[role].load() <= r.since) {
                            state = LinkState::Invalid;
                            wake = std::min(wake, now + event_check);
                        } else {
                            r = {};
                        }
                        continue;
                    }
                    state = LinkState::Invalid;
                    if (!allow_restart_ || !link.bus_off)
                        continue;
                    if (r.since < 0) {
                        r.since = clock_ns<Clock>();
                        r.due = Clock::now() + recovery_timing::can_delay(0);
                    }
                    if (r.attempts >= recovery_timing::can_restart_limit)
                        continue;
                    if (now >= r.due && current.state == LinkState::Invalid &&
                        verification_.load().generation == current.generation) {
                        bool restarted = false;
                        try {
                            restarted = restart_bus_off(port, role == 0);
                        } catch (const std::exception& e) {
                            std::fprintf(stderr, "CAN restart %s: %s\n", port.name.c_str(), e.what());
                        }
                        ++r.attempts;
                        r.since = clock_ns<Clock>();
                        r.due = Clock::now() + recovery_timing::can_delay(r.attempts);
                        if (restarted)
                            restarted_mask_.fetch_or(1u << role);
                        std::fprintf(stderr, "D16 bus-off port=%s attempt=%u restart=%d\n",
                                     port.name.c_str(), r.attempts, int(restarted));
                        wake = std::min(wake, Clock::now() + event_check);
                    }
                    wake = std::min(wake, r.due);
                }
            }
        } catch (...) {
            // 无法重新核对身份时，沿用原有 USB 会话失效路径。
        }
        checked_generation = current.generation;
        const bool link_fault = state == LinkState::Invalid && current.state != LinkState::Invalid;
        // 慢检查返回时，丢弃属于旧接口通知的结果。
        if (verification_.compare_exchange_strong(current, {checked_generation, state}) && link_fault)
            ++monitor_errors_;
        next_check = wake;
        lock.lock();
    }
}

void SocketCanBus::stop_monitor() {
    if (!monitor_.joinable())
        return;
    {
        std::lock_guard lock(monitor_mutex_);
        monitor_stopping_ = true;
    }
    monitor_wait_.notify_one();
    monitor_.join();
}

bool SocketCanBus::receive_one(unsigned role) {
    CanFrame frame{};
    std::string error;
    const int result = rx_[role].receive(frame, 0, error);
    if (result <= 0) {
        if (result < 0)
            ++counters_.errors;
        else if (rx_[role].observed_empty())
            clock_.observed_empty(role);
        return false;
    }
    ++counters_.callbacks;
    if (frame.drop_counter_valid) {
        counters_.queue_drops += uint32_t(frame.socket_drop_count - drops_[role]);
        drops_[role] = frame.socket_drop_count;
    }
    if (frame.error) {
        if (rejects_)
            rejects_->push(frame, role, CanRejectReason::ErrorFrame);
        ++counters_.errors;
        return true;
    }
    if (frame.local_echo || frame.own_confirmation)
        return true;
    const auto reject = [&](uint64_t& cause, CanRejectReason reason) {
        if (rejects_)
            rejects_->push(frame, role, reason);
        ++cause;
        ++counters_.invalid;
        counters_.last_invalid_role = static_cast<int>(role);
        return true;
    };
    if (frame.can_fd != (role == 0) || frame.brs != (role == 0) || frame.extended || frame.remote ||
        frame.length != 8)
        return reject(counters_.invalid_format, CanRejectReason::Format);
    if (!frame.kernel_timestamp_valid)
        return reject(counters_.timestamp_missing, CanRejectReason::MissingTimestamp);

    // SO_TIMESTAMPNS 属于实时时钟。按内核入队时刻换算，不能把读出旧帧时刻当作新反馈。
    // 紧邻读取两个时钟。recvmsg 返回之后的解析、调度开销不能计入时钟偏移。
    const auto clocks = sample_clocks();
    const auto timestamp = clock_.convert(frame, clocks.steady, clocks.wall, role);
    counters_.clock_steps = clock_.steps();
    if (timestamp == CanReceiveClock::discarded) {
        ++counters_.clock_discards;
        return true;
    }
    if (timestamp < 0)
        return reject(counters_.timestamp_invalid, CanRejectReason::InvalidTimestamp);
    // 仅隔离已知髋轴、ID 匹配、使能正常且唯一异常为 ESI 的回包。
    // 不交给解码器，不刷新轴或总线时钟，也不连带丢弃同批正常帧。
    const auto& ids = ChassisCalibration::hip_feedback_id;
    if (frame.error_state_indicator) {
        const auto it = std::find(ids.begin(), ids.end(), frame.id);
        if (role != 0 || it == ids.end() ||
            frame.data[0] != (0x10u | ChassisCalibration::hip_control_id[it - ids.begin()]))
            return reject(counters_.invalid_format, CanRejectReason::Format);
        if (rejects_)
            rejects_->push(frame, role, CanRejectReason::Esi);
        return true;
    }
    DmCanFrame mapped{};
    mapped.channel = uint8_t(role);
    mapped.id = frame.id;
    mapped.length = frame.length;
    mapped.can_fd = frame.can_fd;
    mapped.brs = frame.brs;
    mapped.host_monotonic_ns = timestamp;
    std::copy_n(frame.data.begin(), frame.length, mapped.data.begin());
    const auto& wheels = ChassisCalibration::wheel_feedback_id;
    if (role == 0 ? std::find(ids.begin(), ids.end(), frame.id) != ids.end()
                  : std::find(wheels.begin(), wheels.end(), frame.id) != wheels.end())
        last_motor_rx_[role].store(timestamp);
    frames_.push_back(mapped);
    return true;
}

const std::vector<DmCanFrame>& SocketCanBus::take_frames() {
    frames_.clear();
    const auto before = counters_;
    // 交替取帧，单次有界，防止一路积压拖住另一路及串口接收。
    bool pending[] = {true, true};
    for (unsigned i = 0; i < burst_per_port && (pending[0] || pending[1]); ++i)
        for (unsigned role = 0; role < 2; ++role)
            if (pending[role])
                pending[role] = receive_one(role);
    if (!healthy() || before.errors != counters_.errors || before.invalid != counters_.invalid ||
        before.queue_drops != counters_.queue_drops)
        frames_.clear();
    return frames_;
}

bool SocketCanBus::drain_confirmations(unsigned role) noexcept {
    try {
        std::string error;
        for (unsigned i = 0; i < burst_per_port && pending(role); ++i) {
            CanFrame frame{};
            const int got = tx_[role].receive(frame, 0, error);
            if (got < 0)
                return false;
            if (!got)
                break;
            if (!frame.own_confirmation)
                continue;
            if (frame.can_fd != (role == 0) || frame.brs != (role == 0) || !windows_[role].confirm(frame))
                return false;
        }
        return true;
    } catch (...) {
        return false;
    }
}

bool SocketCanBus::poll_tx(int64_t now, int64_t hip_timeout, int64_t wheel_timeout) noexcept {
    // 重启使旧发送窗口失效，重新完成零力矩和失能确认后才允许恢复。
    const unsigned reset = restarted_mask_.exchange(0);
    if (reset) {
        for (unsigned role = 0; role < 2; ++role)
            if (reset & (1u << role))
                windows_[role] = {};
        return false;
    }
    const bool hip = drain_confirmations(0);
    const bool wheel = drain_confirmations(1);
    return hip && wheel && !windows_[0].expired(now, hip_timeout) && !windows_[1].expired(now, wheel_timeout);
}

bool SocketCanBus::tx_room(unsigned role, unsigned reserve) noexcept {
    if (role >= windows_.size())
        return false;
    return windows_[role].available() > reserve ||
           (drain_confirmations(role) && windows_[role].available() > reserve);
}

bool SocketCanBus::send_frame(int index, uint32_t id, const std::array<uint8_t, 8>& data,
                              bool fd, bool brs, uint8_t channel) noexcept {
    if (index != 0 || channel > 1 || fd != (channel == 0) || brs != fd || !tx_room(channel))
        return false;
    CanFrame frame{};
    frame.id = id;
    frame.can_fd = fd;
    frame.brs = brs;
    frame.length = 8;
    std::copy(data.begin(), data.end(), frame.data.begin());
    try {
        std::string error;
        const auto now = clock_ns<std::chrono::steady_clock>();
        if (!tx_[channel].send(frame, error))
            return false;
        windows_[channel].submitted(id, data, now);
        return true;
    } catch (...) {
        return false;
    }
}
}
