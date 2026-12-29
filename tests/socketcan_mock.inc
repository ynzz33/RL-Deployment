// 同一组控制验收使用双路网络接口替身，不包含 dmcan.h，不打开真实网络设备。
namespace direct::control {
std::atomic<LinkEvent> pending_event{LinkEvent::None};
CanLinkEvents::~CanLinkEvents() = default;
void CanLinkEvents::open() { pending_event = LinkEvent::None; }
void CanLinkEvents::close() noexcept {}
LinkEvent CanLinkEvents::read(const CanPair&) noexcept {
    return pending_event.exchange(LinkEvent::None);
}

CanPair discover_can_pair(const std::string& serial, const std::filesystem::path&) {
    CanPair pair;
    pair.adapter.address = dual_can_usb_address(serial);
    pair.ports[0] = {"can9", 83};
    pair.ports[1] = {"can4", mock::replace_link ? 55u : 44u};
    return pair;
}

static unsigned rx_sample_calls = 0, rx_bound_mask = 0;
static bool simulate_missing_stats = false;

CanLink inspect_can_link(const CanPort& port, CanRxSnapshot* rx) {
    const bool hip = port.name == "can4";
    if (rx) {
        mock::check(rx_bound_mask == 3, "extra diagnostic query before both RX sockets bound");
        ++rx_sample_calls;
        if (simulate_missing_stats && hip)
            throw std::runtime_error("missing link statistics");
        *rx = {mock::now(), hip ? 24u : 7000u, hip ? 0u : 10u, 0, 64, false};
    }
    if (hip && mock::block_link_probe.load()) {
        mock::link_probe_waiting = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (mock::block_link_probe.load() && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        mock::link_probe_waiting = false;
    }
    const bool off = mock::bus_off && hip;
    return {true, hip, off, hip ? 72u : 16u, 1000000, hip ? 4000000u : 0u, 750, hip ? 700u : 0u, off};
}

static std::atomic<unsigned> restart_calls{0};
static std::atomic<bool> restart_success{false};
bool restart_bus_off(const CanPort& port, bool hip) {
    mock::check(hip && port.name == "can4", "restarted healthy CAN link");
    if (restart_success)
        mock::bus_off = false;
    ++restart_calls;
    return restart_success;
}

std::array<CanRxSnapshot, 2> prepare_can_links(const CanPair&, unsigned hip_id, bool configure) {
    mock::check(hip_id == 1 && (!configure || mock::name == "BusOffTest"), "wrong dev_id or implicit configuration");
    if (mock::detach_during_start) {
        mock::address = 0;
        throw std::runtime_error("adapter removed at open");
    }
    ++mock::opens;
    rx_bound_mask = rx_sample_calls = 0;
    return {{{mock::now(), 5, 2, 0, 64, false}, {mock::now(), 0, 0, 0, 64, false}}};
}
}

namespace direct {
static std::deque<CanFrame> own[2];
static bool hold_echo = false;
static bool reply_disabled = false;
static uint32_t missing_hip_reply = 0;
SocketCan::~SocketCan() { close(); }

bool SocketCan::open(const std::string& name, std::string&, bool fd, bool tx, unsigned index) {
    const bool hip = name == "can4";
    mock::check((hip || name == "can9") && hip == fd && index == (hip ? 44u : 83u), "physical role mismatch");
    fd_ = (hip ? 0 : 1) + (tx ? 2 : 0);
    if (!tx) {
        // 新 RX socket 只能收到绑定后的数据，停服退避期间的帧不属于下一次启动。
        std::lock_guard<std::mutex> lock(mock::mutex);
        mock::incoming[fd_].clear();
        control::rx_bound_mask |= 1u << fd_;
    }
    stats_.kernel_timestamp_enabled = stats_.drop_counter_enabled = true;
    if (tx)
        mock::enabled |= 1u << (fd_ - 2);
    return true;
}

void SocketCan::close() { fd_ = -1; }

bool SocketCan::watch_transmit(const uint32_t* ids, std::size_t count, std::string&) {
    mock::check((fd_ == 2 && count == 4 && ids[0] == 1) ||
                (fd_ == 3 && count == 1 && ids[0] == 0x200), "bad TX role filter");
    own[fd_ - 2].clear();
    hold_echo = false;
    return true;
}

int SocketCan::receive(CanFrame& frame, int timeout, std::string&) {
    observed_empty_ = false;
    if (fd_ == 2 || fd_ == 3) {
        auto& queue = own[fd_ - 2];
        if (hold_echo || queue.empty())
            return 0;
        frame = queue.front();
        queue.pop_front();
        return 1;
    }
    mock::check((fd_ == 0 || fd_ == 1) && timeout == 0, "invalid socket receive");
    if (mock::sdk_errors.exchange(0)) {
        frame.error = true;
        return 1;
    }
    std::lock_guard<std::mutex> lock(mock::mutex);
    auto& source = mock::incoming[fd_];
    if (source.empty()) {
        observed_empty_ = true;
        return 0;
    }
    frame = source.front();
    source.pop_front();
    frame.host_monotonic_ns = mock::now();
    return 1;
}

bool SocketCan::send(const CanFrame& frame, std::string&) {
    mock::check(fd_ == 2 || fd_ == 3, "transmit using RX socket");
    auto bytes = frame.data;
    if (!dmcan_device_send_can(nullptr, uint8_t(fd_ - 2), frame.id, frame.can_fd, frame.extended,
                               frame.remote, frame.brs, frame.length, bytes.data()))
        return false;
    auto echo = frame;
    echo.own_confirmation = echo.local_echo = true;
    own[fd_ - 2].push_back(echo);
    if (reply_disabled && fd_ == 2 && frame.data[7] == 0xfd && frame.id != missing_hip_reply)
        for (unsigned i = 0; i < 4; ++i)
            if (ChassisCalibration::hip_control_id[i] == frame.id)
                mock::motor(i, 0);
    return true;
}
}

namespace {
std::atomic<unsigned> probed_ports{0};
std::atomic<unsigned> timed_out_ports{0};

bool mock_serial_probe(const std::string&, const std::string&, bool imu) {
    const unsigned mask = imu ? 1u : 2u;
    probed_ports.fetch_or(mask);
    // 两条探测错开返回，第一路的重开不能清掉同代次超时证据。
    std::this_thread::sleep_for(recovery_timing::usb_probe + std::chrono::milliseconds(imu ? 0 : 40));
    return (timed_out_ports.load() & mask) != 0;
}

int64_t paired_probe_case(unsigned failures, bool confirm_hips, bool stop_while_probing, bool staggered = false) {
    using namespace mock;
    probed_ports = 0;
    timed_out_ports = failures;
    Fixture f(false, false, mock_serial_probe);
    f.fresh();
    f.devices->monitor_runtime_serial();
    const auto injection = now();
    if (staggered)
        imu_only_failure = true;
    else
        serial_failure = true;
    wait(*f.devices, [&](const ControlInput& input) {
        return input.feedback.transport_fault && !input.feedback.imu_valid &&
               (staggered || !input.feedback.remote_valid);
    });
    MotorOutput output;
    TickResult stop{};
    stop.disable_requested = true;
    const auto safe = output.apply(stop, *f.devices);
    check(safe.zero_accepted == 5 && safe.disable_accepted == 4, "initial withdrawal failed");
    // 第二路在第一次撤出后断开，旧代次的撤出不能确认本次故障。
    if (staggered)
        remote_only_failure = true;
    wait(*f.devices, [](const ControlInput&) { return probed_ports == 3; });
    if (stop_while_probing)
        f.stopping = true;
    const auto begin = now();
    unsigned updates = 0;
    unsigned retries = 0;
    while (now() - begin < 1500000000LL) {
        motor(4);
        motor(5);
        ControlInput input;
        if (!f.devices->read(now(), input))
            break;
        if (input.retry_withdrawal && input.feedback.transport_fault && !stop_while_probing) {
            ++retries;
            const auto retry = output.apply(stop, *f.devices);
            check(retry.zero_accepted == 5 && retry.disable_accepted == 4, "withdrawal retry incomplete");
        }
        if ((failures != 3 || stop_while_probing) && now() - begin > 570000000LL)
            break;
        if (input.feedback.motor_received_ns[4] > begin && input.feedback.motor_received_ns[5] > begin)
            ++updates;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const bool expect_restart = failures == 3 && !stop_while_probing;
    if (f.devices->serial_restart_requested() != expect_restart) {
        const auto d = f.devices->diagnostics();
        std::cerr << "probe mismatch stagger=" << staggered << " epochs=" << d.transport_fault_epoch
                  << " withdrawal_retries=" << retries << " reopens=" << d.imu_reopen_attempts
                  << "/" << d.remote_reopen_attempts << " tx_clear=" << f.devices->trial_tx_clear() << '\n';
        throw std::runtime_error("wrong paired USB probe decision");
    }
    if (staggered)
        check(retries == 1 && now() - injection >= 100000000LL &&
              !f.devices->diagnostics().imu_reopen_attempts && !f.devices->diagnostics().remote_reopen_attempts,
              "paired probe evidence lost before CAN withdrawal retry");
    if (!stop_while_probing)
        check(updates > 10, "USB probes blocked CAN reception");
    if (expect_restart) {
        reply_disabled = confirm_hips;
        const bool confirmed = f.devices->verify_serial_withdrawal({}, ChassisConfig{});
        reply_disabled = false;
        check(confirmed == confirm_hips, "missing fresh disabled-state acknowledgement was ignored");
    }
    for (const auto& item : sent)
        check(withdrawal_frame(item.frame), "unexpected output in serial recovery");
    return now() - injection;
}

// 仅计主机替身能运行的两段；USB 枚举和 systemd 时间由历史记录另算。
void measure_paired_recovery() {
    using namespace mock;
    const auto withdrawal_ns = paired_probe_case(3, true, false);
    const auto staggered_ns = paired_probe_case(3, true, false, true);
    std::cout << "staggered_withdrawal_ns=" << staggered_ns << '\n';
    Fixture f(true, true);
    reply_disabled = true;
    std::atomic<bool> done{false};
    std::thread feeder([&] {
        while (!done.load()) {
            imu();
            remote(false);
            motor(4);
            motor(5);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    const auto start = now();
    try {
        verify_socketcan_startup(*f.devices, ChassisConfig{}, f.stopping, true, true);
    } catch (...) {
        done = true;
        feeder.join();
        throw;
    }
    const auto verify_ns = now() - start;
    done = true;
    feeder.join();
    reply_disabled = false;
    check(verify_ns >= 1000000000LL && f.devices->trial_tx_clear(), "recovery validation shortened");
    for (const auto& item : sent)
        check(withdrawal_frame(item.frame), "startup sent a normal command during recovery");
    std::cout << "offline_withdrawal_ns=" << withdrawal_ns << " offline_verify_ns=" << verify_ns << '\n';
}
}

#ifdef DIRECT_TEST_CAN_CLOCK
void clock_transition_cases() {
    using namespace mock;
    // 同一 boot 内的 journal 偏移。仅重建时钟关系，不假设原始 CAN 帧内容。
    for (const auto times : {std::array<int64_t, 3>{137782434, 18159336, 1797122593502122},
                             std::array<int64_t, 3>{195795400, 18393537, 1797157619555309}}) {
        const auto t = times[0] * 1000, old = times[1] * 1000, current = times[2] * 1000;
        CanReceiveClock clock;
        clock.reset(t - 1000000, t - 1000000 + old);
        CanFrame frame{};
        frame.kernel_timestamp_valid = true;
        frame.host_monotonic_ns = t;
        frame.kernel_realtime_ns = t + current - 10000;
        check(clock.convert(frame, t, t + current, 1) == CanReceiveClock::discarded,
              "first post-step sample classified as driver fault");
        frame.kernel_realtime_ns = t + old - 10000;
        check(clock.convert(frame, t, t + current, 0) == CanReceiveClock::discarded,
              "old timestamp on second socket not isolated");
        frame.kernel_realtime_ns = 1;
        check(clock.convert(frame, t, t + current, 0) == CanReceiveClock::invalid,
              "unrelated broken timestamp hidden by step");
        frame.kernel_realtime_ns = t + current + 1;
        check(clock.convert(frame, t, t + current, 0) == CanReceiveClock::invalid,
              "future timestamp hidden by step");
        clock.observed_empty(1);
        frame.host_monotonic_ns = t + 100000;
        frame.kernel_realtime_ns = t + current + 20000;
        check(clock.convert(frame, t + 100000, t + current + 100000, 1) == t + 20000,
              "fresh wheel timestamp lost its queue age");
        check(clock.convert(frame, t + 100000, t + current + 100000, 0) == CanReceiveClock::discarded,
              "empty wheel socket released undrained hip queue");
        clock.observed_empty(0);
        check(clock.convert(frame, t + 100000, t + current + 100500, 0) == t + 19500 &&
              clock.steps() == 1, "small slew incorrectly rearmed quarantine");
    }
    {
        Fixture f;
        constexpr int64_t jump = (1797122593502122LL - 18159336LL) * 1000;
        auto before = f.fresh().feedback;
        for (unsigned step = 1; step <= 2; ++step) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count() + test_wall_shift_ns.load();
                CanFrame queued{};
                queued.kernel_timestamp_valid = true;
                queued.kernel_realtime_ns = wall;
                queued.id = 0x201;
                queued.length = 8;
                incoming[1].push_back(queued);
                queued.can_fd = queued.brs = true;
                queued.id = 0x11;
                incoming[0].insert(incoming[0].end(), 40, queued); // 跨越单批 32 帧上限。
                test_wall_shift_ns = step == 1 ? jump : 0;
            }
            const auto after = wait(*f.devices, [&](const ControlInput&) {
                return f.devices->diagnostics().can_clock_discards == step * 41 || f.devices->failed();
            }).feedback;
            const auto diag = f.devices->diagnostics();
            check(diag.can_clock_steps == step && !diag.can_invalid && !diag.transport_fault_epoch &&
                  !after.transport_fault && !f.devices->failed(), "clock step alone triggered CanDriver");
            check(after.motor_received_ns == before.motor_received_ns, "clock step refreshed feedback");
            for (const auto index : {0u, 4u}) {
                const int limit = 100000000;
                for (const auto age : {limit - 1, limit, limit + 1}) {
                    auto sample = after;
                    sample.now_ns = after.motor_received_ns[index] + age;
                    sample.remote_received_ns = sample.imu_received_ns = sample.now_ns;
                    sample.motor_received_ns.fill(sample.now_ns);
                    sample.motor_received_ns[index] = after.motor_received_ns[index];
                    const auto expected = age <= limit ? Status::Running :
                                          index == 0 ? Status::DmTimeout : Status::DjiTimeout;
                    check(feedback_deadline_status(sample, ChassisConfig{}, true) == expected,
                          "clock isolation changed motor deadline");
                }
            }
            const auto count = f.devices->received_motor_frames();
            for (unsigned i = 0; i < 6; ++i)
                motor(i);
            const auto recovered = wait(*f.devices, [&](const ControlInput&) {
                return f.devices->received_motor_frames() == count + 6;
            }).feedback;
            for (unsigned i = 0; i < 6; ++i)
                check(recovered.motor_received_ns[i] > before.motor_received_ns[i],
                      "fresh feedback did not resume after clock step");
            before = recovered;
        }
    }
    for (bool overflow : {false, true}) {
        Fixture f;
        f.fresh();
        {
            std::lock_guard<std::mutex> lock(mutex);
            CanFrame frame{};
            frame.kernel_timestamp_valid = true;
            frame.kernel_realtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            frame.length = 8;
            frame.id = 0x201;
            incoming[1].push_back(frame);
            frame.kernel_timestamp_valid = overflow;
            frame.drop_counter_valid = overflow;
            frame.socket_drop_count = 3;
            incoming[1].push_back(frame);
            test_wall_shift_ns = 100000000;
        }
        wait(*f.devices, [](const ControlInput& i) { return i.feedback.transport_fault; });
        const auto d = f.devices->diagnostics();
        check(d.can_clock_steps == 1 && d.last_fault == DeviceFaultSource::CanDriver &&
              (overflow ? d.can_drops == 3 : d.can_invalid == 1), "step masked overflow or missing timestamp");
        check(!d.can_timestamp_invalid && !d.can_invalid_format &&
              d.can_timestamp_missing == (overflow ? 0u : 1u) &&
              d.can_last_invalid_role == (overflow ? -1 : 1), "wrong timestamp classification during step");
        test_wall_shift_ns = 0;
    }
    std::cout << "PASS CAN clock steps, dual queues, unchanged timestamps and motor guards\n";
}
#endif

// 两路 TTY 均静默，不触发 USB 快速探测。验证实际重开、退避及升级时钟。
void paired_silence_case(bool io_errors) {
    using namespace mock;
    Fixture f;
    const auto first = f.fresh().feedback;
    f.devices->monitor_runtime_serial();
    fail_serial_open = io_errors;
    const auto last = std::max(first.imu_received_ns, first.remote_received_ns);
    const auto threshold = io_errors ? 2000000000LL : 4000000000LL;
    int64_t stale_at = -1;
    unsigned wheel_updates = 0;
    while (now() - last < threshold + 1000000000LL) {
        motor(4);
        motor(5);
        ControlInput input{};
        const auto current = now();
        if (!f.devices->read(current, input))
            break;
        if (stale_at < 0 && input.feedback.now_ns - last > 100000000)
            stale_at = input.feedback.now_ns;
        if (input.feedback.motor_received_ns[4] > last && input.feedback.motor_received_ns[5] > last)
            ++wheel_updates;
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
    fail_serial_open = false;
    const auto elapsed = now() - stale_at;
    const auto d = f.devices->diagnostics();
    check(stale_at > 0 && f.devices->serial_restart_requested() && elapsed >= threshold &&
              elapsed < threshold + 500000000LL, "wrong dual serial escalation window");
    check(d.imu_rx.open_failures == (io_errors ? d.imu_reopen_attempts : 0) &&
              d.remote_rx.open_failures == (io_errors ? d.remote_reopen_attempts : 0),
          "serial open error diagnostics do not match the injected fault");
    check(wheel_updates > 50 && d.imu_reopen_attempts >= 2 && d.remote_reopen_attempts >= 2 &&
              d.imu_reopen_attempts <= uint64_t(elapsed / SerialRecovery::retry_ns + 1) &&
              d.remote_reopen_attempts <= uint64_t(elapsed / SerialRecovery::retry_ns + 1), "retries stalled or spun");
    check(sent.empty(), "serial recovery submitted a control command");
    std::cout << "paired open_error=" << io_errors << " escalation_ms=" << elapsed / 1000000
              << " attempts=" << d.imu_reopen_attempts << '/' << d.remote_reopen_attempts << '\n';
}

void can_reject_retry() {
    using namespace mock;
    const auto base = (std::filesystem::temp_directory_path() / ("can-reject-" + std::to_string(now()))).string();
    {
        CanRejectLog log(base);
        Fixture f(false, false, nullptr, &log.queue);
        const auto good = f.fresh().feedback;
        const auto before = f.devices->received_motor_frames();
        CanFrame bad{};
        bad.id = 0x14;
        bad.can_fd = bad.brs = bad.error_state_indicator = true;
        bad.length = 8;
        bad.data = {0x14,0xc6,0x67,0x93,0x58,0xa9,0x1c,0x18};
        const auto stamp = [](CanFrame& frame) {
            frame.kernel_timestamp_valid = true;
            frame.kernel_realtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
        };
        {
            std::lock_guard<std::mutex> lock(mutex);
            stamp(bad);
            incoming[0].push_back(bad);
            auto other = bad;
            other.id = 0x12;
            other.data[0] = 0x12;
            other.error_state_indicator = false;
            incoming[0].push_back(other);
        }
        const auto isolated = wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.motor_received_ns[2] > good.motor_received_ns[2] || i.feedback.transport_fault;
        });
        check(!isolated.feedback.transport_fault && !f.devices->diagnostics().can_invalid &&
              isolated.feedback.motor_received_ns[3] == good.motor_received_ns[3] &&
              f.devices->received_motor_frames() == before + 1, "ESI contaminated healthy frame or refreshed RR");
        auto stale = isolated.feedback;
        stale.now_ns = good.motor_received_ns[3] + 100000001;
        for (auto& time : stale.motor_received_ns)
            time = stale.now_ns;
        stale.motor_received_ns[3] = isolated.feedback.motor_received_ns[3];
        stale.imu_received_ns = stale.remote_received_ns = stale.now_ns;
        check(feedback_deadline_status(stale, ChassisConfig{}, true) == Status::DmTimeout,
              "ESI suppressed hip deadline");
        motor(3);
        auto resumed = wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.motor_received_ns[3] > good.motor_received_ns[3];
        });
        check(!resumed.feedback.transport_fault && resumed.feedback.hips_enabled, "healthy RR did not resume");
        const auto recovered = f.devices->received_motor_frames();
        // ESI 加错误载荷 ID 仍须触发原撤出逻辑。
        bad.data[0] = 0x12;
        stamp(bad);
        {
            std::lock_guard<std::mutex> lock(mutex);
            incoming[0].push_back(bad);
        }
        auto input = wait(*f.devices, [](const ControlInput& i) { return i.feedback.transport_fault; });
        const auto first = input.feedback.now_ns;
        check(input.retry_withdrawal && f.devices->diagnostics().can_invalid_format == 1 &&
              f.devices->received_motor_frames() == recovered, "bad frame admitted or missing first retry");
        for (int due : {10, 30, 70, 150, 250, 350}) {
            check(f.devices->read(first + (due-1)*1000000LL, input) && !input.retry_withdrawal, "retry too early");
            check(f.devices->read(first + due*1000000LL, input) && input.retry_withdrawal, "retry not due");
        }
        check(!f.devices->send(enable()), "CAN fault allowed motor enable");
        log.drain();
    }
    const auto path = base + ".can_reject.csv";
    std::ifstream in(path);
    std::string header, esi, row, extra;
    check(std::getline(in,header) && std::getline(in,esi) && std::getline(in,row) && !std::getline(in,extra) &&
          esi.find(",hip,0x14,esi,8,1,1,1,0,0,0,14c6679358a91c18,0") != std::string::npos &&
          row.find(",hip,0x14,format,8,1,1,1,0,0,0,12c6679358a91c18,0") != std::string::npos,
          "bad CAN frame identity, ESI or payload lost");
    in.close();
    std::filesystem::remove(path);
}

// 使用真实接收线程与 LiveDevices，模拟拔出、换址、回显丢失和反复重建。
void can_runtime_rebind() {
    using namespace mock;
    Fixture f(false, true);
    f.fresh();
    f.devices->monitor_runtime_can();
    f.devices->monitor_runtime_serial();
    const auto initial = f.devices->diagnostics();
    ControlInput input{};
    MotorOutput output;
    TickResult off{};
    off.disable_requested = true;
    const auto read = [&] {
        check(f.devices->read(now(), input), "CAN reconnect terminated process");
    };
    const auto until = [&](auto predicate, const char* why) {
        const auto end = now() + 2000000000LL;
        do {
            read();
            if (predicate())
                return;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (now() < end);
        throw std::runtime_error(why);
    };
    for (unsigned pass = 0; pass < 2; ++pass) {
        if (!pass) {
            address = 0;
            pending_event = LinkEvent::Removed;
            until([&] { return f.devices->usb_session_lost(); }, "no unplug event");
            const auto count = sent.size();
            for (int i = 0; i < 20; ++i) {
                imu();
                remote(true);
                read();
                check(input.feedback.transport_fault && !f.devices->send(enable()) &&
                      !output.apply(off, *f.devices).disable_accepted && sent.size() == count,
                      "old socket used after unplug");
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            const auto diag = f.devices->diagnostics();
            check(diag.imu_rx.accepted > initial.imu_rx.accepted &&
                  diag.remote_rx.accepted > initial.remote_rx.accepted &&
                  !diag.imu_reopen_attempts && !diag.remote_reopen_attempts, "CAN stopped serial workers");
            address = 2;
        } else {
            // 仅丢一条发送回显，不模拟拔出。100 ms 先锁存，持续堵塞后才允许重建。
            all(true);
            until([&] { return input.feedback.motors_valid && input.request.operator_enabled; },
                  "new feedback missing before TX timeout");
            check(f.devices->send(enable()), "cannot seed TX timeout");
            own[0].clear();
            const auto t = now();
            check(f.devices->read(t+101000000LL, input) && input.feedback.transport_fault, "no echo timeout");
            check(f.devices->read(t+600000000LL, input) && !f.devices->send(enable()), "early rebind");
            check(f.devices->read(t+601000000LL, input), "TX timeout terminated process");
        }
        until([&] {
            if (!input.retry_withdrawal) return false;
            const auto r = output.apply(off, *f.devices);
            return r.zero_accepted==5 && r.disable_accepted==4;
        }, "no full withdrawal on new CAN session");
        check(opens == pass+2 && !input.feedback.hips_enabled && !f.devices->usb_session_lost(),
              "old CAN feedback or wrong session survived");
        read();
        check(input.feedback.transport_fault && !f.devices->send(enable()), "echo alone unlocked CAN");
        for (unsigned i = 0; i < 3; ++i)
            motor(i, 0);
        motor(3, 1);
        until([&] { return input.feedback.hip_status[3] == 1; }, "missing enabled hip sample");
        check(input.feedback.transport_fault && !f.devices->send(enable()), "partial disabled feedback accepted");
        motor(3, 0);
        until([&] { return !input.feedback.transport_fault; }, "four disabled hips did not confirm");
        imu();
        remote(true);
        motor(4);
        motor(5);
        until([&] { return input.feedback.motor_received_ns[5] > 0; }, "wheel missing after CAN rebind");
        check(!input.request.operator_enabled && !f.devices->send(enable()), "held switch resumed output");
        const auto down = now();
        remote(false);
        until([&] { return input.feedback.remote_received_ns >= down; }, "no DOWN frame");
        remote(true);
        until([&] { return input.request.operator_enabled; }, "fresh DOWN did not rearm");
        check(!input.feedback.hips_enabled && !f.devices->serial_restart_requested(),
              "reused enabled state or escalated to process restart");
    }
    address = 0;
    pending_event = LinkEvent::Removed;
    until([&] { return f.devices->usb_session_lost(); }, "second disconnect missing");
    read();
    f.stopping = true;
    f.devices->stop_receiver();
    check(!f.devices->send(enable()), "enable after cancellation");
}

// 整个控制循环不退出。保持投入档不能跨断线自动恢复，左下确认后才可重新拨档。
void can_control_loop_rebind() {
    using namespace mock;
    Fixture f(false, true, nullptr, nullptr, ChassisConfig{}.rc_switch_hold_ns);
    f.devices->monitor_runtime_can();
    reply_disabled = true;
    ControlLoop loop;
    const auto start = now();
    int64_t lost = -1, verified = -1, down = -1, engage = -1;
    bool enabled = false, resumed = false;
    unsigned enables = 0;
    loop.run(*f.devices, *f.devices, f.stopping, nullptr, [&](const ControlRecord& r) {
        if (!r.timing.valid)
            return;
        const auto t = now();
        check(t-start < 4000000000LL, "CAN loop rebind timed out");
        if (r.output.enable_attempts) {
            check(r.output.enable_accepted == 4 && !r.control.permit, "enable batch failed");
            if (lost >= 0)
                check(engage >= 0 && t-engage >= 99000000, "enabled without a fresh switch confirmation");
            enabled = true;
            ++enables;
        }
        if (r.control.permit && r.output.applied.valid) {
            if (lost < 0) {
                lost = t;
                address = 0;
                pending_event = LinkEvent::Removed;
                enabled = false;
            } else if (engage >= 0) {
                check(enables == 2 && r.feedback.hips_enabled, "old enabled state restored");
                resumed = true;
                f.stopping = true;
                return;
            }
        }
        if (lost >= 0 && t-lost > 80000000)
            address = 2;
        if (lost >= 0 && r.feedback.transport_fault)
            check(!r.control.permit && !r.output.applied.valid, "command during outage");
        if (lost >= 0 && !r.feedback.transport_fault && !f.devices->usb_session_lost() &&
            t-lost > 85000000 && verified < 0)
            verified = t;
        if (verified >= 0 && t-verified > 180000000 && down < 0)
            down = t;
        if (down >= 0 && t-down > 150000000 && engage < 0)
            engage = t;
        if (verified >= 0 && engage < 0)
            check(!r.control.permit && !r.output.enable_attempts, "held drive switch resumed before DOWN");
        imu();
        remote(down < 0 || engage >= 0);
        if (!f.devices->usb_session_lost() && address.load()) {
            motor(4);
            motor(5);
            if (enabled)
                for (unsigned i=0; i<4; ++i)
                    motor(i);
        }
    });
    reply_disabled = false;
    check(resumed && opens == 2, "USB disconnect ended the control loop");
}

void bus_off_recovery() {
    using namespace mock;
    for (bool success : {true, false}) {
        name = "BusOffTest";
        address = 1;
        replace_link = block_link_probe = false;
        bus_off = false;
        restart_success = success;
        restart_calls = 0;
        incoming = {};
        SocketCanBus bus;
        bus.open(name, dual_can_usb_address(name), 1, true);
        const auto begin = now();
        bus_off = true;
        pending_event = LinkEvent::Changed;
        bus.interface_removed();
        while (restart_calls < (success ? 1u : 6u) && now() - begin < 1800000000LL)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        check(now() - begin >= (success ? 10000000LL : 630000000LL), "early restart");
        check(!bus.healthy(), "restart alone cannot confirm recovery");
        if (success) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
            check(!bus.healthy(), "new motor feedback required");
            motor(0);
            bus.take_frames();
            while (!bus.healthy() && now() - begin < 1500000000LL)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            check(bus.healthy() && restart_calls == 1, "valid hip frame did not restore link");
            check(!bus.poll_tx(now(), 100000000, 100000000), "new withdrawal required after restart");
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(550));
            check(restart_calls == 6 && !bus.healthy(), "Bus-Off retry limit");
        }
        bus.close();
        bus_off = false;
    }
}

// 仅使用内存设备。第一次故意丢右前髋失能反馈，第二次不要求遥控经历双下。
void service_startup_recovery() {
    using namespace mock;
    Fixture f(false, true);
    f.devices.reset();
    std::atomic<bool> done{false};
    std::thread feeder([&] {
        while (!done.load()) {
            imu();
            remote(true, 3);
            motor(4);
            motor(5);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    std::string failed;
    unsigned attempts = 0, ready = 0;
    reply_disabled = true;
    missing_hip_reply = ChassisCalibration::hip_control_id[2];
    const auto report = [&](const std::string& message) {
        std::cout << message << '\n';
        if (message.find("opening devices") != std::string::npos && ++attempts > 2)
            throw std::runtime_error("startup retry did not converge");
        if (message.find("retry_s=") != std::string::npos) {
            failed = message;
            missing_hip_reply = 0;
        }
        if (message.find("D16 READY") != std::string::npos)
            ++ready;
    };
    try {
        f.devices = start_socketcan_service(f.config, ChassisConfig{}, f.stopping, report);
    } catch (...) {
        done = true;
        feeder.join();
        throw;
    }
    done = true;
    feeder.join();
    reply_disabled = false;
    check(attempts == 2 && ready == 1 && f.devices && f.devices->trial_tx_clear(),
          "failed startup did not reopen and complete both checks");
    check(failed.find("pass=0") != std::string::npos && failed.find("id=0x12:new=0") != std::string::npos &&
              failed.find("tx_clear=1") != std::string::npos, "missing hip diagnostic");
    check(sent.size() == 5 + 5 + 9, "unexpected startup command count");
    for (const auto& item : sent)
        check(withdrawal_frame(item.frame), "startup retry sent active command");
    ControlInput in{};
    check(f.devices->read(now(), in) && in.request.mode == Mode::Lqr && in.request.operator_enabled,
          "startup retry discarded live switches");
    ChassisControl core;
    const auto tick = core.tick(in.feedback, in.request);
    check(tick.enable_requested && !tick.permit, "startup retry bypassed enable confirmations");
    f.devices.reset();
    fail_serial_open = true;
    unsigned failures = 0;
    f.devices = start_socketcan_service(f.config, ChassisConfig{}, f.stopping, [&](const std::string& message) {
        if (message.find("retry_s=") != std::string::npos) {
            ++failures;
            f.stopping = true;
        }
    });
    fail_serial_open = false;
    check(!f.devices && failures == 1 && sent.size() == 19, "stop did not cancel startup retry");
    std::cout << "PASS service startup retry, per-axis diagnosis, held RC and stop\n";
}

void native_socket_cases() {
    using namespace mock;
    service_startup_recovery();
    // 两路均曾掉线，仅恢复一路并持续超过双路升级期限。另一端仍缺失时不能投入。
    for (bool imu_back : {false, true}) {
        Fixture f;
        f.fresh();
        f.devices->monitor_runtime_serial();
        const auto start = now();
        bool resumed = false;
        while (now() - start < 4600000000LL) {
            motor(4);
            motor(5);
            const auto d = f.devices->diagnostics();
            if (d.imu_reopen_attempts && d.remote_reopen_attempts) {
                if (imu_back)
                    imu();
                else
                    remote(true);
            }
            ControlInput input{};
            check(f.devices->read(now(), input), "one healthy serial port triggered service restart");
            if (now() - start > 1800000000LL) {
                const auto& state = input.feedback;
                check(state.imu_valid == imu_back && state.remote_valid != imu_back &&
                          !f.devices->serial_restart_requested() && !f.devices->send(enable()),
                      "partial recovery lost isolation or allowed enable");
                resumed = true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(6));
        }
        const auto d = f.devices->diagnostics();
        check(resumed && sent.empty() &&
                  (imu_back ? d.imu_reopen_attempts : d.remote_reopen_attempts) == 1 &&
                  (imu_back ? d.remote_reopen_attempts : d.imu_reopen_attempts) >= 3,
              "healthy channel was reopened with missing peer");
    }
    paired_silence_case(true);
    paired_silence_case(false);
    paired_probe_case(3, true, false);
    paired_probe_case(3, true, false, true);
    paired_probe_case(3, false, false);
    paired_probe_case(1, false, false);
    paired_probe_case(2, false, false);
    paired_probe_case(0, false, false);
    paired_probe_case(3, false, true);
    {
        Fixture f;
        f.fresh();
        struct Release {
            ~Release() { block_imu_open = false; }
        } release;
        block_imu_open = true;
        imu_only_failure = true;
        wait(*f.devices, [&](const ControlInput&) { return f.devices->diagnostics().imu_serial_errors > 0; });
        imu_only_failure = false;
        const auto until = now() + 1800000000LL;
        while (!imu_open_waiting && now() < until)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        check(imu_open_waiting, "IMU reopen did not start");
        const auto start = now();
        motor(4);
        motor(5);
        remote(false);
        wait(*f.devices, [&](const ControlInput& input) {
            return input.feedback.motor_received_ns[4] >= start &&
                   input.feedback.motor_received_ns[5] >= start &&
                   input.feedback.remote_received_ns >= start;
        });
        check(imu_open_waiting && !f.devices->serial_restart_requested(), "IMU reopen blocked CAN or RC");
    }
    {
        DualSerialRecovery recovery;
        using Action = DualSerialRecovery::Action;
        check(recovery.update(0, true, 1, 1) == Action::Wait, "failed baseline");
        check(recovery.update(1999999999LL, true, 2, 2, true) == Action::Wait, "early paired I/O restart");
        check(recovery.update(2000000000LL, true, 2, 2, true) == Action::Restart, "paired I/O errors ignored");
    }
    {
        DualSerialRecovery recovery;
        using Action = DualSerialRecovery::Action;
        check(recovery.update(0, true, 2, 4) == Action::Wait, "stale baseline");
        check(recovery.update(2000000000LL, true, 3, 4, true) == Action::Wait, "one attempt escalated outage");
        check(recovery.update(3999999999LL, true, 3, 5) == Action::Wait, "early persistent outage restart");
        check(recovery.update(4000000000LL, true, 3, 5) == Action::Restart, "persistent outage not escalated");
        check(recovery.update(4100000000LL, false, 3, 5) == Action::Wait, "one healthy input must cancel retry");
        check(recovery.update(4200000000LL, true, 3, 5) == Action::Wait, "new outage reused previous attempts");
        check(recovery.update(8200000000LL, true, 4, 5) == Action::Wait, "restart before RC retry");
        check(recovery.update(8300000000LL, false, 4, 6) == Action::Wait, "short recovery ignored");
    }
    for (const bool missing_echo : {false, true}) {
        Fixture f;
        f.fresh();
        f.stopping = true;
        hold_echo = missing_echo;
        MotorOutput output;
        TickResult stop{};
        stop.disable_requested = true;
        const auto result = output.apply(stop, *f.devices);
        check(result.zero_accepted == 5 && result.disable_accepted == 4, "exit withdrawal incomplete");
        f.devices->stop_receiver();
        hold_echo = false;
        check(f.devices->failed() == missing_echo, "close lost the final TX/health result");
        check(!f.devices->send(enable()), "closed device accepted an enable");
        f.devices->stop_receiver();
        check(f.devices->failed() == missing_echo, "repeated shutdown changed the result");
    }
    {
        Fixture f;
        address = 0;
        f.devices->stop_receiver();
        check(f.devices->usb_session_lost() && f.devices->failed(), "USB removal reported clean exit");
    }
    {
        Fixture f;
        serial_failure = true;
        bool retry = false;
        try {
            verify_socketcan_startup(*f.devices, ChassisConfig{}, f.stopping, false, true);
        } catch (const SocketCanStartupRetry&) {
            retry = true;
        }
        serial_failure = false;
        check(retry && sent.empty(), "startup serial failure was not classified for a safe retry");
    }
    {
        Fixture f;
        reply_disabled = true;
        std::atomic<bool> done{false}, remote_enabled{false};
        std::thread feeder([&] {
            const auto release = std::chrono::steady_clock::now() + std::chrono::milliseconds(8300);
            while (!done.load()) {
                imu();
                motor(4);
                motor(5);
                if (std::chrono::steady_clock::now() >= release) {
                    remote_enabled = true;
                    remote(false);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        after_next_send = [&] {
            check(remote_enabled.load(), "startup submitted a command while the remote was absent");
        };
        std::string failure;
        try {
            verify_socketcan_startup(*f.devices, ChassisConfig{}, f.stopping, false, true);
        } catch (const std::exception& error) {
            failure = error.what();
        }
        done = true;
        feeder.join();
        reply_disabled = false;
        check(failure.empty() && remote_enabled && !sent.empty(), "managed startup did not wait for fresh RC");
        check(f.devices->diagnostics().remote_reopen_attempts == 0, "first RC pairing caused repeated opens");
        for (const auto& frame : sent)
            check(withdrawal_frame(frame.frame), "startup wait allowed non-withdrawal output");
    }
    {
        Fixture f;
        f.fresh();
        struct ReleaseProbe {
            ~ReleaseProbe() { block_link_probe = false; }
        } release_probe;
        block_link_probe = true;
        // 周期探测与串口过期同为 100 ms。等待探测期间保持两路串口在线，单独验证探测阻塞。
        auto feed_at = now();
        wait(*f.devices, [&](const ControlInput&) {
            if (now() - feed_at >= 10000000) {
                imu();
                remote(true);
                feed_at = now();
            }
            return link_probe_waiting.load();
        });
        const auto started = now();
        all(true);
        wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.imu_received_ns >= started && i.feedback.remote_received_ns >= started &&
                   i.feedback.motor_received_ns[4] >= started && i.feedback.motor_received_ns[5] >= started;
        });
        check(link_probe_waiting && !f.devices->failed(), "periodic link probe stopped the receiver");

        pending_event = LinkEvent::Changed;
        wait(*f.devices, [](const ControlInput& i) { return i.feedback.transport_fault; });
        check(link_probe_waiting && !f.devices->send(enable()), "pending link verification allowed enable");
        pending_event = LinkEvent::Removed;
        wait(*f.devices, [&](const ControlInput&) { return f.devices->usb_session_lost(); });
        check(link_probe_waiting, "link removal waited for blocked query");
        block_link_probe = false;
        wait(*f.devices, [](const ControlInput&) { return !link_probe_waiting.load(); });
        check(f.devices->failed() && !f.devices->send(enable()), "old link verification revived removed session");
    }
    // 冷启动与 USB 会话重建均使用开机时实际收到的档位，不提前注入停止档。
    for (int scenario = 0; scenario < 6; ++scenario) {
        const bool recovering = scenario == 4;
        const bool missing_off = scenario == 5;
        simulate_missing_stats = scenario == 2;
        Fixture f(recovering, true);
        check(rx_sample_calls == 2, "expected one post-bind sample per interface");
        reply_disabled = !missing_off;
        std::atomic<bool> done{false};
        std::thread feeder([&] {
            while (!done.load()) {
                imu();
                remote(scenario != 0, scenario == 1 ? 1 : 3, scenario == 3);
                motor(4);
                motor(5);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        std::string failure;
        try {
            verify_socketcan_startup(*f.devices, ChassisConfig{}, f.stopping, recovering);
        } catch (const std::exception& e) {
            failure = e.what();
        }
        done = true;
        feeder.join();
        reply_disabled = false;
        simulate_missing_stats = false;
        check(rx_sample_calls == (missing_off ? 2u : 4u), "wrong number of READY interface samples");
        for (const auto& s : sent)
            check(withdrawal_frame(s.frame), "enable/torque during startup");
        if (missing_off) {
            check(failure.find("missing off state/echo") != std::string::npos,
                  "missing disable response allowed startup");
            continue;
        }
        if (!failure.empty())
            throw std::runtime_error(failure);
        ControlInput input{};
        check(f.devices->read(now(), input) && f.devices->trial_tx_clear(), "startup still blocked");
        ChassisControl core;
        const auto t = core.tick(input.feedback, input.request);
        check(!t.permit && t.enable_requested == (scenario != 0), "wrong initial switch behavior");
        // 启动确认已持续接收超过 500 ms 的 CH5 中档，右上选择 LQR 自旋，仍须先通过使能反馈。
        check(!input.request.prearm_only &&
                  input.request.lqr_action == (scenario == 1 ? LqrAction::Spin : LqrAction::Travel) &&
                  input.request.mode == (scenario == 0 ? Mode::Idle : scenario == 3 ? Mode::Rl : Mode::Lqr),
              "startup changed RC mode");
    }
    std::cout << "D16 fresh RC startup + USB recovery + missing disable verified" << std::endl;
    {
        Fixture f(false, true);
        ChassisControl core;
        MotorOutput output;
        auto step = [&](bool engaged, unsigned right, int state) {
            auto mark = now();
            imu(); remote(engaged, right);
            for (unsigned i=0;i<6;++i) motor(i,state);
            auto in=wait(*f.devices,[&](const ControlInput& v){
                return v.feedback.remote_received_ns>=mark && v.feedback.imu_received_ns>=mark &&
                       v.feedback.motor_received_ns[4]>=mark && v.feedback.motor_received_ns[5]>=mark;
            });
            auto t=core.tick(in.feedback,in.request);
            auto out=output.apply(t,*f.devices,&f.stopping);
            return std::make_pair(t,out);
        };
        auto a=step(false,2,0);
        check(!a.first.permit && !a.second.enable_accepted,"D16 idle");
        auto b=step(true,1,0);
        check(!b.first.permit && b.second.enable_accepted==4,"D16 arming");
        auto c=step(true,1,1);
        check(c.first.status==Status::ArmedNoTorque && !c.first.permit && c.second.accepted[4],"D16 prearm");
        auto d=step(true,3,1);
        check(d.first.permit && !d.second.fault_latched && d.second.accepted[4],"D16 LQR");
        check(d.second.submissions[4].end_ns-d.second.submissions[0].begin_ns>=720000,"D16 timing");
        auto e=step(false,2,1);
        check(!e.first.permit && e.second.zero_accepted==5 && e.second.disable_accepted==4 &&
              f.devices->trial_tx_clear(),"D16 release");
        std::cout<<"D16 simulated idle, arm, prearm, LQR, release passed"<<std::endl;
    }
    for(bool fail:{false,true}){
        Fixture f(false,true);
        f.fresh();
        TickResult t{};
        t.enable_requested=true;
        stop_next=!fail;
        fail_next=fail;
        MotorOutput out;
        auto result=out.apply(t,*f.devices,&f.stopping);
        check(result.enable_attempts==1 && result.zero_accepted==5 && result.disable_accepted==4 &&
              (fail ? result.fault_latched : result.interrupted),"D16 stop/transport withdrawal");
        for(size_t i=1;i<sent.size();++i)check(withdrawal_frame(sent[i].frame),"late command");
    }
    {
        // U3r5sV: normal echoes cease after the first mixed batch.
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult poll{};
        poll.dispatch = true;
        ControlInput input{};
        check(output.apply(poll, *f.devices).accepted[4], "initial prearm poll");
        f.devices->read(now(), input);
        hold_echo = true;
        OutputRecord result{};
        for (int tick = 0; tick < 4 && !result.withdrawn; ++tick) {
            result = output.apply(poll, *f.devices);
            f.devices->read(now(), input);
        }
        std::cout << "D16 queues=" << own[0].size() << "/" << own[1].size()
                  << " zero=" << result.zero_accepted << " off=" << result.disable_accepted
                  << " latched=" << result.fault_latched << '\n';
        check(result.withdrawn && result.fault_latched && f.devices->failed(), "missing TX stall");
        check(result.disable_accepted == 4 && own[0].size() <= 10, "D16: ordinary frames starved hip disable");
        for (unsigned i = 0; i < 4; ++i) {
            auto& e = own[0][own[0].size()-4+i];
            check(e.id == ChassisCalibration::hip_control_id[i] && e.data[7] == 0xfd,
                  "D16: missing per-hip disable");
        }
        check(!f.devices->send(enable()), "D16: enabled during TX fault");
        hold_echo = false;
        f.devices->read(now(), input);
        check(f.devices->failed(), "D16: echo alone released partial withdrawal");
        TickResult safe{};
        safe.disable_requested = true;
        auto retry = output.apply(safe, *f.devices);
        check(retry.disable_accepted == 4 && retry.zero_accepted == 5 && !f.devices->failed(),
              "D16: complete retry did not recover");
    }
    {
        // Regular wheel zero polls must leave one slot for the withdrawal batch.
        Fixture f;
        f.fresh();
        hold_echo = true;
        const auto wheel = MotorOutput::encode({})[4];
        for (int n = 0; n < 9; ++n)
            check(f.devices->send(wheel), "D16: premature wheel rejection");
        check(!f.devices->send(wheel), "D16: wheel poll took last slot");
        MotorOutput output;
        TickResult stop{};
        stop.disable_requested = true;
        const auto result = output.apply(stop, *f.devices);
        check(result.disable_accepted == 4 && result.zero_accepted == 5 && own[1].size() == 10 &&
              own[1].back().id == 0x200 && f.devices->failed(), "D16: wheel shutdown missing");
        hold_echo = false;
    }
    {
        // f3Gdre: the first four zeros and the wheel zero complete, but no disable echoes return.
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult stop{};
        stop.disable_requested = true;
        hold_echo = true;
        auto sent_first = output.apply(stop, *f.devices);
        check(sent_first.disable_accepted == 4 && sent_first.zero_accepted == 5, "D16: initial withdrawal");
        for (int i = 0; i < 4; ++i)
            own[0].pop_back();
        hold_echo = false;
        ControlInput snapshot{};
        f.devices->read(now(), snapshot);
        f.devices->read(now() + 200000001LL, snapshot);
        check(snapshot.feedback.transport_fault && f.devices->failed(), "D16: missing disable echoes");
        hold_echo = true;
        auto retry = output.apply(stop, *f.devices);
        check(retry.disable_accepted == 4 && retry.zero_accepted == 3 && retry.fault_latched &&
              own[0].size() == 6 && !f.devices->send(enable()), "D16: lost disable on retry");
        hold_echo = false;
    }
    {
        Fixture f;
        f.fresh();
        MotorOutput output;
        TickResult poll{};
        poll.dispatch = true;
        ControlInput snapshot{};
        for (unsigned tick = 0; tick < 10000; ++tick) {
            const auto batch = output.apply(poll, *f.devices);
            check(batch.accepted[4] && !batch.fault_latched && !batch.withdrawn, "D16: healthy stream failed");
            f.devices->read(now(), snapshot);
            check(!f.devices->failed() && own[0].empty() && own[1].empty(), "D16: echo leak");
        }
    }
    {
        CanTxWindow w;
        for (unsigned id = 1; id <= 10; ++id)
            w.submitted(id, {}, id);
        check(w.full() && !w.expired(200000001, 200000000) && w.expired(200000002, 200000000),
              "TX capacity or timeout boundary");
        CanFrame e{};
        e.length = 8;
        e.local_echo = true;
        e.id = 4;
        check(!w.confirm(e), "foreign echo counted");
        e.own_confirmation = true;
        e.data[0] = 1;
        check(!w.confirm(e), "wrong payload counted");
        e.data[0] = 0;
        check(w.confirm(e) && !w.confirm(e) && w.size() == 9, "out-of-order or duplicate echo");
    }
    {
        Fixture f;
        f.fresh();
        hold_echo = true;
        check(f.devices->send(enable()), "mock submission failed");
        ControlInput input{};
        f.devices->read(now() + 200000001LL, input);
        check(input.feedback.transport_fault &&
              f.devices->diagnostics().last_fault == DeviceFaultSource::CanTxCompletion &&
              !f.devices->send(enable()), "missing TX echo not detected");
        hold_echo = false;
        f.devices->read(now(), input);
        check(f.devices->failed(), "late echo cleared fault without withdrawal");
        hold_echo = true;
        MotorOutput output;
        TickResult safe{};
        safe.disable_requested = true;
        const auto result = output.apply(safe, *f.devices);
        check(result.zero_accepted == 5 && result.disable_accepted == 4 && f.devices->failed() &&
              !f.devices->send(enable()), "withdrawal released before TX completion");
        hold_echo = false;
        f.devices->read(now(), input);
        check(!f.devices->failed(), "echo-confirmed withdrawal failed");
    }
    {
        Fixture f;
        f.fresh();
        hold_echo = true;
        auto off = enable();
        off.data[7] = 0xfd;
        for (unsigned i = 0; i < 10; ++i)
            check(f.devices->send(off), "premature backlog");
        check(!f.devices->send(off) && f.devices->failed() && sent.size() == 10, "TX backlog unbounded");
        hold_echo = false;
    }
    {
        CanReceiveClock clock;
        clock.reset(1000000, 1000000000);
        CanFrame sample{};
        sample.host_monotonic_ns = 302000000;
        sample.kernel_timestamp_valid = true;
        sample.kernel_realtime_ns = 1001000000;
        check(clock.convert(sample, 302000000, 1301000000, 0) == 2000000,
              "old queued feedback re-stamped at dequeue time");
        check(clock.convert(sample, 302000000, 1201000000, 0) == CanReceiveClock::discarded,
              "wall clock rollback not detected");
        clock.observed_empty(0);
        check(clock.convert(sample, 302100000, 1201100000, 0) == CanReceiveClock::invalid,
              "frame predating clock reset accepted");
        sample.kernel_realtime_ns = 1201300000;
        sample.host_monotonic_ns = 302400000;
        check(clock.convert(sample, 302400000, 1201400000, 0) == 302300000, "fresh timestamp after clock reset");
        check(clock.convert(sample, 302500000, 1301500000, 0) == CanReceiveClock::discarded,
              "wall clock advance not detected");
    }
    {
        Fixture f;
        f.fresh();
        const auto before = f.devices->received_motor_frames();
        const auto t = now();
        for (unsigned i = 0; i < 80; ++i)
            motor(0);
        motor(5);
        wait(*f.devices, [&](const ControlInput& i) {
            return i.feedback.motor_received_ns[5] >= t &&
                   f.devices->received_motor_frames() == before + 81;
        });
        check(!f.devices->failed(), "one channel starved another during burst");
    }
    for (int scenario = 0; scenario < 7; ++scenario) {
        Fixture f;
        f.fresh();
        if (scenario == 0)
            replace_link = true;
        else if (scenario == 1)
            bus_off = true;
        else if (scenario == 5)
            pending_event = LinkEvent::Removed;
        else if (scenario == 6)
            pending_event = LinkEvent::Interrupted;
        else {
            CanFrame bad{};
            bad.id = 0x201;
            bad.length = 8;
            if (scenario == 2) {
                bad.drop_counter_valid = true;
                bad.socket_drop_count = 7;
            } else if (scenario == 3) {
                bad.kernel_timestamp_valid = true;
                bad.kernel_realtime_ns = 1;
            }
            std::lock_guard<std::mutex> lock(mutex);
            incoming[1].push_back(bad);
        }
        wait(*f.devices, [](const ControlInput& i) { return i.feedback.transport_fault; });
        check(!f.devices->send(enable()), "native link fault allowed enable");
        check(f.devices->usb_session_lost() == (scenario == 0 || scenario == 5),
              "link event confused with USB replacement");
        if (scenario == 1)
            check(!f.devices->confirm_withdrawal(), "bus-off released transport barrier");
        if (scenario == 2)
            check(f.devices->diagnostics().can_drops == 7, "lost SO_RXQ_OVFL count");
        if (scenario == 3 || scenario == 4)
            check(f.devices->diagnostics().can_invalid != 0, "missing/old timestamp accepted");
        if (scenario >= 2 && scenario <= 4) {
            const auto d = f.devices->diagnostics();
            check(d.can_invalid == 1 && !d.can_invalid_format && d.can_last_invalid_role == 1 &&
                  d.can_timestamp_missing == (scenario == 3 ? 0u : 1u) &&
                  d.can_timestamp_invalid == (scenario == 3 ? 1u : 0u),
                  "wheel timestamp rejection lost cause or counted twice");
        }
    }
}
