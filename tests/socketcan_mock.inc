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

CanLink inspect_can_link(const CanPort& port) {
    const bool hip = port.name == "can4";
    return {true, hip, mock::bus_off && hip, hip ? 72u : 16u, 1000000, hip ? 4000000u : 0u, 750, hip ? 700u : 0u};
}

void prepare_can_links(const CanPair&, unsigned hip_id, bool configure) {
    mock::check(hip_id == 1 && !configure, "wrong dev_id or implicit configuration");
    if (mock::detach_during_start) {
        mock::address = 0;
        throw std::runtime_error("adapter removed at open");
    }
    ++mock::opens;
}
}

namespace direct {
static std::deque<CanFrame> own[2];
static bool hold_echo = false;
static bool reply_disabled = false;
SocketCan::~SocketCan() { close(); }

bool SocketCan::open(const std::string& name, std::string&, bool fd, bool tx, unsigned index) {
    const bool hip = name == "can4";
    mock::check((hip || name == "can9") && hip == fd && index == (hip ? 44u : 83u), "physical role mismatch");
    fd_ = (hip ? 0 : 1) + (tx ? 2 : 0);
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
    if (source.empty())
        return 0;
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
    if (reply_disabled && fd_ == 2 && frame.data[7] == 0xfd)
        for (unsigned i = 0; i < 4; ++i)
            if (ChassisCalibration::hip_control_id[i] == frame.id)
                mock::motor(i, 0);
    return true;
}
}

void native_socket_cases() {
    using namespace mock;
    // 冷启动与 USB 会话重建均使用开机时实际收到的档位，不提前注入停止档。
    for (int scenario = 0; scenario < 6; ++scenario) {
        const bool recovering = scenario == 4;
        const bool missing_off = scenario == 5;
        Fixture f(recovering, true);
        reply_disabled = !missing_off;
        std::atomic<bool> done{false};
        std::thread feeder([&] {
            while (!done.load()) {
                imu();
                remote(scenario != 0, scenario == 1 ? 2 : 3, scenario == 3);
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
        check(input.request.prearm_only == (scenario == 1) &&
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
            core.notify_output_result(out);
            return std::make_pair(t,out);
        };
        auto a=step(false,2,0);
        check(!a.first.permit && !a.second.enable_accepted,"D16 idle");
        auto b=step(true,2,0);
        check(!b.first.permit && b.second.enable_accepted==4,"D16 arming");
        auto c=step(true,2,1);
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
        check(clock.convert(sample, 302000000, 1301000000) == 2000000,
              "old queued feedback re-stamped at dequeue time");
        check(clock.convert(sample, 302000000, 1201000000) < 0, "wall clock rollback not detected");
        check(clock.convert(sample, 302100000, 1201100000) < 0, "frame predating clock reset accepted");
        sample.kernel_realtime_ns = 1201300000;
        sample.host_monotonic_ns = 302400000;
        check(clock.convert(sample, 302400000, 1201400000) == 302300000, "fresh timestamp after clock reset");
        check(clock.convert(sample, 302500000, 1301500000) < 0, "wall clock advance not detected");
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
    }
}
