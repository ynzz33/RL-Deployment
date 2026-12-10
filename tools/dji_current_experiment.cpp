// M3508/C620单电调实验。经典CAN 0x200，其余槽位清零，独立台架使用。
#include <dmcan.h>
#include "dji_test_log.hpp"
#include <atomic>
#include <csignal>
#include <iostream>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t running = 1;
std::atomic<unsigned> target{0}, received{0}, errors{0}, invalid{0}, phase{0};
dji_test::Queue queue;

void stop(int) {
    running = 0;
}

void receive(dmcan_device_handle*, usb_rx_frame_t* f) {
    const auto now = dji_test::ns();
    if (!f || f->head.channel != 0 || f->head.ext || f->head.rtr || f->head.can_id != target.load())
        return;
    if (f->head.canfd || f->head.dlc != 8 || ((unsigned(f->payload[0]) << 8) | f->payload[1]) >= 8192) {
        ++invalid;
        return;
    }
    dji_test::Record r{};
    r.begin = r.end = now;
    r.sdk = f->head.time_stamp;
    r.id = f->head.can_id;
    r.accepted = true;
    r.phase = phase.load();
    for (unsigned i = 0; i < 8; ++i)
        r.bytes[i] = f->payload[i];
    queue.push(r);
    ++received;
}

void sdk_error(dmcan_device_handle*, usb_rx_frame_t*) {
    ++errors;
    dji_test::Record r{};
    r.kind = 'E';
    r.begin = r.end = dji_test::ns();
    r.phase = phase.load();
    queue.push(r);
}

bool send(dmcan_device_handle* dev, uint8_t* data, char kind) {
    dji_test::Record r{};
    r.kind = kind;
    r.id = 0x200;
    r.phase = phase.load();
    for (unsigned i = 0; i < 8; ++i)
        r.bytes[i] = data[i];
    r.begin = dji_test::ns();
    r.accepted = dmcan_device_send_can(dev, 0, 0x200, false, false, false, false, 8, data);
    r.end = dji_test::ns();
    queue.push(r);
    return r.accepted;
}
}

int main(int argc, char** argv) {
    long id = 0, current = 0, duration = 0;
    if (argc != 5 || !dji_test::number(argv[1], 16, id) || (id != 0x201 && id != 0x202) ||
        !dji_test::number(argv[2], 10, current) || current == 0 || current < -16384 || current > 16384 ||
        !dji_test::number(argv[3], 10, duration) || duration <= 0 || duration > 30000) {
        std::cerr
            << "用法: dji_current_experiment 反馈ID(201/202) 电流raw(-16384..16384，非0) 时长ms(1..30000) 新日志.csv\n";
        return 2;
    }
    dji_test::Csv log(argv[4]);
    if (!log.good()) {
        std::cerr << "无法独占创建日志\n";
        return 2;
    }
    target = unsigned(id);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::cout << std::unitbuf << "ID=" << id << " current_raw=" << current << " duration_ms=" << duration
              << " period_us=1000\n";
    dmcan_context* ctx = nullptr;
    dmcan_context_create(&ctx);
    if (!ctx)
        return 1;
    // SDK打开失败清理曾崩溃，未发送阶段用独立进程退出隔离，不代表已修复SDK。
    if (dmcan_find_devices_with_type(ctx, USB2CANFD) != 1) {
        std::cerr << "要求恰好一台转换器，未发送\n";
        std::_Exit(1);
    }
    dmcan_show_all_devices(ctx);
    dmcan_device_handle* dev = nullptr;
    if (!dmcan_device_get(ctx, &dev, 0) || !dev || !dmcan_device_open(dev)) {
        std::cerr << "打开失败，未发送\n";
        std::_Exit(1);
    }
    dmcan_channel_can_info_t cfg{};
    // 本次均发送经典CAN，只核对仲裁1M，不写转换器配置。
    if (!dmcan_device_get_channel_baudrate(dev, 0, &cfg) || cfg.can_baudrate != 1000000) {
        std::cerr << "仲裁段不是1M，未发送\n";
        dmcan_context_destroy(ctx);
        return 1;
    }
    dmcan_device_hook_recv_callback(dev, receive);
    dmcan_device_hook_err_callback(dev, sdk_error);
    if (!dmcan_device_enable_channel(dev, 0)) {
        dmcan_context_destroy(ctx);
        return 1;
    }
    // 启动观察窗口只确认接线，不作为运行中反馈失联阈值。
    auto until = Clock::now() + std::chrono::milliseconds(300);
    while (running && Clock::now() < until && log.good()) {
        log.drain(queue);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const bool ready = received.load() > 0 && !errors && !invalid && running && log.good();
    if (!ready)
        std::cerr << "启动反馈或日志未就绪，跳过电流提交\n";
    uint8_t data[8]{};
    const auto code = static_cast<uint16_t>(static_cast<int16_t>(current));
    const auto slot = unsigned(id - 0x201);
    data[slot * 2] = uint8_t(code >> 8);
    data[slot * 2 + 1] = uint8_t(code);
    unsigned submitted = 0, failed = 0, zero_ok = 0, late = 0;
    phase = 1;
    const auto start = Clock::now();
    auto next = start;
    while (ready && running && Clock::now() - start < std::chrono::milliseconds(duration) && log.good() &&
           !errors && !invalid && !queue.dropped()) {
        if (!send(dev, data, 'T')) {
            ++failed;
            break;
        }
        ++submitted;
        log.drain(queue);
        next += std::chrono::milliseconds(1);
        if (next < Clock::now()) {
            ++late;
            next = Clock::now() + std::chrono::milliseconds(1);
        }
        std::this_thread::sleep_until(next);
    }
    const unsigned before_zero = received.load();
    phase = 2;
    // C620无MIT失能命令；零电流提交成功不证明驱动执行或轮轴停止。
    if (ready) {
        uint8_t zero[8]{};
        for (int i = 0; i < 3; ++i) {
            if (send(dev, zero, 'Z'))
                ++zero_ok;
            else
                ++failed;
            log.drain(queue);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    until = Clock::now() + std::chrono::milliseconds(100);
    while (Clock::now() < until) {
        log.drain(queue);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    dmcan_context_destroy(ctx);
    log.drain(queue);
    std::cout << "submitted=" << submitted << " failures=" << failed << " zero_submitted=" << zero_ok
              << " feedback=" << received << " feedback_after_zero_phase=" << (received.load() - before_zero)
              << " sdk_errors=" << errors << " invalid=" << invalid << " log_dropped=" << queue.dropped()
              << " late=" << late << " log_ok=" << log.good() << '\n';
    return ready && submitted && !failed && zero_ok == 3 && !errors && !invalid && !queue.dropped() &&
                   log.good()
               ? 0
               : 1;
}
