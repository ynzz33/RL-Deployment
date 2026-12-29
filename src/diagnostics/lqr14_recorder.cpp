#include "lqr14_recorder.hpp"
#include "control/lqr/lqr14_d2.hpp"
#include "robot_calibration.hpp"
#include "io/spsc_queue.hpp"
#include "runtime/chassis_control.hpp"
#include "runtime/motor_output.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>

namespace direct::control::lqr14 {
namespace {
struct Sample {
    int64_t time = 0;
    std::chrono::steady_clock::time_point capture{}, queued{};
    uint64_t slot = 0, generation = 0, tick = 0;
    Input input{};
    bool active = false, joint = false;
    Prediction computed{};
    uint64_t computeNs = 0;
    std::array<int64_t, 2> received{};
    std::array<int64_t, 4> hipReceived{};
    std::array<int64_t, 4> hipSubmitBegin{}, hipSubmitEnd{};
    D2Result allocation{};
    int64_t imuReceived = 0;
    std::array<uint8_t, 4> hipStatus{}, hipSubmit{};
    std::array<float, 4> hipPosition{}, hipTorque{};
    std::array<float, 2> wheelPosition{}, wheelVelocity{}, axial{}, swing{}, wheels{}, appliedWheels{};
    std::array<float, 4> hips{}, appliedHips{};
};

Bank readBank(const std::string& path) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream)
        throw std::runtime_error("LQR14 shadow: cannot open bank");
    return Bank(stream);
}

// 舍弃无效拍，不改变正式日志的记录策略、错误状态和序号。
bool eligible(const FeedbackFrame& f, const TickResult& t, const OutputRecord& out) noexcept {
    return t.mode == Mode::Lqr && t.status == Status::Running && t.permit && t.dispatch && !t.fault_latched &&
           !t.disable_requested && t.candidate.valid && t.process.route == BoardRoute::Normal &&
           !t.process.flight && t.process.height_control_valid && f.now_ns == t.now_ns &&
           t.now_ns == out.now_ns && out.dispatched && out.applied.valid && !out.interrupted &&
           !out.fault_latched && !out.withdrawn && out.fault_status == Status::Idle &&
           std::all_of(out.accepted.begin(), out.accepted.end(), [](bool value) {
               return value;
           });
}

constexpr char header[] =
    "now_ns,slot,generation,tick,segment,bank_crc32,phase,outside_grid,force_floor,wheel_limited,hip_limited,"
    "step_ns,copy_ns,queue_ns,wheel0_rx_ns,wheel1_rx_ns,"
    "v,yaw,yaw_rate,theta_l,omega_l,theta_r,omega_r,pitch,pitch_rate,roll,roll_rate,height,height_rate,"
    "length_l,length_r,ref_l,ref_r,ref_rate_l,ref_rate_r,cmd_v,cmd_yaw_rate,cmd_length,"
    "wheel_position_l,wheel_position_r,wheel_velocity_l,wheel_velocity_r,"
    "force_map0,force_map1,force_map2,force_map3,torque_map0,torque_map1,torque_map2,torque_map3,"
    "spring0,spring1,spring2,spring3,gravity0,gravity1,gravity2,gravity3,"
    "base_f_l,base_f_r,base_tp_l,base_tp_r,base_w_l,base_w_r,base_hip0,base_hip1,base_hip2,base_hip3,"
    "applied_w_l,applied_w_r,applied_hip0,applied_hip1,applied_hip2,applied_hip3,"
    "r3_raw_w_l,r3_raw_w_r,r3_raw_tb_l,r3_raw_tb_r,r3_raw_f_l,r3_raw_f_r,"
    "r3_f_l,r3_f_r,r3_tp_l,r3_tp_r,r3_w_l,r3_w_r,r3_hip0,r3_hip1,r3_hip2,r3_hip3,"
    "s_error,v_error,relative_m,integral_m,speed_cap,fraction,brake_mix,active14,"
    "imu_rx_ns,hip0_rx_ns,hip1_rx_ns,hip2_rx_ns,hip3_rx_ns,status0,status1,status2,status3,"
    "submit0,submit1,submit2,submit3,q0,q1,q2,q3,feedback_nm0,feedback_nm1,feedback_nm2,feedback_nm3\n";

bool writeRow(FILE* file,
              const Sample& a,
              const Prediction& y,
              const Stats& stats,
              uint64_t elapsed,
              std::chrono::steady_clock::time_point dequeued) noexcept {
    using std::chrono::duration_cast;
    using std::chrono::nanoseconds;
    // 只在后台写文件。applied 是原链提交记录，不表示电机已实际执行。
    if (std::fprintf(file,
                     "%lld,%llu,%llu,%llu,%llu,%08x,%u,%u,%u,%u,%u,%llu,%lld,%lld,%lld,%lld",
                     static_cast<long long>(a.time),
                     static_cast<unsigned long long>(a.slot),
                     static_cast<unsigned long long>(a.generation),
                     static_cast<unsigned long long>(a.tick),
                     static_cast<unsigned long long>(stats.segments),
                     unsigned(stats.bankId),
                     unsigned(y.phase),
                     unsigned(y.outsideGrid),
                     unsigned(y.floor),
                     unsigned(y.wheelLimited),
                     unsigned(y.hipLimited),
                     static_cast<unsigned long long>(elapsed),
                     static_cast<long long>(duration_cast<nanoseconds>(a.queued - a.capture).count()),
                     static_cast<long long>(duration_cast<nanoseconds>(dequeued - a.queued).count()),
                     static_cast<long long>(a.received[0]),
                     static_cast<long long>(a.received[1])) < 0)
        return false;
    const auto field = [file](double value) {
        std::fprintf(file, ",%.17g", value);
    };
    const auto array = [&](const auto& values) {
        for (auto value : values)
            field(value);
    };
    const auto& in = a.input;
    for (unsigned i = 1; i < in.x.size(); ++i)
        field(in.x[i]);
    array(in.length);
    array(in.reference);
    array(in.rate);
    field(in.speed);
    field(in.yawRate);
    field(in.lengthCommand);
    array(a.wheelPosition);
    array(a.wheelVelocity);
    array(in.forceMap);
    array(in.torqueMap);
    array(in.spring);
    array(in.gravity);
    if (a.joint) {
        field(in.velocityWeight);
        field(ChassisCalibration::wheel_radius);
    } else {
        array(a.axial);
        array(a.swing);
        array(a.wheels);
        array(a.hips);
    }
    array(a.appliedWheels);
    array(a.appliedHips);
    array(y.raw);
    array(y.axial);
    array(y.swing);
    array(y.wheels);
    array(y.hips);
    field(y.positionError);
    field(y.velocityError);
    field(y.relative);
    field(y.integral);
    field(y.speedCap);
    field(y.fraction);
    field(y.blend);
    field(a.active);
    field(a.imuReceived);
    array(a.hipReceived);
    array(a.hipStatus);
    array(a.hipSubmit);
    array(a.hipPosition);
    array(a.hipTorque);
    // 联合表的新增列只追加到行尾。cmd_yaw_rate 保持原始杆量，误差为真正进入 K 的值。
    if (a.joint) {
        field(in.yawAnchor);
        field(in.target[2]);
        field(in.yawRateWeight);
        field(in.yawCaptured);
        field(in.yawLimit);
        field(y.yawScale);
        field(y.yawError);
        field(y.yawRateError);
        field(in.yawReturnRate);
        // 系统调用的起止时刻，不等同于总线上发出或电机执行时刻。
        field(static_cast<unsigned>(a.allocation.status));
        field(a.allocation.iterations);
        array(a.hipSubmitBegin);
        array(a.hipSubmitEnd);
        field(in.speedPlan);
        field(in.target[1]);
        field(in.parkShare);
        field(in.relativeWheelSpeed);
        field(y.parkWheel);
        field(in.stopDamping);
        field(in.stopBias);
    }
    return std::fputc('\n', file) != EOF && !std::ferror(file);
}
} // namespace

struct Recorder::Impl {
    using Clock = std::chrono::steady_clock;
    Bank bank;
    Shadow shadow;
    std::unique_ptr<FILE, decltype(&std::fclose)> file{nullptr, std::fclose};
    SpscQueue<Sample, 2048> queue;
    std::atomic<bool> stopping{false}, failed{false};
    // attempted/dropped 仅生产者写，其余统计仅消费者写。join 后才整体读取。
    Stats stats;
    std::thread worker;

    Impl(const std::string& bankPath, const std::string& csv) : bank(readBank(bankPath)), shadow(bank) {
        stats.bankId = bank.id();
        std::string columns(header);
        if (bank.joint()) {
            // 联合表直接记录本拍权重和半径，旁路才有单独的基准列。
            const auto first = columns.find("base_f_l,");
            columns.replace(first, columns.find("applied_w_l,") - first, "v_weight,wheel_radius_m,");
            for (auto i = columns.find("r3_"); i != std::string::npos; i = columns.find("r3_", i + 3))
                columns.replace(i, 3, "j1_");
            columns.insert(columns.size() - 1, ",yaw_anchor,yaw_ref,yaw_rate_weight,yaw_captured,"
                                               "yaw_limit,yaw_scale,yaw_error,yaw_rate_error,yaw_return_rate,"
                                               "d2_status,d2_iterations,hip0_tx_begin_ns,hip1_tx_begin_ns,"
                                               "hip2_tx_begin_ns,hip3_tx_begin_ns,hip0_tx_end_ns,hip1_tx_end_ns,"
                                               "hip2_tx_end_ns,hip3_tx_end_ns,v_plan,v_ref,park_share,"
                                               "park_relative_v,park_wheel_nm,stop_damping_m_s,stop_bias_m_s");
        }
        file.reset(std::fopen(csv.c_str(), "wx"));
        if (!file || std::fputs(columns.c_str(), file.get()) == EOF || std::fflush(file.get()))
            throw std::runtime_error("LQR14 shadow: a new writable CSV is required");
        worker = std::thread([this] {
            run();
        });
    }

    void run() noexcept {
        uint64_t slot = 0, generation = 0, tick = 0;
        int64_t time = 0;
        bool continuous = false, pending = false;
        Sample a;
        for (;;) {
            if (!queue.pop(a)) {
                if (!stopping.load(std::memory_order_acquire)) {
                    // 退出 NORMAL 后可能长时间没有新行，后台补刷不足百拍的尾部。
                    if (pending && Clock::now() - a.queued >= std::chrono::milliseconds(100)) {
                        if (std::fflush(file.get())) {
                            ++stats.writeErrors;
                            failed.store(true, std::memory_order_release);
                            break;
                        }
                        pending = false;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                // 重新读取发布指针，避免漏掉停止前最后一次入队。
                if (!queue.pop(a))
                    break;
            }
            if (!continuous || a.slot != slot + 1 || a.tick != tick + 1 || a.generation != generation ||
                a.time <= time) {
                shadow.reset();
                ++stats.segments;
            }
            slot = a.slot;
            tick = a.tick;
            time = a.time;
            generation = a.generation;
            const auto begin = Clock::now();
            // 主控模式只记录真正被选择的当拍解，日志线程绝不第二次推进它的积分。
            const auto y = a.active ? a.computed : shadow.step(a.input);
            const auto elapsed = a.active ? a.computeNs : static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - begin).count());
            stats.maxStepNs = std::max(stats.maxStepNs, elapsed);
            continuous = y.phase != Phase::Invalid;
            stats.invalid += !continuous;
            stats.outsideGrid += y.outsideGrid;
            if (!writeRow(file.get(), a, y, stats, elapsed, begin)) {
                ++stats.writeErrors;
                failed.store(true, std::memory_order_release);
                break;
            }
            ++stats.written;
            pending = stats.written % 100 != 0;
            if (!pending && std::fflush(file.get())) {
                ++stats.writeErrors;
                failed.store(true, std::memory_order_release);
                break;
            }
        }
    }
};

Recorder::Recorder(const std::string& bankPath, const std::string& newCsv)
    : impl_(std::make_unique<Impl>(bankPath, newCsv)) {
}

const Bank& Recorder::bank() const noexcept {
    return impl_->bank;
}

Recorder::~Recorder() {
    finish();
}

void Recorder::observe(const ChassisControl& core,
                       const FeedbackFrame& f,
                       const TickResult& t,
                       const OutputRecord& out,
                       uint64_t slot) noexcept {
    auto& r = *impl_;
    if (!eligible(f, t, out) || r.stopping.load(std::memory_order_relaxed) ||
        r.failed.load(std::memory_order_acquire))
        return;
    Sample a;
    a.capture = Impl::Clock::now();
    if (!core.read_shadow_input(t.now_ns, a.input))
        return;
    a.time = t.now_ns;
    a.slot = slot;
    a.tick = t.tick;
    a.generation = t.generation;
    a.received = {f.motor_received_ns[4], f.motor_received_ns[5]};
    a.imuReceived = f.imu_received_ns;
    std::copy_n(f.motor_received_ns.begin(), 4, a.hipReceived.begin());
    a.hipStatus = f.hip_status;
    a.hipPosition = f.hip_position;
    a.hipTorque = f.hip_torque;
    a.hipSubmit.fill(255);
    for (unsigned j = 0; j < out.submission_count; ++j) {
        const auto& item = out.submissions[j];
        if (item.bus == BusRole::Hips)
            for (unsigned i = 0; i < 4; ++i)
                if (item.id == out.frames[i].id) {
                    a.hipSubmit[i] = static_cast<uint8_t>(item.kind);
                    a.hipSubmitBegin[i] = item.begin_ns;
                    a.hipSubmitEnd[i] = item.end_ns;
                }
    }
    a.wheelPosition = f.wheel_position;
    a.wheelVelocity = f.wheel_velocity;
    const auto* live = core.normal14();
    a.joint = r.bank.joint();
    if (live && a.joint) {
        a.active = true;
        a.computed = live->command;
        a.allocation = live->allocation;
        a.computeNs = live->compute_ns;
    } else if (!a.joint) {
        a.axial = core.process_state().axial_force;
        a.swing = core.process_state().swing_torque;
        a.wheels = t.candidate.wheels;
        a.hips = t.candidate.hips;
    }
    a.appliedWheels = out.applied.wheels;
    a.appliedHips = out.applied.hips;
    ++r.stats.attempted;
    if (!r.queue.push_prepared(a, [](Sample& queued) {
            queued.queued = Impl::Clock::now();
        }))
        ++r.stats.dropped;
}

Stats Recorder::finish() {
    auto& r = *impl_;
    if (r.worker.joinable()) {
        r.stopping.store(true, std::memory_order_release);
        r.worker.join();
        if (std::fclose(r.file.release()) != 0)
            ++r.stats.writeErrors;
    }
    return r.stats;
}
} // namespace direct::control::lqr14
