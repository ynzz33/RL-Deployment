// 按周期串联输入、控制、发送和日志，并在退出时撤出。
#include "control_loop.hpp"
#include "diagnostics/lqr14_recorder.hpp"
#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <system_error>
#include <thread>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace direct::control {
namespace {
using Clock = std::chrono::steady_clock;

int64_t ns(Clock::time_point time) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
}

class SchedulingScope {
public:
    explicit SchedulingScope(LoopScheduling config) {
        if (config.cpu < -1 || config.fifo_priority < 0 || config.fifo_priority > 99)
            throw std::invalid_argument("Invalid CPU or FIFO priority");
#ifdef __linux__
        if (config.cpu >= 0) {
            if (config.cpu >= CPU_SETSIZE)
                throw std::invalid_argument("CPU index exceeds affinity set");
            int error = pthread_getaffinity_np(pthread_self(), sizeof(old_affinity_), &old_affinity_);
            if (error)
                throw std::system_error(error, std::generic_category(), "read thread affinity");
            if (!CPU_ISSET(config.cpu, &old_affinity_))
                throw std::invalid_argument("CPU is outside the allowed affinity");
            cpu_set_t target;
            CPU_ZERO(&target);
            CPU_SET(config.cpu, &target);
            error = pthread_setaffinity_np(pthread_self(), sizeof(target), &target);
            if (error)
                throw std::system_error(error, std::generic_category(), "set thread affinity");
            affinity_changed_ = true;
        }
        if (config.fifo_priority > 0) {
            int error = pthread_getschedparam(pthread_self(), &old_policy_, &old_priority_);
            if (!error) {
                sched_param priority{};
                priority.sched_priority = config.fifo_priority;
                error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority);
            }
            if (error) {
                if (affinity_changed_)
                    pthread_setaffinity_np(pthread_self(), sizeof(old_affinity_), &old_affinity_);
                throw std::system_error(error, std::generic_category(), "set FIFO priority");
            }
            priority_changed_ = true;
        }
#else
        if (config.cpu >= 0 || config.fifo_priority > 0)
            throw std::runtime_error("Affinity/FIFO setup requires Linux");
#endif
    }

    ~SchedulingScope() {
#ifdef __linux__
        if (priority_changed_)
            pthread_setschedparam(pthread_self(), old_policy_, &old_priority_);
        if (affinity_changed_)
            pthread_setaffinity_np(pthread_self(), sizeof(old_affinity_), &old_affinity_);
#endif
    }

private:
#ifdef __linux__
    cpu_set_t old_affinity_{};
    sched_param old_priority_{};
    int old_policy_ = 0;
    bool affinity_changed_ = false, priority_changed_ = false;
#endif
};
}

LoopStats ControlLoop::run(FeedbackProvider& source,
                           MotorSender& sender,
                           std::atomic<bool>& stop,
                           PolicyWorker* policy,
                           const RecordSink& record,
                           LoopScheduling scheduling,
                           lqr14::Recorder* shadow) {
    // 1. 准备调度、统计及统一撤出路径。
    SchedulingScope scope(scheduling);
    core_.reset();
    LoopStats stats{};
    bool attempted_output = false;
    auto next = Clock::now();
    constexpr auto period = std::chrono::microseconds(1000);
    const auto withdraw = [&] {
        core_.notify_stop();
        if (attempted_output) {
            TickResult zero{};
            zero.now_ns = ns(Clock::now());
            zero.dispatch = true;
            zero.disable_requested = true;
            zero.status = core_.fault_reason();
            zero.fault_latched = true;
            const auto output = motors_.apply(zero, sender);
            stats.exit_zero_attempts = output.zero_attempts;
            stats.exit_zero_accepted = output.zero_accepted;
            stats.exit_disable_attempts = output.disable_attempts;
            stats.exit_disable_accepted = output.disable_accepted;
            if (record) {
                try {
                    record({{}, zero, output});
                } catch (...) {
                    ++stats.record_errors;
                }
            }
        }
        core_.reset(); // 使正在推理的旧策略结果失效。
    };
    try {
        while (!stop.load(std::memory_order_relaxed)) {
            // 2. 读取本拍输入，接收策略结果并执行控制计算。
            const auto start = Clock::now();
            ControlInput input{};
            if (!source.read(ns(start), input))
                break;
            const auto input_end = Clock::now();
            if (stop.load(std::memory_order_acquire))
                break;
            input.feedback.now_ns = ns(Clock::now());
            if (policy) {
                if (auto result = policy->take_result())
                    core_.accept_policy(*result, input.feedback.now_ns);
            }
            auto result = core_.tick(input.feedback, input.request);
            if (input.retry_withdrawal && input.feedback.transport_fault && result.fault_latched) {
                result.disable_requested = true;
                result.dispatch = true;
            }
            if (result.leg_length_reset)
                source.reset_leg_length(*result.leg_length_reset);
            if (stop.load(std::memory_order_acquire))
                break;
            // 3. 提交输出并反馈发送结果，按需请求下一次推理和记录。
            attempted_output |= result.dispatch || result.enable_requested || result.disable_requested;
            const auto output_begin = Clock::now();
            const auto output = motors_.apply(result, sender, &stop);
            const auto output_end = Clock::now();
            core_.notify_output_result(output);
            if (output.fault_latched || output.fault_status != Status::Idle)
                core_.notify_output_failure(output.fault_status);
            if (output.interrupted)
                core_.notify_stop();
            if (result.policy_requested && policy && !stop.load(std::memory_order_acquire))
                policy->submit(result.policy);
            // 旁路只读已完成的控制拍。计算、比较和写盘均在独立消费者中进行。
            if (shadow)
                shadow->observe(core_, input.feedback, result, output, stats.iterations + stats.missed_slots);
            if (record) {
                ControlRecord audit{input.feedback, result, output};
                audit.timing.valid = true;
                audit.timing.input_begin_ns = ns(start);
                audit.timing.input_end_ns = ns(input_end);
                audit.timing.compute_begin_ns = ns(input_end);
                audit.timing.compute_end_ns = ns(output_begin);
                audit.timing.output_begin_ns = ns(output_begin);
                audit.timing.output_end_ns = ns(output_end);
                record(audit); // 回调只负责入队，不在控制线程写文件。
            }
            // 4. 更新时序统计并等待下一拍；异常和正常结束均执行撤出。
            ++stats.iterations;
            next += period;
            const auto finish = Clock::now();
            if (finish > next) {
                ++stats.late_cycles;
                stats.maximum_lateness_ns = std::max(stats.maximum_lateness_ns, ns(finish) - ns(next));
                const auto missed = (finish - next) / period + 1;
                stats.missed_slots += static_cast<uint64_t>(missed);
                next += period * missed; // 跳过错过的节拍，不集中补发控制命令。
            }
            std::this_thread::sleep_until(next);
        }
    } catch (...) {
        withdraw();
        throw;
    }
    withdraw();
    return stats;
}
}
