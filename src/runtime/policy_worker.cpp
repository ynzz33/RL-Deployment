// 后台执行策略推理，通过单槽输入/结果与控制线程交接。
#include "policy_worker.hpp"
#include "control/math.hpp"
#include <stdexcept>
#include <utility>
#include <chrono>

namespace direct::control {
PolicyWorker::PolicyWorker(Inference inference, DepthReader depth_reader, WalkOutput walk_output,
                           StepOutput step_output)
    : inference_(std::move(inference)), depth_reader_(std::move(depth_reader)),
      walk_output_(std::move(walk_output)), step_output_(std::move(step_output)) {
    if (!inference_)
        throw std::invalid_argument("A configured policy is required");
    thread_ = std::thread(&PolicyWorker::run, this);
}

PolicyWorker::~PolicyWorker() {
    stop();
}

void PolicyWorker::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
        pending_.reset();
    }
    ready_.notify_one();
    if (thread_.joinable())
        thread_.join();
}

void PolicyWorker::submit(const PolicyInput& input) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_)
            return;
        pending_ = input;
        pending_->queued_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();
    }
    ready_.notify_one();
}

std::optional<PolicyResult> PolicyWorker::take_result() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = std::move(result_);
    result_.reset();
    return result;
}

void PolicyWorker::run() {
    for (;;) {
        PolicyInput input{};
        {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [&] {
                return stopping_ || pending_.has_value();
            });
            if (stopping_)
                return;
            input = *pending_;
            pending_.reset();
        }
        PolicyResult result{};
        result.input = input;
        result.inference_begin_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::steady_clock::now().time_since_epoch())
                                        .count();
        try {
            result.action = inference_(input); // 推理时不持有队列或控制互斥锁。
            result.valid = finite(result.action);
            if (result.valid && input.profile == PolicyProfile::Step && step_output_)
                result.step_trace = step_output_();
            if (input.walk_memory) {
                result.walk_next = walk_output_();
                result.valid = result.valid && finite(*result.walk_next);
            }
        } catch (...) {
            result.valid = false;
        }
        // 仅待定 Walk 获取视觉证据。未出图、坏帧或读失败时保留 Walk 的有效动作。
        if (result.valid && input.step_standby && input.profile == PolicyProfile::Walk && depth_reader_) {
            try {
                result.step_depth = depth_reader_();
            } catch (...) {
                result.step_depth = {};
            }
        }
        result.inference_end_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count();
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_)
            return;
        result_ = result;
    }
}
}
