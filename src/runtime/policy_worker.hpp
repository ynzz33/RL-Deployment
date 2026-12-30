#pragma once
#include "control/control_types.hpp"
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

namespace direct::control {
class PolicyWorker {
public:
    using Inference = std::function<std::array<float, action_size>(const PolicyInput&)>;
    using DepthReader = std::function<StepDepthSample()>;
    using WalkOutput = std::function<WalkMemory()>;
    using StepOutput = std::function<StepTrace()>;
    explicit PolicyWorker(Inference inference, DepthReader depth_reader = {}, WalkOutput walk_output = {},
                          StepOutput step_output = {});
    ~PolicyWorker();
    PolicyWorker(const PolicyWorker&) = delete;
    PolicyWorker& operator=(const PolicyWorker&) = delete;
    // 提交最新 input；尚未开始的旧输入会被替换。
    void submit(const PolicyInput& input);
    // 取走已完成结果；尚无结果时返回空。
    std::optional<PolicyResult> take_result();
    // 唤醒并等待推理线程退出。
    void stop();

private:
    void run();
    Inference inference_;
    DepthReader depth_reader_;
    WalkOutput walk_output_;
    StepOutput step_output_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<PolicyInput> pending_;
    std::optional<PolicyResult> result_;
    bool stopping_ = false;
    std::thread thread_;
};
}
