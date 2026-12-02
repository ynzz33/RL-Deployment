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
    explicit PolicyWorker(Inference inference);
    ~PolicyWorker();
    PolicyWorker(const PolicyWorker&) = delete;
    PolicyWorker& operator=(const PolicyWorker&) = delete;
    void submit(const PolicyInput& input);
    std::optional<PolicyResult> take_result();
    void stop();
private:
    void run();
    Inference inference_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<PolicyInput> pending_;
    std::optional<PolicyResult> result_;
    bool stopping_ = false;
    std::thread thread_;
};
}
