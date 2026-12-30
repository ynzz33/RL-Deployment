#pragma once
#include "control/control_types.hpp"
#include "control/rl/exp02.hpp"

namespace direct::control::exp02 {
// 单策略线程使用。仅在显式选择视觉联调时包装 v52 的普通路由。
template<class Legacy, class Vision>
class Router {
public:
    Router(Legacy& legacy, Vision& vision, Frames& frames, int64_t max_age_ns)
        : legacy_(legacy), vision_(vision), frames_(frames), max_age_(max_age_ns) {}

    // 切入时先清空状态，首张有效图必须在此时间之后采集。
    void enter(uint64_t generation, int64_t now_ns) {
        if (selected_)
            throw std::logic_error("Duplicate exp02 entry");
        session_.reset(now_ns);
        generation_ = generation;
        selected_ = true;
    }

    template<class Check>
    Action step_checked(const PolicyInput& input, Check check) {
        if (!selected_ || input.generation != generation_ || input.profile != PolicyProfile::Step)
            throw std::runtime_error("Unprepared exp02 generation");
        // 超期结果不应成为下拍的 h_in 或上一动作。
        auto next = session_;
        const auto action = next.step(vision_, frames_, input.observation, input.sequence,
                                      input.requested_ns, max_age_, input.mask_step_depth);
        check();
        trace_.previous = session_.previous();
        std::copy_n(next.state().begin() + history_valid + 1, 3, trace_.impact.begin());
        session_ = next;
        return action;
    }

    StepTrace trace() const { return trace_; }

    Action operator()(const PolicyInput& input) {
        if (input.profile == PolicyProfile::Step)
            return step_checked(input, [] {});
        if (selected_) {
            session_.reset(input.requested_ns);
            selected_ = false;
        }
        // Walk 直接沿用主控逐拍维护的本体历史和上一动作。
        return legacy_(input);
    }

private:
    Legacy& legacy_;
    Vision& vision_;
    Frames& frames_;
    int64_t max_age_;
    Session session_;
    StepTrace trace_{};
    bool selected_ = false;
    uint64_t generation_ = 0;
};
}
