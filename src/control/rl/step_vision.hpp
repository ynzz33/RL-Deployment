#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <istream>
#include <stdexcept>

namespace direct::control {
// 像素窗口 [x0,x1) × [y0,y1)，距离单位 m。
struct StepDepthRule {
    unsigned x0 = 0, y0 = 0, x1 = 48, y1 = 27;
    float near_m = .25f, far_m = 2.5f;
    unsigned min_pixels = 0, frames = 0;
    bool classify_levels = false;

    static StepDepthRule read(std::istream& in) {
        StepDepthRule r;
        if (!(in >> r.x0 >> r.y0 >> r.x1 >> r.y1 >> r.near_m >> r.far_m >> r.min_pixels >> r.frames) ||
            !(in >> std::ws).eof() || r.x0 >= r.x1 || r.x1 > 48 || r.y0 >= r.y1 || r.y1 > 27 ||
            !(r.near_m >= .25f && r.near_m < r.far_m && r.far_m <= 2.5f) ||
            !r.min_pixels || r.min_pixels > (r.x1-r.x0)*(r.y1-r.y0) || !r.frames || r.frames > 65535)
            throw std::invalid_argument("Invalid Step depth rule");
        return r;
    }
};

// v64-dir50 实录复算：中央五行的行中位数再取中位数，距离单位为光轴米。
inline constexpr StepDepthRule aa_step_rule{14, 6, 34, 11, .60f, .75f, 80, 1, true};

struct StepDepthSample {
    int64_t capture_ns = 0;
    uint64_t frame = 0;
    unsigned valid_pixels = 0, hits = 0;
    bool match = false;
    unsigned second_score = 0;
};

inline void classify_step(const std::array<float, 48*27>& depth, StepDepthSample& result) {
    auto median = [](auto& values, unsigned n) {
        std::sort(values.begin(), values.begin() + n);
        return (values[(n-1)/2] + values[n/2]) * .5f;
    };
    auto mm = [&](unsigned y, unsigned x) {
        const float v = depth[48*y+x];
        return v > 0 ? std::round(250.f + 2250.f*v) : 0.f;
    };
    std::array<float,5> rows{};
    unsigned count = 0;
    for (unsigned y=6; y<11; ++y) {
        std::array<float,20> row{};
        unsigned n = 0;
        for (unsigned x=14; x<34; ++x) {
            const float z = mm(y,x);
            if (z > 0)
                row[n++] = z;
        }
        if (n)
            rows[count++] = median(row,n);
    }
    if (!count)
        return;
    const float front = median(rows,count);
    for (unsigned y=6; y<11; ++y)
        for (unsigned x=14; x<34; ++x)
            result.hits += std::abs(mm(y,x)-front) < 60.f;
    result.match = front >= 600.f && front <= 750.f && result.hits >= aa_step_rule.min_pixels;
    // 后方深度带：相邻两行取较小命中数，再取所有行对的最大值。
    unsigned previous = 0;
    for (unsigned y=12; y<20; ++y) {
        unsigned hits = 0;
        for (unsigned x=14; x<34; ++x) {
            const float gap = mm(y,x)-front;
            hits += gap >= 650.f && gap <= 850.f;
        }
        result.second_score = std::max(result.second_score, std::min(previous,hits));
        previous = hits;
    }
}

// 复用 exp02 已经归一化的 48×27 深度，零值不作为近距离证据。
inline StepDepthSample inspect_step_depth(const std::array<float, 48*27>& depth,
                                          uint64_t number, int64_t capture_ns, const StepDepthRule& rule) {
    StepDepthSample result{capture_ns, number};
    if (rule.x0 >= rule.x1 || rule.x1 > 48 || rule.y0 >= rule.y1 || rule.y1 > 27)
        return {};
    for (unsigned i = 0; i < depth.size(); ++i) {
        const float v = depth[i];
        if (!std::isfinite(v) || v < 0 || v > 1)
            return {};
        const unsigned x = i % 48, y = i / 48;
        if (!v || x < rule.x0 || x >= rule.x1 || y < rule.y0 || y >= rule.y1)
            continue;
        ++result.valid_pixels;
        if (rule.classify_levels)
            continue;
        const float z = .25f + v * 2.25f;
        if (z >= rule.near_m && z <= rule.far_m)
            ++result.hits;
    }
    if (rule.classify_levels)
        classify_step(depth, result);
    else
        result.match = rule.min_pixels && rule.frames && result.hits >= rule.min_pixels;
    return result;
}

// 每次进入待定都从新图开始。策略重复使用同一相机帧时不能累计确认次数。
class StepVisionGate {
public:
    void arm(int64_t now) {
        *this = {};
        armed_ns_ = now;
    }

    bool update(const StepDepthSample& s, int64_t now, int64_t age_limit, unsigned required) {
        if (armed_ns_ < 0 || s.capture_ns <= armed_ns_ || s.capture_ns > now || now - s.capture_ns > age_limit ||
            s.capture_ns < last_ns_ || !s.valid_pixels || !required || !s.match) {
            consecutive = 0;
            return false;
        }
        if (s.capture_ns == last_ns_)
            return false;
        if (s.frame != last_frame_ + 1 || s.capture_ns - last_ns_ > age_limit)
            consecutive = 0;
        last_ns_ = s.capture_ns;
        last_frame_ = s.frame;
        return ++consecutive >= required;
    }

    unsigned consecutive = 0;

private:
    int64_t armed_ns_ = -1, last_ns_ = 0;
    uint64_t last_frame_ = 0;
};
}
