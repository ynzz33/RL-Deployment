#pragma once

namespace direct::control {
// 每路角速度各用一个实例，仅在 100 Hz 策略请求拍更新，输入输出均为缩放后的观测。
class RollNotch {
public:
    void reset() {
        seeded_ = false;
    }

    float step(float x) {
        if (!seeded_) {
            x1_ = x2_ = y1_ = y2_ = x;
            seeded_ = true;
            return x;
        }
        // w = 2π·9.5/100，Q = 5，a = sin(w)/(2Q)。
        // b = 1/(1+a)，c = -2cos(w)/(1+a)，d = (1-a)/(1+a)。
        constexpr float b = 0.9467829f, c = -1.5661315f, d = 0.89356583f;
        const float y = b * (x + x2_) + c * (x1_ - y1_) - d * y2_;
        x2_ = x1_;
        x1_ = x;
        y2_ = y1_;
        y1_ = y;
        return y;
    }

private:
    bool seeded_ = false;
    float x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0;
};
}
