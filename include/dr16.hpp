#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace direct {
struct Dr16Sample { std::array<int, 4> channels{}; int s1 = 0, s2 = 0, wheel = 0; };
// DR16 无CRC和帧头：连续范围有效仅是候选，不构成通信正确或出力许可。
class Dr16 {
public:
    void feed(const uint8_t* data, std::size_t size, const std::function<void(const Dr16Sample&)>& on_candidate);
    void reset() { buffer_.clear(); synchronized_ = false; }
    static bool decode(const uint8_t* frame, Dr16Sample& sample);
private:
    std::vector<uint8_t> buffer_;
    bool synchronized_ = false;
};
}
