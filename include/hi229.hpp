#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace direct {
struct ImuSample {
    uint32_t sensor_ms;
    std::array<float, 3> acc_g, gyro_deg_s, euler_deg;
    std::array<float, 4> quaternion;
};

struct ImuStats {
    uint64_t bytes = 0, frames = 0, crc_errors = 0, invalid = 0;
    uint64_t sync_skips = 0;
};

// 输入原始字节，输出传感器原始坐标，不进行机器人坐标映射。
class Hi229 {
public:
    // data/size 为新增字节及数量；拼出合法帧后调用 on_sample，输出原始传感器坐标。
    void feed(const uint8_t* data, std::size_t size, const std::function<void(const ImuSample&)>& on_sample);

    // 清空未完成帧，统计量保留。
    void reset() {
        buffer_.clear();
    }

    const ImuStats& stats() const {
        return stats_;
    }
    uint64_t decode_errors() const noexcept { return stats_.crc_errors + stats_.invalid; }
    uint64_t crc_errors() const noexcept { return stats_.crc_errors; }
    uint64_t sync_skips() const noexcept { return stats_.sync_skips; }

private:
    std::vector<uint8_t> buffer_;
    ImuStats stats_;
};
}
