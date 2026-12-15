// HI229 字节流拼帧、CRC 校验与原始样本解码。
#include "hi229.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace direct {
namespace {
// 对 data 指向的 size 字节计算 CRC16，crc 为可选的前段累计值。
uint16_t crc16(const uint8_t* data, std::size_t size, uint16_t crc = 0) {
    while (size--) {
        crc ^= uint16_t(*data++) << 8;
        for (int i = 0; i < 8; ++i)
            crc = uint16_t((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

// 将 p 指向的 4 个小端字节还原为浮点数，避免未对齐访问。
float f32(const uint8_t* p) {
    uint32_t bits = uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    float f;
    std::memcpy(&f, &bits, sizeof f);
    return f;
}
}

void Hi229::feed(const uint8_t* data,
                 std::size_t size,
                 const std::function<void(const ImuSample&)>& on_sample) {
    // 1. 缓存新增字节，寻找帧头和完整帧。
    stats_.bytes += size;
    buffer_.insert(buffer_.end(), data, data + size);
    while (buffer_.size() >= 6) {
        if (buffer_[0] != 0x5a || buffer_[1] != 0xa5 || buffer_[2] != 76 || buffer_[3] != 0) {
            ++stats_.sync_skips;
            buffer_.erase(buffer_.begin());
            continue;
        }
        if (buffer_.size() < 82)
            break;
        // 2. 校验 CRC 与数据类型，异常时移动窗口重新同步。
        const auto expected = uint16_t(buffer_[4] | uint16_t(buffer_[5]) << 8);
        if (crc16(buffer_.data() + 6, 76, crc16(buffer_.data(), 4)) != expected) {
            ++stats_.crc_errors;
            buffer_.erase(buffer_.begin());
            continue;
        }
        const auto* p = buffer_.data() + 6;
        if (p[0] != 0x91) {
            ++stats_.invalid;
            buffer_.erase(buffer_.begin(), buffer_.begin() + 82);
            continue;
        }
        // 3. 解码传感器时间、向量和四元数。
        ImuSample sample{};
        sample.sensor_ms =
            uint32_t(p[8]) | uint32_t(p[9]) << 8 | uint32_t(p[10]) << 16 | uint32_t(p[11]) << 24;
        for (std::size_t i = 0; i < 3; ++i) {
            sample.acc_g[i] = f32(p + 12 + 4 * i);
            sample.gyro_deg_s[i] = f32(p + 24 + 4 * i);
            sample.euler_deg[i] = f32(p + 48 + 4 * i);
        }
        for (std::size_t i = 0; i < 4; ++i)
            sample.quaternion[i] = f32(p + 60 + 4 * i);
        // 4. 仅将数值有效的样本交给调用者，再移除本帧。
        auto finite = [](float f) {
            return std::isfinite(f);
        };
        if (std::all_of(sample.acc_g.begin(), sample.acc_g.end(), finite) &&
            std::all_of(sample.gyro_deg_s.begin(), sample.gyro_deg_s.end(), finite) &&
            std::all_of(sample.euler_deg.begin(), sample.euler_deg.end(), finite) &&
            std::all_of(sample.quaternion.begin(), sample.quaternion.end(), finite)) {
            ++stats_.frames;
            on_sample(sample);
        } else
            ++stats_.invalid;
        buffer_.erase(buffer_.begin(), buffer_.begin() + 82);
    }
}
}
