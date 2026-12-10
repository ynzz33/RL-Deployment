#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace direct::io {
// SDK v1.1 记录由 16 字节头和 DLC 指定的载荷组成；跨 USB 分块保留字节，CAN 字段由接收器校验。
class SdkStreamAssembler {
public:
    static constexpr std::size_t usb_capacity = 4096;

    // input/size 为新增 USB 字节；sink 接收完整记录块，输入非法或 sink 拒绝时返回 false。
    template <class Sink> bool feed(const uint8_t* input, std::size_t size, Sink&& sink) {
        if (size > usb_capacity || (!input && size))
            return false;
        // 原 SDK 解析器处理单条记录时也会清空整个 4096 字节缓冲。
        std::array<uint8_t, usb_capacity> complete{};
        std::size_t offset = 0, used = 0;
        while (offset < size) {
            auto target = have_ < 16 ? 16 : record_size();
            const auto take = std::min(target - have_, size - offset);
            std::memcpy(partial_.data() + have_, input + offset, take);
            have_ += take;
            offset += take;
            if (have_ < 16)
                continue;
            target = record_size();
            if (have_ != target)
                continue;
            if (used + target > complete.size()) {
                if (!sink(complete.data(), used))
                    return false;
                used = 0;
            }
            std::memcpy(complete.data() + used, partial_.data(), target);
            used += target;
            have_ = 0;
        }
        return used == 0 || sink(complete.data(), used);
    }

    std::size_t pending() const {
        return have_;
    }

private:
    std::size_t record_size() const {
        static constexpr uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
        return 16 + lengths[partial_[13] >> 4];
    }

    std::array<uint8_t, 80> partial_{};
    std::size_t have_ = 0;
};
}
