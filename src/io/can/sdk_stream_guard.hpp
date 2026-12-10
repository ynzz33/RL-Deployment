#pragma once
#include <cstdint>
#include <string>

namespace direct::io {
struct SdkStreamStats {
    uint64_t errors = 0, fragmented_blocks = 0, pending_bytes = 0;
};

// 所有转换器共用一个 SDK 上下文；创建线程前申请、线程结束后释放，拒绝未知二进制版本。
bool claim_sdk_stream_guard(const void* owner, std::string& error);
void release_sdk_stream_guard(const void* owner);
SdkStreamStats sdk_stream_stats();
}
