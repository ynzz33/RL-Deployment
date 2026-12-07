#pragma once
#include <cstdint>
#include <string>
namespace direct::io {
struct SdkStreamStats{uint64_t errors=0,fragmented_blocks=0,pending_bytes=0;};
// One SDK context owns all converter roles. Claim before creating SDK threads;
// release only after they have joined. Reject unknown binary versions.
bool claim_sdk_stream_guard(const void* owner,std::string& error);
void release_sdk_stream_guard(const void* owner);
SdkStreamStats sdk_stream_stats();
}
