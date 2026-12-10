// 核对 SDK 版本并管理接收流解析器的唯一所有权。
#include "sdk_stream_guard.hpp"
#include "sdk_stream_assembler.hpp"
#include "io/file_identity.hpp"
#include <dlfcn.h>
#include <atomic>
#include <map>
#include <mutex>
#include <stdexcept>

extern "C" void guarded_sdk_parse(void*,
                                  bool,
                                  unsigned char*,
                                  int) asm("_ZN11can_bus_box16parse_can_framesEbPhi");

namespace {
constexpr const char* parser_symbol = "_ZN11can_bus_box16parse_can_framesEbPhi";
using Parser = void (*)(void*, bool, unsigned char*, int);

struct Guard {
    std::mutex mutex;
    const void* owner = nullptr;
    Parser original = nullptr;
    std::map<std::pair<void*, bool>, direct::io::SdkStreamAssembler> streams;
    std::atomic<uint64_t> errors{0};
    uint64_t fragmented = 0;
};

Guard& guard() {
    static Guard value;
    return value;
}
}

namespace direct::io {
bool claim_sdk_stream_guard(const void* owner, std::string& error) {
    try {
        auto& g = guard();
        std::lock_guard<std::mutex> lock(g.mutex);
        if (g.owner) {
            error = "SDK stream guard already owned by another context";
            return false;
        }
        auto* exported = dlsym(RTLD_DEFAULT, parser_symbol);
        auto* original = dlsym(RTLD_NEXT, parser_symbol);
        if (exported != reinterpret_cast<void*>(&guarded_sdk_parse) || !original)
            throw std::runtime_error("SDK stream interposition unavailable; refuse device opening");
        Dl_info library{};
        if (!dladdr(original, &library) || !library.dli_fname)
            throw std::runtime_error("Unknown SDK parser identity");
        const auto hash = control::sha256_file(library.dli_fname);
        if (hash != "4a73c8ec7d64342f0d0a1156d5102f519c5f176fb23696740f254fe6492c3f2a" &&
            hash != "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6")
            throw std::runtime_error("SDK stream guard requires verified ARM64 SDK v1.1 binary");
        g.original = reinterpret_cast<Parser>(original);
        g.streams.clear();
        g.errors = 0;
        g.fragmented = 0;
        g.owner = owner;
        return true;
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
}

void release_sdk_stream_guard(const void* owner) {
    auto& g = guard();
    std::lock_guard<std::mutex> lock(g.mutex);
    if (g.owner == owner) {
        g.owner = nullptr;
        g.original = nullptr;
        g.streams.clear();
    }
}

SdkStreamStats sdk_stream_stats() {
    auto& g = guard();
    std::lock_guard<std::mutex> lock(g.mutex);
    SdkStreamStats result{g.errors.load(), g.fragmented, 0};
    for (const auto& entry : g.streams)
        result.pending_bytes += entry.second.pending();
    return result;
}
}

extern "C" void guarded_sdk_parse(void* self, bool route, unsigned char* data, int size) {
    auto& g = guard();
    try {
        std::lock_guard<std::mutex> lock(g.mutex);
        if (g.errors.load())
            return;
        if (!g.owner || !g.original || size < 0 || size > 4096 || (!data && size)) {
            ++g.errors;
            return;
        }
        const auto key = std::make_pair(self, route);
        if (!g.streams.count(key) && g.streams.size() >= 8) {
            ++g.errors;
            return;
        }
        auto& stream = g.streams[key];
        if (!stream.feed(data, std::size_t(size), [&](uint8_t* bytes, std::size_t length) {
                g.original(self, route, bytes, int(length));
                return true;
            })) {
            ++g.errors;
            return;
        }
        if (stream.pending())
            ++g.fragmented;
    } catch (...) {
        ++g.errors;
    }
}
