// 验证 SDK 记录跨 USB 数据块的拼接与边界。
#include "io/can/sdk_stream_assembler.hpp"
#include <vector>
#include <iostream>
#include <stdexcept>
#include <cstring>
using Bytes = std::vector<uint8_t>;

void check(bool ok, const char* what) {
    if (!ok)
        throw std::runtime_error(what);
}

Bytes record(unsigned dlc, unsigned channel, unsigned sequence) {
    static constexpr unsigned lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    Bytes b(16 + lengths[dlc]);
    b[0] = uint8_t(sequence);
    b[1] = 2;
    b[12] = uint8_t(channel);
    b[13] = uint8_t((dlc << 4) | (dlc > 8 ? 5 : 0));
    for (unsigned i = 16; i < b.size(); ++i)
        b[i] = uint8_t(i + sequence);
    return b;
}

void exercise(const Bytes& input, std::size_t chunk) {
    direct::io::SdkStreamAssembler stream;
    Bytes got;
    auto sink = [&](uint8_t* data, std::size_t size) {
        // 复现原 SDK 的边界假设及 4096 字节清空行为。
        std::size_t offset = 0;
        static constexpr unsigned lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
        while (offset < size) {
            check(size - offset >= 16, "partial header reached vendor");
            auto length = 16 + lengths[data[offset + 13] >> 4];
            check(size - offset >= length, "partial payload reached vendor");
            offset += length;
        }
        got.insert(got.end(), data, data + size);
        std::memset(data, 0, 4096);
        return true;
    };
    for (std::size_t off = 0; off < input.size(); off += chunk)
        check(stream.feed(input.data() + off, std::min(chunk, input.size() - off), sink), "feed failed");
    check(stream.pending() == 0 && got == input, "reassembled bytes changed or missing");
}

int main() {
    try {
        Bytes classic;
        for (unsigned i = 0; i < 800; ++i) {
            auto r = record(8, 1, i);
            classic.insert(classic.end(), r.begin(), r.end());
        }
        // 复现 4096 不能整除 24 的分块情况，包含末尾不完整 USB 数据块。
        exercise(classic, 4096);
        Bytes mixed;
        for (unsigned i = 0; i < 80; ++i) {
            auto r = record(i % 16, i % 2, i);
            mixed.insert(mixed.end(), r.begin(), r.end());
        }
        for (unsigned chunk = 1; chunk <= 4096; ++chunk)
            exercise(mixed, chunk);
        direct::io::SdkStreamAssembler a, b;
        Bytes out_a, out_b;
        auto ra = record(8, 0, 9), rb = record(15, 1, 17);
        auto sa = [&](uint8_t* p, std::size_t n) {
            out_a.insert(out_a.end(), p, p + n);
            return true;
        };
        auto sb = [&](uint8_t* p, std::size_t n) {
            out_b.insert(out_b.end(), p, p + n);
            return true;
        };
        check(a.feed(ra.data(), 7, sa) && b.feed(rb.data(), 12, sb), "independent partial streams");
        check(out_a.empty() && out_b.empty(), "partial emitted early");
        check(a.feed(ra.data() + 7, ra.size() - 7, sa) && b.feed(rb.data() + 12, rb.size() - 12, sb) &&
                  out_a == ra && out_b == rb,
              "streams crossed");
        check(!a.feed(nullptr, 1, sa) && !a.feed(ra.data(), 4097, sa), "invalid input accepted");
        auto bad = record(8, 84, 0);
        bad[13] |= 4;
        Bytes preserved;
        check(a.feed(bad.data(),
                     bad.size(),
                     [&](uint8_t* p, std::size_t n) {
                         preserved.assign(p, p + n);
                         return true;
                     }) &&
                  preserved == bad,
              "invalid CAN flags silently repaired");
        direct::io::SdkStreamAssembler failed;
        check(!failed.feed(ra.data(),
                           ra.size(),
                           [](uint8_t*, std::size_t) {
                               return false;
                           }),
              "sink failure hidden");
        std::cout
            << "PASS USB chunks 1..4096, all DLCs, mixed classic/FD, independent streams, padded vendor buffers, errors and unchanged invalid fields\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
