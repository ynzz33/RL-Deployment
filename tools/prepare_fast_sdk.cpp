// 核对并准备指定 SDK 接收线程等待时间的候选副本。
#include "io/file_identity.hpp"
#include <array>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace direct::control;

int main(int argc, char** argv) {
    // 先核对原库摘要和预期位置，生成新副本后再次校验摘要。
    try {
        if (argc != 3) {
            std::cerr << "Usage: dm_sdk_prepare original_arm64_libdm_device.so new_libdm_device.so\n";
            return 2;
        }
        verify_sha256(argv[1], "4a73c8ec7d64342f0d0a1156d5102f519c5f176fb23696740f254fe6492c3f2a");
        std::ifstream source(argv[1], std::ios::binary);
        std::vector<char> bytes{std::istreambuf_iterator<char>(source), {}};
        if (bytes.size() != 117912)
            throw std::runtime_error("Unexpected ARM64 SDK size");
        const auto word = [&](std::size_t offset) {
            uint64_t value = 0;
            for (unsigned i = 0; i < 8; ++i)
                value |= uint64_t(uint8_t(bytes.at(offset + i))) << (8 * i);
            return value;
        };
        if (word(0x123b0) != 0 || word(0x123b8) != 100000000)
            throw std::runtime_error("Unexpected wait constants");
        for (unsigned i = 0; i < 8; ++i)
            bytes[0x123b8 + i] = char((uint64_t(100000) >> (8 * i)) & 255);
        std::unique_ptr<FILE, decltype(&std::fclose)> out(std::fopen(argv[2], "wbx"), &std::fclose);
        if (!out)
            throw std::runtime_error("Output must be a new file in an existing directory");
        if (std::fwrite(bytes.data(), 1, bytes.size(), out.get()) != bytes.size() ||
            std::fflush(out.get()) != 0)
            throw std::runtime_error("Cannot write patched SDK");
        out.reset();
        verify_sha256(argv[2], "bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6");
        std::cout << "100us SDK ready: " << argv[2] << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
