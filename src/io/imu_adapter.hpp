#pragma once
#include <filesystem>
#include <fstream>
#include <string>

namespace direct {
// 仅绑定实测过的 HI229 转接器。启动、重连和波特率回读共用一份身份判定。
inline bool is_imu_cp2102n(const std::filesystem::path& device) {
    const auto matches = [&](const char* name, const char* expected) {
        std::string value;
        return (std::ifstream(device / name) >> value) && value == expected;
    };
    return matches("idVendor", "10c4") && matches("idProduct", "ea60") &&
           matches("serial", "1e2f3af252cdf011921e81c5e9520995");
}
}
