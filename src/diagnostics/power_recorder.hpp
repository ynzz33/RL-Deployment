#pragma once
#include <atomic>
#include <filesystem>
#include <string>
#include <thread>

namespace direct::control {
// 单独记录主机电源和 CPU；根目录参数用于离线模拟 sysfs 和 procfs。
class PowerRecorder {
public:
    explicit PowerRecorder(const std::string& control_log, const std::filesystem::path& root = "/",
                           const std::atomic<bool>* recording = nullptr) noexcept;
    ~PowerRecorder();
    PowerRecorder(const PowerRecorder&) = delete;
    PowerRecorder& operator=(const PowerRecorder&) = delete;

private:
    std::atomic<bool> stop_{false};
    std::thread worker_;
};
}
