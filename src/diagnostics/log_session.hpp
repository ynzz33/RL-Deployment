#pragma once
#include "recording_stats.hpp"
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace direct::control {
// 实车在首条 RL 记录时创建，排空后收尾；残留 .partial.json 表示会话未完成收尾。
class LogSession {
public:
    // csv 为日志路径，entry/arguments 记录入口及启动参数。
    LogSession(const std::string& csv, const std::string& entry, std::vector<std::string> arguments = {});
    LogSession(const LogSession&) = delete;
    LogSession& operator=(const LogSession&) = delete;
    // 按周期刷新 file；force 为 true 时立即执行。
    void sync(std::FILE* file, bool force = false);
    // 根据统计、控制结果和 reason 收尾，返回会话记录是否完整。
    bool finish(const RecordingStats&, bool control_ok, const std::string& reason);

    const std::filesystem::path& partial_path() const noexcept {
        return partial_;
    }

    const std::filesystem::path& final_path() const noexcept {
        return final_;
    }

private:
    void document(bool final, const RecordingStats&, bool control_ok, const std::string& reason);
    std::filesystem::path partial_, final_;
    std::string csv_, entry_, boot_id_;
    std::vector<std::string> arguments_;
    int64_t started_ns_ = 0, wall_started_ns_ = 0;
    uint64_t pid_ = 0;
    bool closed_ = false, complete_ = false;
    std::chrono::steady_clock::time_point last_sync_;
};
}
