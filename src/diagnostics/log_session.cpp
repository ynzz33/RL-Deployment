// 管理日志会话清单、周期落盘和最终完整性状态。
#include "log_session.hpp"
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <cerrno>
#include <cstring>
#ifdef _WIN32
#include <io.h>
#include <process.h>
#else
#include <unistd.h>
#endif
#ifndef DIRECT_BUILD_SOURCE_SHA256
#define DIRECT_BUILD_SOURCE_SHA256 "not-recorded"
#endif
namespace direct::control {
namespace {
int64_t monotonic_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string json_quote(const std::string& text) {
    constexpr char digits[] = "0123456789abcdef";
    std::string result = "\"";
    for (unsigned char c : text) {
        if (c == '"' || c == '\\') {
            result += '\\';
            result += char(c);
        } else if (c < 32) {
            result += "\\u00";
            result += digits[c >> 4];
            result += digits[c & 15];
        } else
            result += char(c);
    }
    return result + '"';
}

void durable_flush(std::FILE* file) {
    if (std::fflush(file) != 0)
        throw std::runtime_error("log fflush failed");
#ifdef _WIN32
    const int result = _commit(_fileno(file));
#else
    const int result = ::fsync(::fileno(file));
#endif
    if (result != 0)
        throw std::runtime_error(std::string("log file sync failed: ") + std::strerror(errno));
}
}

LogSession::LogSession(const std::string& csv, const std::string& entry, std::vector<std::string> arguments)
    : partial_(csv + ".session.partial.json"), final_(csv + ".session.json"), csv_(csv), entry_(entry),
      arguments_(std::move(arguments)), started_ns_(monotonic_ns()),
      wall_started_ns_(std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count()),
      last_sync_(std::chrono::steady_clock::now()) {
    if (std::filesystem::exists(csv) || std::filesystem::exists(final_))
        throw std::runtime_error("log/session already exists; use a new log path");
#ifdef _WIN32
    pid_ = uint64_t(_getpid());
#else
    pid_ = uint64_t(::getpid());
    std::ifstream boot("/proc/sys/kernel/random/boot_id");
    std::getline(boot, boot_id_);
#endif
    document(false, {}, false, "not_finalized");
}

void LogSession::document(bool final,
                          const RecordingStats& stats,
                          bool control_ok,
                          const std::string& reason) {
    std::ostringstream data;
    data << "{\n\"schema\":\"chassis-log-session-v1\",\n\"entrypoint\":" << json_quote(entry_)
         << ",\n\"csv\":" << json_quote(csv_)
         << ",\n\"build_source_sha256\":" << json_quote(DIRECT_BUILD_SOURCE_SHA256) << ",\n\"pid\":" << pid_
         << ",\n\"boot_id\":" << (boot_id_.empty() ? "null" : json_quote(boot_id_))
         << ",\n\"started_monotonic_ns\":" << started_ns_ << ",\n\"started_unix_ns\":" << wall_started_ns_
         << ",\n\"ended_monotonic_ns\":" << (final ? std::to_string(monotonic_ns()) : "null")
         << ",\n\"normal_exit\":" << (final ? "true" : "false")
         << ",\n\"run_ok\":" << (control_ok ? "true" : "false")
         << ",\n\"complete\":" << (final && stats.complete() ? "true" : "false")
         << ",\n\"reason\":" << json_quote(reason)
         << ",\n\"sync_period_ms\":1000,\n\"attempted\":" << stats.attempted
         << ",\n\"accepted\":" << stats.accepted << ",\n\"written\":" << stats.written
         << ",\n\"dropped\":" << stats.dropped << ",\n\"write_errors\":" << stats.write_errors
         << ",\n\"rejected_after_stop\":" << stats.rejected_after_stop << ",\n\"arguments\":[";
    for (std::size_t i = 0; i < arguments_.size(); ++i) {
        if (i)
            data << ',';
        data << json_quote(arguments_[i]);
    }
    data
        << "],\n\"submission_trace_fields\":[\"bus\",\"can_id\",\"kind\",\"accepted\",\"detail_available\",\"driver_attempted\",\"reason\",\"status\",\"begin_ns\",\"end_ns\"]\n}\n";
    std::FILE* file = std::fopen(partial_.string().c_str(), final ? "wb" : "wx");
    if (!file)
        throw std::runtime_error("cannot create/update log session metadata");
    try {
        const auto bytes = data.str();
        if (std::fwrite(bytes.data(), 1, bytes.size(), file) != bytes.size())
            throw std::runtime_error("session metadata write failed");
        durable_flush(file);
    } catch (...) {
        std::fclose(file);
        throw;
    }
    if (std::fclose(file) != 0)
        throw std::runtime_error("session metadata close failed");
}

void LogSession::sync(std::FILE* file, bool force) {
    const auto now = std::chrono::steady_clock::now();
    if (!force && now - last_sync_ < std::chrono::seconds(1))
        return;
    durable_flush(file);
    last_sync_ = now;
}

bool LogSession::finish(const RecordingStats& stats, bool control_ok, const std::string& reason) {
    if (closed_)
        return complete_;
    if (std::filesystem::exists(final_))
        throw std::runtime_error("final session metadata already exists");
    document(true, stats, control_ok, reason);
    std::filesystem::rename(partial_, final_);
    closed_ = true;
    complete_ = stats.complete();
    return complete_;
}
}
