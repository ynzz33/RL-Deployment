#pragma once
#include "io/can/reject_queue.hpp"
#include <algorithm>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace direct::control {
// 仅日志线程写文件。接收端入队前已有单调时间，不能用写盘时刻代替。
class CanRejectLog {
public:
    CanRejectLog() = default;
    explicit CanRejectLog(const std::string& log) { open(log); }
    void open(const std::string& log) {
        file_.reset(std::fopen((log + ".can_reject.csv").c_str(), "wx"));
        if (!file_ || std::fputs("seq,rx_ns,kernel_realtime_ns,timestamp_valid,role,can_id,reason,"
                                "length,fd,brs,esi,extended,remote,error,payload_hex,queue_dropped\n",
                                file_.get()) < 0 || std::fflush(file_.get()))
            throw std::runtime_error("Cannot initialize CAN reject log");
    }
    CanRejectQueue queue;

    void drain(unsigned limit = 64) {
        if (!file_)
            return;
        static constexpr const char* names[] = {"format", "timestamp_missing", "timestamp_invalid", "error_frame", "esi"};
        CanReject e;
        bool changed = false;
        auto* f = file_.get();
        while (limit-- && queue.pop(e)) {
            const auto& v = e.frame;
            std::fprintf(f,"%llu,%lld,%lld,%u,%s,0x%X,%s,%u,%u,%u,%u,%u,%u,%u,",
                         (unsigned long long)e.sequence,(long long)v.host_monotonic_ns,
                         (long long)v.kernel_realtime_ns,unsigned(v.kernel_timestamp_valid),
                         e.role == 0 ? "hip" : "wheel",unsigned(v.id),names[unsigned(e.reason)],
                         unsigned(v.length),unsigned(v.can_fd),unsigned(v.brs),unsigned(v.error_state_indicator),
                         unsigned(v.extended),unsigned(v.remote),unsigned(v.error));
            if (!v.remote)
                for (unsigned i=0; i<std::min<std::size_t>(v.data.size(),v.length); ++i)
                    std::fprintf(f,"%02x",unsigned(v.data[i]));
            std::fprintf(f,",%llu\n",(unsigned long long)queue.dropped());
            changed=true;
        }
        if (changed && (std::fflush(f) || std::ferror(f)))
            throw std::runtime_error("CAN reject log write failed");
    }

private:
    std::unique_ptr<FILE,decltype(&std::fclose)> file_{nullptr, &std::fclose};
};
}
