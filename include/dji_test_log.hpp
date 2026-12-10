#pragma once
// 回调只入有界队列，主线程周期落盘。SDK时间戳保留原始值。
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace dji_test {
inline int64_t ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

inline bool number(const char* s, int base, long& value) {
    errno = 0;
    char* end = nullptr;
    value = std::strtol(s, &end, base);
    return s[0] && end && !*end && errno != ERANGE;
}

inline int signed_be(const uint8_t* p) {
    unsigned v = (unsigned(p[0]) << 8) | p[1];
    return v < 32768u ? int(v) : int(v) - 65536;
}

struct Record {
    int64_t begin = 0, end = 0;
    uint64_t sdk = 0;
    char kind = 'R'; // R反馈 T电流提交 Z零电流提交 E SDK错误
    unsigned phase = 0, id = 0;
    bool accepted = false;
    std::array<uint8_t, 8> bytes{};
};

class Queue {
    std::mutex mutex_;
    std::array<Record, 8192> queue_{};
    size_t head_ = 0, size_ = 0;
    unsigned dropped_ = 0;

public:
    void push(const Record& r) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (size_ == queue_.size()) {
            ++dropped_;
            return;
        }
        queue_[(head_ + size_) % queue_.size()] = r;
        ++size_;
    }

    std::vector<Record> take() {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Record> out;
        out.reserve(size_);
        while (size_) {
            out.push_back(queue_[head_]);
            head_ = (head_ + 1) % queue_.size();
            --size_;
        }
        return out;
    }

    unsigned dropped() {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }
};

class Csv {
    FILE* file_ = nullptr;
    bool good_ = false;

public:
    explicit Csv(const char* path) {
        file_ = std::fopen(path, "wx"); // 独占创建，不覆盖已有记录
        if (file_)
            good_ =
                std::fprintf(
                    file_,
                    "kind,phase,host_begin_ns,host_end_ns,sdk_timestamp_raw,can_id,accepted,encoder,rpm,current_raw,temperature,b0,b1,b2,b3,b4,b5,b6,b7\n") >
                    0 &&
                std::fflush(file_) == 0;
    }

    ~Csv() {
        if (file_)
            std::fclose(file_);
    }

    bool good() const {
        return good_;
    }

    void write(const Record& r) {
        if (!good_)
            return;
        if (std::fprintf(file_,
                         "%c,%u,%lld,%lld,%llu,%u,%u,",
                         r.kind,
                         r.phase,
                         static_cast<long long>(r.begin),
                         static_cast<long long>(r.end),
                         static_cast<unsigned long long>(r.sdk),
                         r.id,
                         unsigned(r.accepted)) < 0) {
            good_ = false;
            return;
        }
        int result;
        if (r.kind == 'R')
            result = std::fprintf(file_,
                                  "%u,%d,%d,%u",
                                  (unsigned(r.bytes[0]) << 8) | r.bytes[1],
                                  signed_be(&r.bytes[2]),
                                  signed_be(&r.bytes[4]),
                                  unsigned(r.bytes[6]));
        else
            result = std::fprintf(file_, ",,,");
        if (result < 0)
            good_ = false;
        for (auto b : r.bytes)
            if (std::fprintf(file_, ",%u", unsigned(b)) < 0)
                good_ = false;
        if (std::fprintf(file_, "\n") < 0)
            good_ = false;
    }

    void drain(Queue& queue) {
        for (const auto& r : queue.take())
            write(r);
        flush();
    }

    void flush() {
        if (file_ && std::fflush(file_) != 0)
            good_ = false;
    }
};
}
