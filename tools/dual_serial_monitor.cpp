// 独立验证 IMU/遥控接收及重连时序，仅打开两路串口。
#include "dr16.hpp"
#include "hi229.hpp"
#include "io/serial_receive_lane.hpp"

#include <algorithm>
#include <csignal>
#ifdef DIRECT_DUAL_SERIAL_PTY_TEST
#include <filesystem>
#endif
#include <iostream>
#include <stdexcept>
#include <sys/stat.h>

using namespace direct;
using namespace direct::control;

namespace {
volatile std::sig_atomic_t running = 1;

void stop(int) { running = 0; }

std::string serial_node(const std::string& path) {
    struct stat identity{};
    if (stat(path.c_str(), &identity) != 0 || !S_ISCHR(identity.st_mode))
        return {};
    return std::to_string(identity.st_dev) + ":" + std::to_string(identity.st_ino) + ":" +
           std::to_string(identity.st_rdev) + ":" + std::to_string(identity.st_ctim.tv_sec) + ":" +
           std::to_string(identity.st_ctim.tv_nsec);
}

struct Counts {
    uint64_t frames = 0, resets = 0;
    int64_t last_ns = -1, max_gap_ns = 0;
};

template <class Lane> void drain(Lane& lane, const char* role, Counts& counts) {
    using Event = typename Lane::Event;
    Event event{};
    for (unsigned n = 0; n < 512 && lane.pop(event); ++n) {
        if (event.kind == Event::Kind::Reset) {
            ++counts.resets;
            counts.last_ns = -1;
            continue;
        }
        ++counts.frames;
        if (event.node_seen_ns >= 0) {
            std::cout << "first_frame role=" << role << " generation=" << event.generation
                      << " node_seen_ns=" << event.node_seen_ns << " frame_ns=" << event.received_ns
                      << " observed_to_frame_ms=" << (event.received_ns - event.node_seen_ns) / 1e6 << std::endl;
        }
        if (counts.last_ns >= 0)
            counts.max_gap_ns = std::max(counts.max_gap_ns, event.received_ns - counts.last_ns);
        counts.last_ns = event.received_ns;
    }
}

bool report(const char* role, const SerialLaneStats& stats, const Counts& counts) {
    std::cout << "role=" << role << " state=" << static_cast<int>(stats.state) << " frames=" << counts.frames
              << " within_session_max_gap_ms=" << counts.max_gap_ns / 1e6 << " resets=" << counts.resets
              << " open_attempts=" << stats.attempts << " open_errors=" << stats.open_errors
              << " read_errors=" << stats.read_errors << " dropped=" << stats.dropped
              << " worker_failed=" << stats.worker_failed << std::endl;
    return stats.state == ReceiveLinkState::Ready && !stats.dropped && !stats.worker_failed;
}
}

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "用法: dual_serial_monitor IMU设备路径 RC设备路径 秒数\n";
        return 2;
    }
    try {
        const std::string imu_path = argv[1], rc_path = argv[2];
        const auto imu_node = serial_node(imu_path), rc_node = serial_node(rc_path);
        if (imu_path.empty() || rc_path.empty() || imu_path == rc_path || (!imu_node.empty() && imu_node == rc_node))
            throw std::invalid_argument("IMU 和遥控必须使用不同设备");
        std::size_t consumed = 0;
        const auto seconds = std::stoul(argv[3], &consumed);
        if (consumed != std::string(argv[3]).size() || seconds < 1 || seconds > 300)
            throw std::invalid_argument("时长须在 1～300 秒");
        bool rc_even_parity = true;
#ifdef DIRECT_DUAL_SERIAL_PTY_TEST
        // Linux PTY 会清除 PARENB。只在虚拟端口测试里使用 8N1。
        for (const auto& path : {imu_path, rc_path}) {
            if (std::filesystem::canonical(path).parent_path() != "/dev/pts")
                throw std::invalid_argument("此构建仅允许 /dev/pts 虚拟串口");
        }
        rc_even_parity = false;
#endif
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        SerialReceiveLane<Hi229, ImuSample> imu({imu_path, 921600, false, 200000000}, serial_node);
        SerialReceiveLane<Dr16, Dr16Sample> rc({rc_path, 100000, rc_even_parity, 200000000}, serial_node);
        Counts ic{}, rc_counts{};
        const auto end = serial_monotonic_ns() + int64_t(seconds) * 1000000000;
        while (running && serial_monotonic_ns() < end) {
            drain(imu, "imu", ic);
            drain(rc, "rc", rc_counts);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        drain(imu, "imu", ic);
        drain(rc, "rc", rc_counts);
        const auto imu_ok = report("imu", imu.stats(), ic);
        const auto rc_ok = report("rc", rc.stats(), rc_counts);
        return imu_ok && rc_ok ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
