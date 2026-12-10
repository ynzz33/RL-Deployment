#include "io/serial_receive_lane.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>

using namespace direct::control;
using namespace std::chrono_literals;

namespace {
struct SimulatedDevice {
    std::atomic<unsigned> node{1};
    std::atomic<bool> fail_read{false}, stall_open{false}, blocked{false};
};

std::array<SimulatedDevice, 2> devices;

std::string identify(const std::string& path) {
    const auto node = devices[path == "imu" ? 0 : 1].node.load();
    return node ? std::to_string(node) : std::string{};
}

struct Sample { uint8_t value; };

struct Decoder {
    void reset() {}
    void feed(const uint8_t* data, std::size_t, const std::function<void(const Sample&)>& accept) {
        accept(Sample{data[0]});
    }
};

struct BlockingPort {
    bool open(const std::string& path, unsigned, bool, std::string&) {
        device = &devices[path == "imu" ? 0 : 1];
        if (device->stall_open.exchange(false)) {
            device->blocked = true;
            std::this_thread::sleep_for(3s);
            device->blocked = false;
            return false;
        }
        return true;
    }

    long read(uint8_t* data, std::size_t, int, std::string&) {
        if (device->fail_read.exchange(false))
            return -1;
        const auto now = serial_monotonic_ns();
        if (now < next_frame)
            return 0;
        next_frame = now + 2000000;
        data[0] = 1;
        return 1;
    }

    void close() {}
    SimulatedDevice* device = nullptr;
    int64_t next_frame = 0;
};

using Lane = SerialReceiveLane<Decoder, Sample, BlockingPort>;

struct Observed {
    uint64_t frames = 0, generation = 0, resets = 0;
    int64_t last_ns = -1, max_gap_ns = 0, startup_ns = -1;

    void consume(Lane& lane) {
        Lane::Event event{};
        while (lane.pop(event)) {
            if (event.kind == Lane::Event::Kind::Reset) {
                ++resets;
                last_ns = -1;
                continue;
            }
            generation = event.generation;
            ++frames;
            if (last_ns >= 0)
                max_gap_ns = std::max(max_gap_ns, event.received_ns - last_ns);
            last_ns = event.received_ns;
            if (event.node_seen_ns >= 0)
                startup_ns = event.received_ns - event.node_seen_ns;
        }
    }
};

void require(bool passed, const char* what) {
    if (!passed)
        throw std::runtime_error(what);
}

void compare(unsigned stalled_index) {
    for (auto& node : devices) {
        node.node = 1;
        node.fail_read = false;
        node.stall_open = false;
        node.blocked = false;
    }
    Lane imu({"imu", 921600, false, 200000000}, identify);
    Lane rc({"rc", 100000, true, 200000000}, identify);
    const std::array<Lane*, 2> lanes{&imu, &rc};
    std::array<Observed, 2> observations;
    const auto wait_for = [&](std::chrono::milliseconds seconds, auto predicate) {
        const auto deadline = std::chrono::steady_clock::now() + seconds;
        do {
            observations[0].consume(imu);
            observations[1].consume(rc);
            if (predicate())
                return;
            std::this_thread::sleep_for(1ms);
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("timed out waiting for receive event");
    };

    wait_for(500ms, [&] { return observations[0].frames > 0 && observations[1].frames > 0; });
    auto& fault = devices[stalled_index];
    auto& affected = observations[stalled_index];
    auto& healthy = observations[1 - stalled_index];
    const auto old_generation = affected.generation;
    fault.stall_open = true;
    fault.fail_read = true;
    fault.node = 2;
    wait_for(500ms, [&] { return fault.blocked.load() && affected.resets > 0; });
    const auto before = healthy.frames;
    wait_for(3500ms, [&] { return !fault.blocked.load() && lanes[stalled_index]->stats().open_errors == 1; });
    require(healthy.frames >= before + 100, "peer lane stopped receiving during blocked open");
    require(healthy.max_gap_ns < 200000000 && healthy.resets == 0, "peer lane lost its feedback deadline");

    const auto reappeared = serial_monotonic_ns();
    fault.node = 3;
    wait_for(300ms, [&] { return affected.last_ns >= reappeared && affected.generation > old_generation; });
    require(affected.startup_ns >= 0, "missing new-device to first-frame timing");
    require(imu.stats().dropped == 0 && rc.stats().dropped == 0, "queue lost received frames");
    std::cout << "PASS stalled=" << (stalled_index == 0 ? "imu" : "rc")
              << " peer_frames_during_3s=" << (healthy.frames - before)
              << " peer_max_gap_ms=" << healthy.max_gap_ns / 1e6
              << " new_node_to_first_frame_ms=" << (affected.last_ns - reappeared) / 1e6 << '\n';
}
}

int main() {
    try {
        compare(0);
        compare(1);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
