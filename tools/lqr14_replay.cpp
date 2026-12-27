// MATLAB R3 与 J1 数值对照，独立于设备和电机输出。
#include "control/lqr/lqr14_normal.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace direct::control::lqr14;

template <typename T> void read(std::istream& f, T& value) {
    if (!f.read(reinterpret_cast<char*>(&value), sizeof(value)))
        throw std::runtime_error("Truncated shadow vectors");
}

using Row = std::array<double, 58>;

template <std::size_t N> Input decode(const std::array<double, N>& v) {
    Input in;
    std::copy_n(v.begin(), 14, in.x.begin());
    std::copy_n(v.begin() + 14, 2, in.length.begin());
    std::copy_n(v.begin() + 16, 2, in.reference.begin());
    std::copy_n(v.begin() + 18, 2, in.rate.begin());
    in.speed = v[20];
    in.yawRate = v[21];
    in.lengthCommand = v[22];
    std::copy_n(v.begin() + 23, 4, in.forceMap.begin());
    std::copy_n(v.begin() + 27, 4, in.torqueMap.begin());
    std::copy_n(v.begin() + 31, 4, in.spring.begin());
    std::copy_n(v.begin() + 35, 4, in.gravity.begin());
    return in;
}

struct Check {
    uint32_t segment = 0, tick = 0;
    uint64_t drive = 0, brake = 0, hold = 0;
    double virtualMax = 0, forceMax = 0, wheelMax = 0, hipMax = 0, memoryMax = 0;

    void compare(double actual, double expected, double& maximum, const char* name) const {
        const double delta = std::abs(actual - expected);
        if (!std::isfinite(delta) || delta > 1e-8) {
            std::cerr << std::setprecision(17) << "segment=" << segment << " tick=" << tick << ' ' << name
                      << " expected=" << expected << " actual=" << actual << '\n';
            throw std::runtime_error("MATLAB and C++ disagree");
        }
        maximum = std::max(maximum, delta);
    }

    void verify(const Prediction& y, const Row& v) {
        const auto phase = v[20] != 0 ? Phase::Drive : v[51] == 1 ? Phase::Hold : Phase::Brake;
        if (y.phase != phase || y.outsideGrid)
            throw std::runtime_error("Unexpected shadow phase or grid at segment " + std::to_string(segment) +
                                     " tick " + std::to_string(tick));
        for (unsigned i = 0; i < 6; ++i)
            compare(y.raw[i], v[39 + i], i < 4 ? virtualMax : forceMax, "raw");
        for (unsigned i = 0; i < 2; ++i)
            compare(y.wheels[i], v[45 + i], wheelMax, "wheel");
        for (unsigned i = 0; i < 4; ++i)
            compare(y.hips[i], v[47 + i], hipMax, "hip");
        if (phase == Phase::Drive) {
            ++drive;
        } else {
            phase == Phase::Hold ? ++hold : ++brake;
            compare(y.relative, v[52], memoryMax, "relative");
            compare(y.integral, v[53], memoryMax, "integral");
            compare(y.positionError, v[54], memoryMax, "position_error");
            compare(y.velocityError, v[55], memoryMax, "velocity_error");
            compare(y.speedCap, v[56], memoryMax, "speed_cap");
            compare(y.fraction, v[57], memoryMax, "fraction");
        }
    }
};
} // namespace

int main(int argc, char** argv) {
    try {
        using Clock = std::chrono::steady_clock;
        if (argc != 3)
            throw std::invalid_argument("usage: lqr14_replay gain.bin vectors.bin");
        std::ifstream model(argv[1], std::ios::binary), vectors(argv[2], std::ios::binary);
        Bank bank(model);
        Shadow shadow(bank);
        char magic[8];
        uint32_t id, count, width;
        read(vectors, magic);
        read(vectors, id);
        read(vectors, count);
        read(vectors, width);
        if (bank.joint()) {
            if (std::memcmp(magic, "WL14VJ02", 8) || id != bank.id() || count != 2 || width != 70)
                throw std::runtime_error("Mismatched J1 model / vectors");
            Check c;
            std::vector<int64_t> elapsed;
            for (uint32_t k = 0; k < count; ++k) {
                uint32_t n;
                read(vectors, n);
                if (n != (k ? 318u : 37968u))
                    throw std::runtime_error("Incomplete J1 trace");
                Longitudinal longitudinal;
                for (uint32_t i = 0; i < n; ++i) {
                    std::array<double, 70> v;
                    read(vectors, v);
                    auto in = decode(v);
                    std::copy_n(v.begin() + 39, 14, in.target.begin());
                    std::copy_n(v.begin() + 53, 2, in.support.begin());
                    in.guardActive = true;
                    in.yawLimit = v[55];
                    const auto start = Clock::now();
                    longitudinal.prepare(in);
                    const auto y = shadow.step(in);
                    elapsed.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count());
                    if (static_cast<unsigned>(y.phase) != v[69] || std::abs(in.velocityWeight - v[68]) > 1e-12 ||
                        std::abs(in.x[0] - v[0]) > 1e-10 || in.target[0] != 0 || y.blend != 0 || y.integral != 0)
                        throw std::runtime_error("J1 unexpected phase or extra control");
                    c.segment = k + 1;
                    c.tick = i + 1;
                    for (unsigned j = 0; j < 6; ++j)
                        c.compare(y.raw[j], v[56 + j], j < 4 ? c.virtualMax : c.forceMax, "J1 raw");
                    for (unsigned j = 0; j < 2; ++j)
                        c.compare(y.wheels[j], v[62 + j], c.wheelMax, "J1 wheel");
                    for (unsigned j = 0; j < 4; ++j)
                        c.compare(y.hips[j], v[64 + j], c.hipMax, "J1 hip");
                }
            }
            if (vectors.peek() != std::char_traits<char>::eof())
                throw std::runtime_error("Trailing J1 data");
            std::sort(elapsed.begin(), elapsed.end());
            std::cout << "joint14-J1 CRC32=" << std::hex << bank.id() << std::dec
                      << " ticks=" << elapsed.size() << " max_abs raw_Nm=" << c.virtualMax
                      << " force_N=" << c.forceMax << " hip_Nm=" << c.hipMax << " wheel_Nm=" << c.wheelMax
                      << " step_p99_ns=" << elapsed[elapsed.size() * 99 / 100] << " max_ns=" << elapsed.back() << '\n';
            return 0;
        }
        if (std::memcmp(magic, "WL14T001", 8) || id != bank.id() || !count || width != Row{}.size())
            throw std::runtime_error("Mismatched model / vector format");
        Check check;
        std::vector<int64_t> ns;
        for (uint32_t k = 0; k < count; ++k) {
            uint32_t size;
            read(vectors, size);
            if (!size)
                throw std::runtime_error("Empty scenario");
            shadow.reset();
            for (uint32_t i = 0; i < size; ++i) {
                Row row;
                read(vectors, row);
                const auto input = decode(row);
                const auto start = Clock::now();
                const auto prediction = shadow.step(input);
                const auto end = Clock::now();
                check.segment = k + 1;
                check.tick = i + 1;
                check.verify(prediction, row);
                ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
            }
        }
        if (vectors.peek() != std::char_traits<char>::eof() || !check.drive || !check.brake || !check.hold)
            throw std::runtime_error("Trailing data or incomplete phase coverage");
        std::sort(ns.begin(), ns.end());
        std::cout << "R3 CRC32=" << std::hex << bank.id() << std::dec << " segments=" << count
                  << " ticks=" << ns.size() << " drive=" << check.drive << " brake=" << check.brake
                  << " hold=" << check.hold << "\nmax_abs virtual_Nm=" << check.virtualMax
                  << " force_N=" << check.forceMax << " wheel_Nm=" << check.wheelMax
                  << " hip_Nm=" << check.hipMax << " stop_fields=" << check.memoryMax
                  << "\nstep_only_ns p50=" << ns[ns.size() / 2] << " p99=" << ns[ns.size() * 99 / 100]
                  << " p999=" << ns[ns.size() * 999 / 1000] << " max=" << ns.back()
                  << " at_least_1ms=" << ns.end() - std::lower_bound(ns.begin(), ns.end(), 1000000) << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
