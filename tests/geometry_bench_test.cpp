// 离线验证几何台架生命周期与退出路径。
#include "runtime/geometry_bench.hpp"
#include "runtime/motor_frame_kind.hpp"
#include <vector>
#include <iostream>
#include <stdexcept>
using namespace direct::control;

namespace {
void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

struct Io : GeometryBenchIo {
    int64_t time = 1000000000, end = 0;
    unsigned enabled = 0, disabled = 0;
    int fail_at = -1, stop_at = -1, stale = -1;
    bool ack = true, foreign = false;
    Status rejected = Status::TransportFault;
    std::atomic<bool> stop{false};

    struct Tx {
        MotorFrame frame;
        bool after_stop;
    };

    std::vector<Tx> tx;

    FeedbackFrame poll() override {
        FeedbackFrame f;
        f.now_ns = time;
        f.motor_received_ns.fill(time);
        f.hip_position = {-0.81516f, 0.683004f, -0.858495f, 0.633245f};
        f.hips_enabled = ack && enabled == 15 && disabled == 0;
        f.motors_valid = ack && enabled == 15;
        for (unsigned i = 0; i < 4; ++i) {
            f.hip_status[i] = uint8_t(f.hips_enabled ? 1 : 0);
            if (!ack)
                f.motor_received_ns[i] = 1000000000;
        }
        if (stale >= 0 && enabled == 15 && disabled == 0)
            f.motor_received_ns[unsigned(stale)] = time - 200000001;
        f.transport_fault = foreign;
        return f;
    }

    int64_t now() const noexcept override {
        return time;
    }

    void wait_until(int64_t n) noexcept override {
        time = n;
    }

    void deadline(int64_t n) noexcept override {
        end = n;
    }

    bool record(const GeometryLegResult&, Status) noexcept override {
        return true;
    }

    bool disabled_confirmed() const noexcept override {
        return disabled == 15;
    }

    Status failure_status() const noexcept override {
        return rejected;
    }

    bool send(const MotorFrame& f) noexcept override {
        if (!withdrawal_frame(f) && stop.load()) {
            rejected = Status::Stopped;
            return false;
        }
        const auto n = int(tx.size());
        tx.push_back({f, stop.load()});
        if (n == stop_at)
            stop = true;
        for (unsigned i = 0; i < 4; ++i)
            if (f.id == direct::ChassisCalibration::hip_control_id[i] && f.bus == BusRole::Hips) {
                if (dm_state_frame(f, 0xfc))
                    enabled |= 1u << i;
                if (dm_state_frame(f, 0xfd))
                    disabled |= 1u << i;
            }
        return n != fail_at;
    }
};
}

int main() {
    try {
        {
            Io io;
            ChassisConfig cfg;
            cfg.geometry_pd.target_angle_center = -2.0f;
            check(cfg.geometry_pd.contains_angle(-2) && !cfg.geometry_pd.contains_angle(0),
                  "rear-angle target window");
            const auto r = run_geometry_bench(io, cfg, 0.23f, -2.0f, 1000000, 1000000, io.stop);
            check(r.confirmed && r.updates == 2 && r.disabled, "rear-angle geometry lifecycle");
        }
        {
            Io io;
            const auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(r.confirmed && r.updates == 8000 && r.enables == 4 && r.disabled && r.disables == 12,
                  "center lifecycle/timing/disable confirmation");
            for (const auto& t : io.tx)
                if (t.frame.bus == BusRole::Wheels)
                    check(t.frame.id == 0x200 && t.frame.data == std::array<uint8_t, 8>{},
                          "geometry bench drove wheels");
        }
        {
            Io io;
            io.ack = false;
            const auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(!r.confirmed && r.updates == 0 && r.disables == 12,
                  "missing enable feedback allowed geometry control");
        }
        for (int hip = 0; hip < 4; ++hip) {
            Io io;
            io.stale = hip;
            auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(r.updates == 0 && r.disables == 12, "stale hip allowed geometry control");
        }
        {
            Io io;
            io.foreign = true;
            auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(io.tx.empty() && r.enables == 0, "startup fault sent frames");
        }
        {
            Io io;
            io.stop_at = 10;
            auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(r.reason == Status::Stopped && r.disables >= 12 && r.disabled, "stop did not withdraw");
            for (const auto& t : io.tx)
                check(!t.after_stop || withdrawal_frame(t.frame), "nonzero after stop");
        }
        {
            Io io;
            io.fail_at = 10;
            auto r = run_geometry_bench(io, {}, 0.23f, 0, 3000000000LL, 5000000000LL, io.stop);
            check(r.reason == Status::TransportFault && r.disables >= 12, "send failure did not withdraw");
        }
        {
            Io io;
            const std::vector<GeometryTarget> targets{{0.23f, 0}, {0.18f, 0}, {0.28f, 0}, {0.23f, 0}};
            auto r = run_geometry_sequence(io, {}, targets, 1000000, 1000000, io.stop);
            check(r.updates == 8 && r.disabled, "continuous bounded waypoint sequence");
        }
        std::cout
            << "PASS geometry bench enable confirmation, 200ms per hip, bounded hold/sequence, stop/failure withdrawal and wheels zero\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
