#include "power_recorder.hpp"
#include <array>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#ifdef __linux__
#include <pthread.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#endif

namespace direct::control {
namespace {
using Path = std::filesystem::path;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

long long stamp() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

std::string token(const Path& path) {
    std::ifstream file(path);
    std::string text;
    file >> text;
    return text;
}

// 无法读取时保留空列，不能把读失败记成电压跌到 0。
std::optional<long long> number(const Path& path) {
    long long result;
    if (!path.empty() && std::ifstream(path) >> result)
        return result;
    return {};
}

std::string column(std::optional<long long> v) {
    return v ? std::to_string(*v) : "";
}

struct Rail {
    Path voltage, current;
    unsigned matches = 0;

    void bind(const Path& dir, const std::string& channel) {
        if (++matches == 1) {
            voltage = dir / ("in" + channel + "_input");
            current = dir / ("curr" + channel + "_input");
        } else {
            voltage.clear();
            current.clear();
        }
    }
};

struct Reading {
    std::optional<long long> mv, ma;

    explicit Reading(const Rail& rail) : mv(number(rail.voltage)), ma(number(rail.current)) {}

    void write(std::ostream& row) const {
        row << ',' << column(mv) << ',' << column(ma) << ',';
        if (mv && ma)
            row << double(*mv) * double(*ma) / 1000.0;
    }
};

struct Sensors {
    Rail module, compute, soc;
    std::array<Path, 3> events;
    std::string update_ms, samples;

    explicit Sensors(const Path& root) {
        std::error_code ec;
        unsigned monitors = 0;
        for (const auto& entry : std::filesystem::directory_iterator(root / "sys/class/hwmon", ec)) {
            const auto dir = entry.path();
            for (int i = 1; i <= 3; ++i) {
                auto channel = std::to_string(i);
                const auto label = token(dir / ("in" + channel + "_label"));
                if (label == "VDD_IN") {
                    module.bind(dir, channel);
                    update_ms = column(number(dir / "update_interval"));
                    samples = column(number(dir / "samples"));
                } else if (label == "VDD_CPU_GPU_CV") {
                    compute.bind(dir, channel);
                } else if (label == "VDD_SOC") {
                    soc.bind(dir, channel);
                }
            }
            if (std::filesystem::exists(dir / "oc1_event_cnt", ec)) {
                ++monitors;
                for (unsigned i = 0; i < events.size(); ++i)
                    events[i] = dir / ("oc" + std::to_string(i + 1) + "_event_cnt");
            }
        }
        if (module.matches != 1) {
            update_ms.clear();
            samples.clear();
            std::fprintf(stderr, "power: %u VDD_IN channels, voltage/current unavailable\n", module.matches);
        }
        if (monitors != 1)
            events = {};
    }
};

struct Cpu {
    long long total = 0, idle = 0, wall_ns = 0, process_ns = 0, worker_ns = 0;
    int online = 0;
};

#ifdef __linux__
long long cpu_time(clockid_t clock) {
    timespec ts{};
    return clock_gettime(clock, &ts) == 0 ? ts.tv_sec * 1000000000LL + ts.tv_nsec : -1;
}
#endif

// /proc/stat 的 guest 已计入 user/nice。仅 idle 算空闲，iowait 单列在总量中。
Cpu cpu_snapshot(const Path& root) {
    Cpu s;
    std::ifstream file(root / "proc/stat");
    std::string key;
    if (file >> key && key == "cpu") {
        for (int i = 0; i < 8; ++i) {
            long long ticks;
            if (!(file >> ticks))
                return {};
            s.total += ticks;
            if (i == 3)
                s.idle = ticks;
        }
        std::string line;
        std::getline(file, line);
        while (std::getline(file, line) && line.rfind("cpu", 0) == 0)
            ++s.online;
    }
    s.wall_ns = stamp();
#ifdef __linux__
    s.process_ns = cpu_time(CLOCK_PROCESS_CPUTIME_ID);
    s.worker_ns = cpu_time(CLOCK_THREAD_CPUTIME_ID);
#else
    s.process_ns = s.worker_ns = -1;
#endif
    return s;
}

std::string percentage(long long before, long long after, long long period) {
    if (before < 0 || after < before || period <= 0)
        return {};
    return std::to_string(100.0 * double(after - before) / double(period));
}

void write_cpu(std::ostream& row, const Path& root, Cpu& old) {
    const Cpu now = cpu_snapshot(root);
    std::ifstream status(root / "proc/self/status");
    std::string line;
    int threads = 0;
    while (std::getline(status, line)) {
        if (line.rfind("Threads:", 0) == 0) {
            std::istringstream(line.substr(8)) >> threads;
            break;
        }
    }
    row << ',' << now.wall_ns << ',';
    if (now.online)
        row << now.online;
    row << ',';
    if (threads > 0)
        row << threads;
    if (old.wall_ns && now.wall_ns > old.wall_ns) {
        const auto elapsed = now.wall_ns - old.wall_ns;
        row << ',';
        if (old.online && old.online == now.online)
            row << percentage(old.idle, now.idle, now.total - old.total);
        row << ',' << percentage(old.process_ns, now.process_ns, elapsed)
            << ',' << percentage(old.worker_ns, now.worker_ns, elapsed);
    } else {
        row << ",,,";
    }
    old = now;
}

void sync_file(std::FILE* file) {
    if (std::fflush(file) != 0)
        throw std::runtime_error("flush failed");
#ifdef __linux__
    if (::fdatasync(::fileno(file)) != 0)
        throw std::runtime_error("sync failed");
#endif
}

void record(const std::atomic<bool>& stop, const Path& root, const std::string& log,
            const std::atomic<bool>* recording) {
#ifdef __linux__
    pthread_setname_np(pthread_self(), "d16-power");
    // Linux 按线程设置 nice；只降低自身优先级。
    if (getpriority(PRIO_PROCESS, 0) < 10)
        setpriority(PRIO_PROCESS, 0, 10);
#endif
    const std::string path = log + ".power.csv";
    const auto close_file = [](std::FILE* stream) { std::fclose(stream); };
    std::unique_ptr<std::FILE, decltype(close_file)> file(std::fopen(path.c_str(), "wx"), close_file);
    if (!file)
        throw std::runtime_error("cannot exclusively create power CSV");
    const Sensors sensors(root);
    const auto boot = token(root / "proc/sys/kernel/random/boot_id");
    if (std::fputs("boot_id,read_begin_ns,read_end_ns,vdd_in_mv,current_ma,power_mw,oc1,oc2,oc3,"
                   "update_ms,samples,cpu_sample_ns,online_cpus,threads,system_idle_pct,"
                   "process_one_core_pct,power_thread_one_core_pct,cpu_gpu_cv_mv,cpu_gpu_cv_ma,"
                   "cpu_gpu_cv_mw,soc_mv,soc_ma,soc_mw\n", file.get()) < 0)
        throw std::runtime_error("header write failed");
    Cpu previous;
    auto due = Clock::now(), next_cpu = due, next_sync = due;
    std::optional<long long> last_oc1;
    do {
        if (recording && !recording->load()) {
            previous = {};
            last_oc1.reset();
            due = next_cpu = Clock::now() + 20ms;
            std::this_thread::sleep_until(due);
            continue;
        }
        const auto begin = stamp();
        const Reading module(sensors.module), compute(sensors.compute), soc(sensors.soc);
        const auto oc1 = number(sensors.events[0]);
        const auto oc2 = number(sensors.events[1]);
        const auto oc3 = number(sensors.events[2]);
        const auto end = stamp();
        std::ostringstream row;
        row << boot << ',' << begin << ',' << end;
        module.write(row);
        row << ',' << column(oc1) << ',' << column(oc2) << ',' << column(oc3) << ','
            << sensors.update_ms << ',' << sensors.samples;
        if (due >= next_cpu) {
            write_cpu(row, root, previous);
            next_cpu = due + 1s;
        } else {
            row << ",,,,,,";
        }
        compute.write(row);
        soc.write(row);
        row << '\n';
        if (recording && !recording->load())
            continue;
        if (std::fputs(row.str().c_str(), file.get()) < 0 || std::fflush(file.get()) != 0)
            throw std::runtime_error("sample write failed");
        if (due >= next_sync || (oc1 && last_oc1 && *oc1 != *last_oc1)) {
            sync_file(file.get());
            next_sync = due + 500ms;
        }
        if (oc1)
            last_oc1 = oc1;
        due += 50ms;
        if (due < Clock::now())
            due = Clock::now() + 50ms;
        std::this_thread::sleep_until(due);
    } while (!stop.load());
    sync_file(file.get());
}
} // namespace

PowerRecorder::PowerRecorder(const std::string& log, const Path& root, const std::atomic<bool>* recording) noexcept {
    try {
        worker_ = std::thread([this, root, log, recording] {
            try {
                record(stop_, root, log, recording);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "power: %s, monitoring stopped\n", e.what());
            } catch (...) {
                std::fprintf(stderr, "power: monitoring stopped\n");
            }
        });
    } catch (...) {
        std::fprintf(stderr, "power: cannot start diagnostics thread\n");
    }
}

PowerRecorder::~PowerRecorder() {
    stop_.store(true);
    if (worker_.joinable())
        worker_.join();
}
} // namespace direct::control
