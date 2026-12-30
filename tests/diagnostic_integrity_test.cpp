// 验证日志会话、提交追踪和记录完整性统计。
#include "diagnostics/async_recorder.hpp"
#include "diagnostics/log_session.hpp"
#include "diagnostics/record_audit.hpp"
#include "diagnostics/serial_audit.hpp"
#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <vector>
using namespace direct::control;

namespace {
void check(bool ok, const char* text) {
    if (!ok)
        throw std::runtime_error(text);
}

std::string contents(const std::filesystem::path& path) {
    std::ifstream file(path);
    return {std::istreambuf_iterator<char>(file), {}};
}

void sessions(const std::filesystem::path& root) {
    const auto log = (root / "clean.csv").string();
    LogSession session(log, "test", {"quote\"", "line\n"});
    check(std::filesystem::exists(session.partial_path()) && !std::filesystem::exists(session.final_path()),
          "active session claimed finality");
    std::FILE* file = std::fopen(log.c_str(), "wx");
    check(file, "test CSV open");
    std::fputs("header\nvalue\n", file);
    session.sync(file, true);
    std::fclose(file);
    RecordingStats stats{1, 1, 1, 0, 0, 0};
    check(session.finish(stats, true, "finished"), "clean coverage rejected");
    const auto manifest = contents(session.final_path());
    check(manifest.find("\"normal_exit\":true") != std::string::npos &&
              manifest.find("\"complete\":true") != std::string::npos &&
              manifest.find("\\u000a") != std::string::npos,
          "manifest flags/escaping invalid");
    bool duplicate = false;
    try {
        LogSession again(log, "test");
    } catch (...) {
        duplicate = true;
    }
    check(duplicate, "old log metadata can be overwritten");
    const auto interrupted = (root / "interrupted.csv").string();
    {
        LogSession unfinished(interrupted, "test");
    }
    check(std::filesystem::exists(interrupted + ".session.partial.json") &&
              !std::filesystem::exists(interrupted + ".session.json"),
          "destructor fabricated clean finish");
    const auto incomplete = (root / "incomplete.csv").string();
    LogSession missing(incomplete, "test");
    check(!missing.finish({10, 2, 2, 8, 0, 0}, true, "log_incomplete"), "dropped records claimed complete");
    check(contents(missing.final_path()).find("\"run_ok\":true") != std::string::npos &&
              contents(missing.final_path()).find("\"complete\":false") != std::string::npos,
          "run outcome and coverage conflated");
}

void control_window() {
    ControlLogWindow window;
    TickResult tick{};
    check(!window.update(tick), "idle startup logged");
    tick.mode = Mode::Lqr;
    tick.command.prearm_only = true;
    check(window.update(tick), "prearm missing");
    tick.command.prearm_only = false;
    tick.command.operator_enabled = true;
    tick.status = Status::WaitingEnable;
    check(window.update(tick), "engagement missing");
    for (auto route : {BoardRoute::Normal, BoardRoute::Flight, BoardRoute::Fallen,
                       BoardRoute::Stair, BoardRoute::Jump, BoardRoute::WithdrawWait}) {
        tick.now_ns += 61'000'000'000LL;
        tick.process.route = route;
        check(window.update(tick), "route change split log");
    }
    tick = {};
    tick.now_ns = 400'000'000'000LL;
    tick.fault_latched = tick.disable_requested = true;
    check(window.update(tick), "withdrawal missing");
    tick.now_ns += 59'999'999'999LL;
    check(window.update(tick), "tail shortened");
    tick.mode = Mode::Rl;
    tick.fault_latched = tick.disable_requested = false;
    tick.status = Status::WaitingPolicy;
    check(window.update(tick), "RL handover missing");
    tick.mode = Mode::Idle;
    tick.status = Status::Idle;
    ++tick.now_ns;
    check(window.update(tick), "new tail failed to start");
    tick.now_ns += 59'999'999'999LL;
    check(window.update(tick), "re-entry failed to reset timer");
    ++tick.now_ns;
    check(!window.update(tick), "tail did not expire at 60 seconds");
    tick.mode = Mode::Compensation;
    tick.permit = true;
    check(window.update(tick), "new session did not resume");
    std::vector<uint64_t> seq;
    unsigned standby = 0;
    AsyncRecorder writer([&](const ControlRecord& r) {
        if (!r.log_sequence && r.receiver.valid)
            ++standby;
        else
            seq.push_back(r.log_sequence);
    });
    ControlRecord idle{};
    idle.receiver.valid = true;
    check(writer.standby(idle), "standby queue");
    writer.enqueue({});
    check(writer.pause(), "pause queue");
    writer.enqueue({});
    writer.stop();
    check(standby == 1 && seq == std::vector<uint64_t>{1, 0, 2} && writer.stats().complete() &&
          writer.stats().written == 2, "pause must not count as a CSV row");
}

void recorder() {
    std::mutex mutex;
    std::condition_variable wake;
    bool entered = false, release = false;
    std::vector<uint64_t> sequences;
    auto writer = std::make_unique<AsyncRecorder>([&](const ControlRecord& record) {
        {
            std::unique_lock lock(mutex);
            entered = true;
            wake.notify_one();
            wake.wait(lock, [&] {
                return release;
            });
        }
        check(record.timing.dequeued_ns >= record.timing.enqueued_ns, "queue timestamp order invalid");
        sequences.push_back(record.log_sequence);
    });
    writer->enqueue({});
    {
        std::unique_lock lock(mutex);
        check(wake.wait_for(lock,
                            std::chrono::seconds(2),
                            [&] {
                                return entered;
                            }),
              "writer never entered");
    }
    const auto begin = std::chrono::steady_clock::now();
    for (unsigned i = 0; i < 788; ++i)
        writer->enqueue({});
    const bool absorbed_stall = writer->dropped() == 0;
    for (unsigned i = 788; i < AsyncRecorder::queue_capacity + 1; ++i)
        writer->enqueue({});
    const auto producer_elapsed = std::chrono::steady_clock::now() - begin;
    {
        std::lock_guard lock(mutex);
        release = true;
    }
    wake.notify_one();
    writer->stop();
    check(producer_elapsed < std::chrono::milliseconds(500), "slow writer blocked producer");
    const auto stats = writer->stats();
    check(absorbed_stall && stats.attempted == AsyncRecorder::queue_capacity + 2 &&
              stats.accepted == stats.written && stats.dropped == 1 &&
              stats.attempted == stats.accepted + stats.dropped && !stats.complete(),
          "queue loss accounting inconsistent");
    check(!sequences.empty() && sequences.front() == 1, "record sequence missing");
    writer->enqueue({});
    check(writer->stats().rejected_after_stop == 1 && writer->stats().written == stats.written,
          "late log accepted after recorder stop");
    writer.reset();
    AsyncRecorder failed([](const ControlRecord&) {
        throw std::runtime_error("injected disk failure");
    });
    failed.enqueue({});
    failed.stop();
    check(failed.stats().write_errors == 1 && failed.stats().written == 0 && !failed.stats().complete(),
          "writer error was counted as written");
}

void submission_trace() {
    struct Driver : MotorSender {
        unsigned calls = 0;
        SendDetail last;

        bool send(const MotorFrame&) noexcept override {
            ++calls;
            const bool accepted = calls != 2;
            last = {true, true, accepted ? SendReason::Accepted : SendReason::DriverRejected};
            return accepted;
        }

        SendDetail last_send_detail() const noexcept override {
            return last;
        }
    } driver;

    MotorOutput output;
    TickResult tick;
    tick.dispatch = tick.permit = tick.candidate.valid = true;
    tick.candidate.hips.fill(.1f);
    const auto result = output.apply(tick, driver);
    check(result.fault_latched && result.withdrawn && result.submission_count == 11 &&
              !result.submission_trace_truncated,
          "failed batch trace lost withdrawal");
    check(result.submissions[0].accepted && !result.submissions[1].accepted &&
              result.submissions[1].detail.reason == SendReason::DriverRejected,
          "send rejection provenance missing");
    for (unsigned i = 0; i < result.submission_count; ++i) {
        check(result.submissions[i].end_ns >= result.submissions[i].begin_ns, "submission clock reversed");
        if (i >= 2)
            check(result.submissions[i].kind != SubmissionKind::Torque,
                  "torque continued after failed submission");
    }
    std::FILE* file = std::tmpfile();
    check(file, "audit temporary file");
    std::fprintf(file, "base%s%s%s\n", record_audit_columns, process_audit_columns, serial_audit_columns);
    ControlRecord record;
    record.output = result;
    record.log_sequence = 3;
    std::fputs("0", file);
    write_record_audit(file, record);
    record.feedback.remote_s1 = 3;
    record.feedback.remote_s2 = 1;
    record.feedback.remote_wheel = 660;
    record.control.command.lqr_action = LqrAction::Stair;
    record.control.process.stair_flags = 32;
    record.control.process.stair_events = 7;
    write_process_audit(file, record);
    record.receiver.imu_rx = {11, 12, 13, 14, 15, 16, 17, 18, 19, 31, 32};
    record.receiver.remote_rx = {21, 22, 23, 24, 25, 26, 27, 28, 29};
    record.receiver.remote_rx.dr16_loss_windows = 0xfffffffffffe0102ULL;
    write_serial_audit(file, record.receiver);
    std::fputc('\n', file);
    std::rewind(file);
    std::string text;
    char buffer[4096];
    while (const auto size = std::fread(buffer, 1, sizeof buffer, file))
        text.append(buffer, size);
    std::fclose(file);
    const auto split = text.find('\n');
    const auto columns = [](const std::string& row) {
        return std::count(row.begin(), row.end(), ',') + 1;
    };
    check(columns(text.substr(0, split)) == columns(text.substr(split + 1)),
          "audit CSV header and data differ");
    check(text.find("11,0,") != std::string::npos, "submission trace not serialized");
    check(text.find(",3,1,660,") != std::string::npos && text.find(",32,7,") != std::string::npos,
          "RC or stair evidence missing");
    check(text.find(",rc_loss_count,rc_loss_masks_1_4,rc_loss_masks_5_7,rc_loss_max_excess31\n") != std::string::npos &&
          text.find(",11,12,13,14,15,16,17,18,19,21,22,23,24,25,26,27,28,29,31,32,7,4294836482,16777215,31\n") != std::string::npos,
          "serial diagnostics missing or out of order");
}
}

int main() {
    try {
        const auto root = std::filesystem::temp_directory_path() /
                          ("direct-diagnostics-" +
                           std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directory(root);
        sessions(root);
        control_window();
        recorder();
        submission_trace();
        for (const auto& file : std::filesystem::directory_iterator(root))
            std::filesystem::remove(file.path());
        std::filesystem::remove(root);
        std::cout
            << "PASS session closure/coverage, bounded recorder accounting, periodic sync API, submission traces and CSV layout\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
