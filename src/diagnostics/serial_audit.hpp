#pragma once
#include "io/receive_epoch.hpp"
#include <cstdio>
#include <initializer_list>
#include <stdexcept>

namespace direct::control {
inline constexpr const char* serial_audit_columns =
    ",imu_rx_bytes,imu_last_byte_ns,imu_decoded_frames,imu_decode_errors,imu_sync_skips"
    ",imu_accepted_frames,imu_rejected_frames,imu_queue_drops,imu_open_failures"
    ",rc_rx_bytes,rc_last_byte_ns,rc_decoded_frames,rc_decode_errors,rc_sync_skips"
    ",rc_accepted_frames,rc_rejected_frames,rc_queue_drops,rc_open_failures"
    ",imu_crc_errors,imu_invalid_payloads"
    ",rc_loss_count,rc_loss_masks_1_4,rc_loss_masks_5_7,rc_loss_max_excess31";

inline void write_serial_audit(std::FILE* file, const LiveDeviceDiagnostics& diag) {
    for (const auto* s : {&diag.imu_rx, &diag.remote_rx}) {
        if (std::fprintf(file, ",%llu,%lld,%llu,%llu,%llu,%llu,%llu,%llu,%llu",
                         static_cast<unsigned long long>(s->bytes), static_cast<long long>(s->last_byte_ns),
                         static_cast<unsigned long long>(s->decoded), static_cast<unsigned long long>(s->decode_errors),
                         static_cast<unsigned long long>(s->sync_skips), static_cast<unsigned long long>(s->accepted),
                         static_cast<unsigned long long>(s->rejected), static_cast<unsigned long long>(s->queue_drops),
                         static_cast<unsigned long long>(s->open_failures)) < 0)
            throw std::runtime_error("Log serial diagnostics write failed");
    }
    if (std::fprintf(file, ",%llu,%llu", static_cast<unsigned long long>(diag.imu_rx.crc_errors),
                     static_cast<unsigned long long>(diag.imu_rx.invalid_payloads)) < 0)
        throw std::runtime_error("Log IMU decode counters write failed");
    // 将原子快照分列保存，每项均可由双精度 CSV 工具精确读回。
    const auto loss = diag.remote_rx.dr16_loss_windows;
    if (std::fprintf(file, ",%u,%u,%u,%u", unsigned((loss >> 56) & 7), unsigned(loss & 0xffffffffu),
                     unsigned((loss >> 32) & 0xffffffu), unsigned(loss >> 59)) < 0)
        throw std::runtime_error("Log DR16 loss diagnostics write failed");
}
}
