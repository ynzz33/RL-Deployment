#pragma once
#include <cstdint>

namespace direct::control {
struct RecordingStats {
    uint64_t attempted = 0, accepted = 0, written = 0, dropped = 0, write_errors = 0, rejected_after_stop = 0;

    bool complete() const noexcept {
        return dropped == 0 && write_errors == 0 && accepted == written && attempted == accepted;
    }
};
}
