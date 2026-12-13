#pragma once
#include <cstdint>

namespace trail {
// Carried unchanged from GPIO sampling to the only task allowed to write the bridge.
struct Stamp {
    uint32_t sequence = 0;
    uint32_t sampled_ms = 0;
};

class CommandWatchdog {
    uint32_t expected_ = 0, sampled_ = 0, applied_ = 0;
    bool started_ = false, tripped_ = false;

  public:
    static constexpr uint32_t PERIOD_MS = 10;
    static constexpr uint32_t TIMEOUT_MS = 2 * PERIOD_MS;

    // Age alone misses a stalled pipeline that replaces its pending command
    // with a fresh one. Check continuity at both ends, using wrapping clocks.
    bool accept(Stamp stamp, uint32_t now_ms) {
        if (stamp.sequence != expected_ || now_ms - stamp.sampled_ms >= PERIOD_MS ||
            (started_ &&
             (stamp.sampled_ms - sampled_ >= TIMEOUT_MS || now_ms - applied_ >= TIMEOUT_MS)))
            tripped_ = true;
        if (tripped_)
            return false;
        started_ = true;
        ++expected_;
        sampled_ = stamp.sampled_ms;
        applied_ = now_ms;
        return true;
    }
};
} // namespace trail
