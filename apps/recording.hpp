#pragma once
#include "screen.hpp"
#include "trail/journal.hpp"
namespace trail {
template <bool writable> class Flash final : public Nor {
  public:
    bool read(uint32_t at, void *dst, unsigned n) override { return nor_read(at, dst, n); }
    bool program(uint32_t at, const void *src, unsigned n) override {
        return writable && nor_program(at, src, n);
    }
    bool erase(uint32_t at, unsigned n) override { return writable && nor_erase(at, n); }
};
struct Mailbox {
    volatile uint32_t state, span, request, served, length;
    uint8_t chunk[24000];
};
extern "C" {
extern Mailbox trail_export;
extern Ring trail_ring;
}
// The debugger requests one-based blocks. Publishing served last avoids torn reads.
[[noreturn]] inline void serve(Journal &log) {
    auto &box = trail_export;
    bool ready = nor_start() && log.open(false);
    box.span = log.span();
    box.state = ready ? 1 : 2;
    for (;;) {
        ++diagnostics.heartbeat;
        uint32_t index = box.request;
        if (!ready || !index || index == box.served || index > (box.span + 23999) / 24000)
            continue;
        unsigned at = (index - 1) * 24000;
        unsigned size = box.span - at > 24000 ? 24000 : box.span - at;
        if (!log.extract(at, box.chunk, size)) {
            box.state = 3;
            ready = false;
            continue;
        }
        box.length = size;
        __asm volatile("dmb" ::: "memory");
        box.served = index;
    }
}
class Recorder {
    Journal &log_;
    Confirmation confirm_{};
    bool ok_ = false, step_;
    uint32_t seq_ = 0, boot_ = 0, step_id_ = 0, start_ = 0;
    uint8_t session_ = 0, latency_ = 0;
    unsigned batch_ = 0;
    unsigned required() const { return step_ ? 25 : 1; }
    void restart() {
        seq_ = boot_ = log_.next_sequence();
        session_ = log_.next_session();
        diagnostics.log_base = log_.base();
    }
    void store(Record row) {
        uint32_t before = millis();
        ok_ = log_.append(row);
        uint32_t delay = millis() - before;
        latency_ = delay > 255 ? 255 : delay;
    }

  public:
    Recorder(Journal &log, bool step) : log_(log), step_(step) {}
    void open() {
        ok_ = nor_start() && log_.open(true);
        if (ok_)
            restart();
    }
    void gate(DisplayData &d, bool down, uint32_t now) {
        auto &in = d.input;
        diagnostics.log_count = log_.count();
        diagnostics.free_slots = log_.free_slots();
        d.dropped = trail_ring.overwritten;
        in.storage_ok = ok_ && log_.free_slots() >= required();
        d.message = !ok_ ? "FLASH ERR" : !in.storage_ok ? "LOG FULL" : "READY";
        if (!d.motion.active() && !in.storage_ok) {
            if (ok_ && confirm_.update(now, in.pressed, down)) {
                ok_ = log_.recycle(true, true, required());
                if (ok_)
                    restart();
            }
            if (confirm_.armed())
                d.message = "CONFIRM";
            in.pressed = false;
        }
    }
    void sample(const DisplayData &d, Phase previous, uint32_t tick, TrailMotorOutput output) {
        if (!d.motion.active() && previous != Phase::Brake)
            return;
        if (previous == Phase::Idle) {
            start_ = tick;
            batch_ = 0;
            ++step_id_;
            if (!step_)
                session_ = log_.next_session();
        }
        auto row = snapshot(d.motion, d.input, d.feedback, seq_, tick, session_);
        if (++seq_ == 0)
            seq_ = 1;
        auto pins = levels();
        row.tag = MOTION_ADAPTED_RECORD_TAG;
        row.left_en = output.left_enable;
        row.right_en = output.right_enable;
        row.left_state = (output.directions >> 2) & 3u;
        row.right_state = output.directions & 3u;
        row.port_a = pins.a;
        row.port_d = pins.d;
        row.pwm = pins.pwm;
        row.latency = latency_;
        if (step_) {
            row.tag = STEP_ADAPTED_RECORD_TAG;
            row.phase = d.motion.phase == Phase::Run ? 1 : d.motion.phase == Phase::Brake ? 2 : 3;
            row.cycle = step_id_;
            row.lost_ms = (tick - start_) * 10;
            row.uncertain_ms = boot_;
        }
        trail_ring.publish(row);
        if (!step_) {
            if (ok_ && log_.free_slots() && ((tick - start_) % 10 == 0 || !d.motion.active()))
                store(row);
            return;
        }
        // Batch rows remain in the ring until both enables are off.
        ++batch_;
        if (!d.motion.active()) {
            for (unsigned i = batch_; ok_ && i > 0; i--)
                store(trail_ring.rows[(trail_ring.written - i) % RING_SIZE]);
            batch_ = 0;
        }
    }
};
} // namespace trail
