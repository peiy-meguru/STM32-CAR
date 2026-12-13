#pragma once
#include "signals.hpp"

namespace trail {
enum class Mode {
    Display,
    Infrared,
    Sonar,
    Remote,
    Ramp,
    Ratio,
    Follow,
    Record,
    Step,
    Repeat,
    Avoid,
    Straight,
    Export
};
constexpr bool tracks(Mode m) {
    return m >= Mode::Follow && m <= Mode::Avoid;
}
constexpr bool measures(Mode m) {
    return m == Mode::Sonar || m == Mode::Straight || m == Mode::Avoid;
}
constexpr bool moves(Mode m) {
    return m >= Mode::Ramp && m <= Mode::Straight;
}
constexpr bool records(Mode m) {
    return m == Mode::Record || m == Mode::Step;
}
struct Tuning {
    int kp = 560, ki = 20, kd = 12; // Q10, time base seconds
    int peak = 500, trim = 0;       // Wheel ceiling [300,1000] and differential bias [-250,250].
    bool search_white = false, sharp = false, adapt = false, swap = false;
    // Independent wheel calibration, applied before the optional physical channel swap.
    int left_scale = 1000, right_scale = 1000;
    bool valid() const;
};
// Position and error are normalized to 1000 at the outer probes; time base is seconds.
struct Feedback {
    int position = 0, error = 0, integral = 0, derivative = 0, steering = 0, trim = 0;
    unsigned lost_ms = 0, uncertain_ms = 0;
    bool saturated = false;
};
class Tracker {
    Feedback state_{};
    int previous_ = 0, history_[6] = {}, ramp_ms_ = 0, trim_ticks_ = 0, samples_ = 0;
    bool ready_ = false;
    int estimate(Line line, const Tuning &cfg);

  public:
    // Call once per 10 ms. Invalid samples reset derivative, integral and startup ramp.
    Drive steer(Line line, const Tuning &cfg);
    const Feedback &feedback() const { return state_; }
};

// The timers and the display share the same definition of completed cruise time.
constexpr unsigned RATIO_MS = 5000;
constexpr unsigned STRAIGHT_MS = 10000;

enum class Phase : uint8_t {
    Idle,
    Run,
    Brake,
    Stop,
    Reverse,
    Right,
    Left,
    Out,
    Offset,
    Parallel,
    Pass,
    Verify,
    In,
    Seek,
    Align,
    Fault
};
const char *name(Phase p);
enum class Fault : uint16_t {
    None,
    Config = 0x2001,
    Deadline,
    Sensor,
    Lost,
    Range,
    Blocked,
    Storage
};
struct Course {
    int left_ratio = 400, side = 1; // right detour positive
    int emergency_mm = 80;          // Stop during a detour instead of nesting a second one.
    int near_mm = 250, approach_mm = 450, clear_mm = 280, confirmations = 1;
    int clearance_mm = 140, speed_mm_s = 400, turn_deg_s = 80;
    int turn_ms = 400, offset_ms = 750, pass_ms = 600, seek_ms = 1800;
    bool valid() const;
};
// pressed is a debounced edge, not the switch level. Do not replay a missed tick.
struct Input {
    Line line{};
    Range range{};
    bool pressed = false, storage_ok = true, on_time = true;
};
struct Motion {
    Phase phase = Phase::Idle;
    Fault fault = Fault::None;
    Drive request{}, applied{}; // Only applied includes range limits and channel calibration.
    unsigned cruise_ms = 0;
    int limit = 0;
    bool active() const { return phase != Phase::Idle && phase != Phase::Fault; }
};
// Each call describes the coming 10 ms interval. No clock or GPIO dependencies.
class Mission {
    Mode mode_;
    Tuning tune_;
    Course course_;
    Tracker tracker_{};
    Motion motion_{};
    int elapsed_ = 0, last_mm_ = 0, hits_ = 0, side_ = 0, obstacle_ = 0, turn_ = 0, delta_ = 0,
        offset_ = 0;
    int right_mm_ = 0, left_mm_ = 0;
    bool repeat_ = false, approaching_ = false, clear_ = false, new_echo_ = false;
    uint32_t serial_ = 0;
    void enter(Phase phase);
    void stop(Fault fault = Fault::None);
    void advance(const Input &input);
    void observe(int mm);
    void detour(const Input &input);
    Drive command(const Input &input);

  public:
    explicit Mission(Mode mode, Tuning tuning = {}, Course course = {})
        : mode_(mode), tune_(tuning), course_(course) {}
    Motion tick(const Input &input);
    const Feedback &feedback() const { return tracker_.feedback(); }
};
} // namespace trail
