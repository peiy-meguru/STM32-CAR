#pragma once
#include <array>
#include <cstdint>

namespace trail {
// Largest distance accepted by shared APIs; this is a numeric guard, not a sensor range.
constexpr int MAX_LOGICAL_RANGE_MM = 1'000'000;
struct Drive {
    int left = 0, right = 0; // Signed permille, positive is physical forward.
    bool brake = false;
    static Drive hold() { return {0, 0, true}; }
    Drive limited(int peak) const;
};
class Button {
    uint32_t debounce_ms_, changed_ = 0;
    // Treat an unknown power-up level as held. Require a stable release before
    // accepting a launch or a destructive log confirmation.
    bool raw_ = true, stable_ = true;

  public:
    explicit Button(uint32_t debounce_ms) : debounce_ms_(debounce_ms) {}
    bool press(uint32_t now_ms, bool high);
    bool down() const { return stable_; }
};

// Normalized logical probe locations supplied by a board or virtual vehicle.
struct LineGeometry {
    std::array<int16_t, 4> positions{};
    bool valid() const;
};
// Bits 0..3 run left to right. A valid white reading is distinct from a failed read.
struct Line {
    uint8_t raw = 0, black = 0;
    bool valid = false;
    int location = 0;
    int position() const { return location; }
    bool centered() const { return valid && (black == 2 || black == 4 || black == 6); }
};
class Reflectance {
    LineGeometry geometry_{};
    uint8_t prior_ = 0, older_ = 0, samples_ = 0;

  public:
    explicit Reflectance(LineGeometry geometry) : geometry_(geometry) {}
    // Input is already canonicalized: one means that the logical probe sees black.
    // With voting, wait for three good samples.
    Line sample(uint8_t black_bits, bool ok = true, bool filter = true);
};

// Millimetres. Advance serial once per accepted echo, never once per control tick.
struct Range {
    uint32_t serial = 0;
    int raw = 0, median = 0;
    bool fresh = false;
    int nearest() const;
};
class RangeFilter {
    uint32_t freshness_ms_, last_ms_ = 0, serial_ = 0;
    int values_[3] = {};
    unsigned count_ = 0, index_ = 0;

  public:
    // Accept normalized millimetres only; pulse timing and conversion belong to the board adapter.
    explicit RangeFilter(uint32_t freshness_ms) : freshness_ms_(freshness_ms) {}
    bool sample(uint32_t now_ms, bool valid, int millimeters);
    Range read(uint32_t now_ms) const;
};

struct Key {
    uint8_t address = 0, code = 0;
    bool repeat = false;
    const char *label() const;
};
class Nec {
    enum class Part { Idle, Space, Mark, Bit, End, Repeat } part_ = Part::Idle;
    uint32_t last_edge_ = 0, last_key_ = 0, word_ = 0;
    int bits_ = 0;
    bool known_ = false;
    Key key_{};
    bool finish(uint32_t now, Key &key, bool repeat);

  public:
    unsigned errors = 0;
    // Pass the post-transition level and a wrapping microsecond counter.
    bool edge(uint32_t now_us, bool high, Key &key);
    bool poll(uint32_t now_us, Key &key);
};
} // namespace trail
