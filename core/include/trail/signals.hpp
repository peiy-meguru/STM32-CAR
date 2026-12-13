#pragma once
#include <cstdint>

namespace trail {
struct Drive {
    int left = 0, right = 0; // Signed permille, positive is physical forward.
    bool brake = false;
    static Drive hold() { return {0, 0, true}; }
    Drive limited(int peak) const;
};
struct Bridge {
    uint8_t pins; // IN1..IN4 in bits 0..3
    uint16_t en1, en2;
    bool enabled(unsigned channel, unsigned phase) const;
};
Bridge encode(Drive drive);

class Button {
    uint32_t changed_ = 0;
    // Treat an unknown power-up level as held. Require a stable release before
    // accepting a launch or a destructive log confirmation.
    bool raw_ = true, stable_ = true;

  public:
    bool press(uint32_t now_ms, bool high);
    bool down() const { return stable_; }
};

// Bits 0..3 run left to right. A valid white reading is distinct from a failed read.
struct Line {
    uint8_t raw = 0, black = 0;
    bool valid = false;
    int position() const; // normalized, -1000 at the far left
    bool centered() const { return valid && (black == 2 || black == 4 || black == 6); }
};
class Reflectance {
    uint8_t prior_ = 0, older_ = 0, samples_ = 0;

  public:
    // A set polarity bit means high = black. With voting, wait for three good samples.
    Line sample(uint8_t bits, bool ok = true, uint8_t high_mask = 15, bool filter = true);
};

// Millimetres. Advance serial once per accepted echo, never once per control tick.
struct Range {
    uint32_t serial = 0;
    int raw = 0, median = 0;
    bool fresh = false;
    int nearest() const;
};
class Echo {
    uint32_t last_ms_ = 0, serial_ = 0;
    int values_[3] = {};
    unsigned count_ = 0, index_ = 0;

  public:
    unsigned timeouts = 0, rejected = 0;
    bool pulse(uint32_t now_ms, uint32_t width_us);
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
