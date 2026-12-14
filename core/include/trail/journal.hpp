#pragma once
#include "navigation.hpp"
#include <cstddef>
namespace trail {
// A6/A7 record adapter-confirmed physical outputs; A4/A5 retain legacy semantics.
constexpr uint8_t STEP_RECORD_TAG = 0xa4, MOTION_RECORD_TAG = 0xa5;
constexpr uint8_t STEP_ADAPTED_RECORD_TAG = 0xa7, MOTION_ADAPTED_RECORD_TAG = 0xa6;
// Little-endian motion interchange format. Byte offsets are part of the protocol.
struct Record {
    uint32_t commit, sequence, cycle, sample;
    uint8_t raw, black, pattern, flags, tag, phase;
    uint16_t mm;
    uint32_t lost_ms, uncertain_ms;
    int16_t position;
    uint16_t confidence;
    int16_t error, steering;
    int32_t integral, derivative;
    int16_t left, right, output_left, output_right;
    uint16_t left_en, right_en;
    uint8_t port_a, port_d, left_state, right_state, pwm, latency;
    uint16_t tick, sample_tick, limit;
    uint8_t stage, session;
    uint16_t fault;
};
static_assert(sizeof(Record) == 76 && offsetof(Record, tag) == 20 && offsetof(Record, fault) == 74);
Record snapshot(const Motion &motion, const Input &input, const Feedback &feedback, uint32_t seq,
                uint32_t tick, uint8_t session);
constexpr unsigned RING_SIZE = 512;
// Zero-initialize once. Single writer; halt it before taking a debugger snapshot.
struct Ring {
    Record rows[RING_SIZE];
    volatile uint32_t written, overwritten;
    void publish(Record data);
};
// Borrowed device. Each operation completes synchronously or returns false.
struct Nor {
    virtual bool read(uint32_t at, void *dst, unsigned size) = 0;
    virtual bool program(uint32_t at, const void *src, unsigned size) = 0;
    virtual bool erase(uint32_t at, unsigned size) = 0;

  protected:
    ~Nor() = default;
};
struct Frame {
    Record payload;
    uint32_t seal;
};
class Journal {
  public:
    static constexpr unsigned REGION = 1 << 20, HEADER = 256,
                              CAPACITY = (REGION - HEADER) / sizeof(Frame);
    static constexpr uint32_t SEAL = 0xa55aa55a;
    explicit Journal(Nor &chip) : chip_(chip) {}
    // A read-only open never allocates or erases. Writable open only claims erased space.
    bool open(bool writable);
    unsigned free_slots() const { return writable_ ? CAPACITY - used_ : 0; }
    // Bytes after the header, including any holes left by an interrupted program.
    unsigned span() const { return used_ * sizeof(Frame); }
    unsigned count() const { return count_; }
    unsigned base() const { return start_; }
    bool extract(unsigned offset, void *out, unsigned size);
    uint32_t next_sequence() const { return last_ == UINT32_MAX ? 1 : last_ + 1; }
    uint8_t next_session() const { return session_ + 1; }
    bool append(Record record);
    bool recycle(bool stopped, bool confirmed, unsigned required);

  private:
    Nor &chip_;
    bool mounted_ = false, writable_ = false;
    unsigned start_ = 0, used_ = 0, count_ = 0;
    uint32_t last_ = 0;
    uint8_t session_ = 0;
    bool blank(unsigned at, unsigned size);
    bool valid_header();
    bool format();
    bool write(uint32_t at, const void *data, unsigned n);
};
class Confirmation {
    bool armed_ = false, held_ = false;
    uint32_t first_ = 0;

  public:
    bool update(uint32_t ms, bool pressed, bool down);
    bool armed() const { return armed_; }
};
} // namespace trail
