#include "trail/journal.hpp"
#include <algorithm>
#include <atomic>
#include <cstring>

namespace trail {
Record snapshot(const Motion &m, const Input &in, const Feedback &f, uint32_t seq, uint32_t tick,
                uint8_t session) {
    Record r{};
    auto state = [&](int pwm) { return m.applied.brake ? 3 : pwm > 0 ? 1 : pwm < 0 ? 2 : 4; };
    r.commit = r.sequence = seq;
    r.cycle = r.sample = tick;
    r.raw = in.line.raw;
    r.black = in.line.black;
    r.pattern = !in.line.valid ? 0 : !r.black ? 1 : in.line.centered() ? 2 : f.uncertain_ms ? 4 : 3;
    r.flags = in.line.valid | (m.applied.brake << 1) | ((f.lost_ms != 0) << 2) |
              (f.saturated << 3) | 16 | ((m.fault != Fault::None) << 5) | (in.range.fresh << 7);
    r.tag = MOTION_RECORD_TAG;
    r.phase = uint8_t(m.phase);
    r.mm = in.range.nearest();
    r.lost_ms = f.lost_ms;
    r.uncertain_ms = f.uncertain_ms;
    r.position = f.position;
    r.confidence = in.line.valid && r.black && !f.uncertain_ms ? 1000 : 0;
    r.error = f.error;
    r.steering = f.steering;
    r.integral = f.integral;
    r.derivative = f.derivative;
    r.left = m.request.left;
    r.right = m.request.right;
    r.output_left = m.applied.left;
    r.output_right = m.applied.right;
    r.left_en = uint16_t(std::abs(int(m.applied.left)));
    r.right_en = uint16_t(std::abs(int(m.applied.right)));
    // This core snapshot contains logical history only. The application recorder
    // replaces these diagnostics with the adapter result before publishing a row.
    r.port_a = r.port_d = 0;
    r.left_state = state(r.output_left);
    r.right_state = state(r.output_right);
    r.tick = r.sample_tick = tick;
    r.limit = m.limit;
    r.stage = m.limit <= 500 ? 0 : m.limit <= 750 ? 1 : 2;
    r.session = session;
    r.fault = uint16_t(m.fault);
    return r;
}
void Ring::publish(Record data) {
    Record &out = rows[written % RING_SIZE];
    data.commit = 0;
    auto &guard = static_cast<volatile uint32_t &>(out.commit);
    guard = 0;
    std::atomic_signal_fence(std::memory_order_release);
    out = data;
    std::atomic_signal_fence(std::memory_order_release);
    guard = data.sequence;
    if (written >= RING_SIZE)
        ++overwritten;
    ++written;
}
namespace {
struct Header {
    uint32_t magic;
    uint16_t version, stride;
    uint32_t size;
};
constexpr Header FORMAT{0x454c4f47, 1, sizeof(Frame), Journal::REGION};
static_assert(sizeof(Frame) == 80 && sizeof(Header) == 12);
bool erased(const void *data, unsigned bytes) {
    auto p = static_cast<const uint8_t *>(data);
    return std::all_of(p, p + bytes, [](uint8_t b) { return b == 255; });
}
} // namespace
bool Journal::blank(unsigned at, unsigned size) {
    uint8_t buffer[512];
    while (size) {
        unsigned n = std::min<unsigned>(size, sizeof buffer);
        if (!chip_.read(at, buffer, n) || !erased(buffer, n))
            return false;
        at += n;
        size -= n;
    }
    return true;
}
bool Journal::valid_header() {
    Header header;
    return chip_.read(start_, &header, sizeof header) &&
           !std::memcmp(&header, &FORMAT, sizeof header);
}
bool Journal::write(uint32_t at, const void *src, unsigned n) {
    auto bytes = static_cast<const uint8_t *>(src);
    uint8_t check[256];
    while (n) {
        unsigned length = std::min<unsigned>(n, 256 - at % 256);
        if (!chip_.program(at, bytes, length) || !chip_.read(at, check, length) ||
            std::memcmp(bytes, check, length))
            return false;
        at += length;
        bytes += length;
        n -= length;
    }
    return true;
}
bool Journal::format() {
    mounted_ = writable_ = false;
    if (!write(start_, &FORMAT, sizeof FORMAT) || !valid_header())
        return false;
    count_ = used_ = last_ = session_ = 0;
    mounted_ = writable_ = true;
    return true;
}
bool Journal::open(bool writable) {
    mounted_ = writable_ = false;
    count_ = used_ = last_ = session_ = 0;
    // Complete discovery before allocating: a blank high region may precede old data.
    for (int i = 15; i >= 0; --i) {
        start_ = i * REGION;
        Header h;
        if (!chip_.read(start_, &h, sizeof h))
            return false;
        if (std::memcmp(&h, &FORMAT, sizeof h))
            continue;
        Frame batch[8];
        for (unsigned j = 0; j < CAPACITY; j += 8) {
            unsigned n = std::min(8u, CAPACITY - j);
            if (!chip_.read(start_ + HEADER + j * sizeof(Frame), batch, n * sizeof(Frame)))
                return false;
            for (unsigned k = 0; k < n; k++) {
                auto &item = batch[k];
                if (erased(&item, sizeof item))
                    continue;
                used_ = j + k + 1;
                if (item.seal == SEAL) {
                    ++count_;
                    last_ = item.payload.sequence;
                    session_ = item.payload.session;
                }
            }
        }
        mounted_ = true;
        writable_ = writable;
        return true;
    }
    if (writable)
        for (int i = 15; i >= 0; --i) {
            start_ = i * REGION;
            if (blank(start_, REGION))
                return format();
        }
    return false;
}
bool Journal::extract(unsigned offset, void *out, unsigned size) {
    return mounted_ && offset <= span() && size <= span() - offset &&
           chip_.read(start_ + HEADER + offset, out, size);
}
bool Journal::append(Record r) {
    if (!free_slots() || !r.sequence || r.commit != r.sequence)
        return false;
    unsigned address = start_ + HEADER + span();
    // An interrupted payload consumes the slot. Never retry partially programmed NOR.
    if (!valid_header() || !blank(address, sizeof(Frame)) || !write(address, &r, sizeof r) ||
        !write(address + sizeof r, &SEAL, sizeof SEAL)) {
        writable_ = false;
        return false;
    }
    ++used_;
    ++count_;
    last_ = r.sequence;
    session_ = r.session;
    return true;
}
bool Journal::recycle(bool stopped, bool confirmed, unsigned required) {
    if (!writable_ || !stopped || !confirmed || (required != 1 && required != 25) ||
        free_slots() >= required || !valid_header())
        return false;
    writable_ = mounted_ = false;
    // Keep the header until the last block so an interrupted erase stays discoverable.
    for (unsigned i = REGION; i; i -= 65536) {
        unsigned address = start_ + i - 65536;
        if (!chip_.erase(address, 65536) || !blank(address, 65536)) {
            for (unsigned j = 0; j < 65536; j += 4096)
                if (!chip_.erase(address + j, 4096))
                    return false;
        }
    }
    return blank(start_, REGION) && format();
}
bool Confirmation::update(uint32_t ms, bool press, bool down) {
    if (armed_ && ms - first_ >= 3000) {
        armed_ = false;
        return held_ && down;
    }
    if (!down)
        held_ = false;
    if (press) {
        if (armed_ && !held_) {
            armed_ = false;
            return true;
        }
        armed_ = held_ = true;
        first_ = ms;
    }
    return false;
}
} // namespace trail
