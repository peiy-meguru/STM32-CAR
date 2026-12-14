#include "trail/signals.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <limits>

namespace trail {
Drive Drive::limited(int peak) const {
    if (peak <= 0)
        return {};
    if (brake)
        return hold();
    int64_t scale = std::max(std::abs(int64_t(left)), std::abs(int64_t(right)));
    peak = std::min(peak, 1000);
    if (scale <= peak)
        return *this;
    return {int(int64_t(left) * peak / scale), int(int64_t(right) * peak / scale)};
}
bool Button::press(uint32_t now, bool high) {
    if (raw_ != high) {
        raw_ = high;
        changed_ = now;
    }
    if (stable_ == raw_ || now - changed_ < debounce_ms_)
        return false;
    stable_ = raw_;
    return stable_;
}
bool LineGeometry::valid() const {
    if (positions.front() != -1000 || positions.back() != 1000)
        return false;
    for (size_t i = 1; i < positions.size(); ++i)
        if (positions[i] <= positions[i - 1] || positions[i] > 1000 || positions[i] < -1000)
            return false;
    return true;
}
Line Reflectance::sample(uint8_t bits, bool ok, bool filter) {
    bits &= 15;
    if (!ok || !geometry_.valid()) {
        samples_ = 0;
        return {bits, 0, false, 0};
    }
    uint8_t majority = (older_ & prior_) | (bits & (older_ | prior_));
    older_ = prior_;
    prior_ = bits;
    if (samples_ < 3)
        ++samples_;
    const uint8_t black = filter ? majority : bits;
    int total = 0, count = 0;
    for (size_t i = 0; i < geometry_.positions.size(); ++i) {
        if (black & (1u << i)) {
            total += geometry_.positions[i];
            ++count;
        }
    }
    return {bits, black, !filter || samples_ == 3, count ? total / count : 0};
}
int Range::nearest() const {
    return fresh ? std::min(raw, median) : 0;
}
bool RangeFilter::sample(uint32_t now, bool valid, int millimeters) {
    if (!valid || millimeters < 0)
        return false;
    if (now - last_ms_ > freshness_ms_)
        count_ = 0;
    values_[index_] = millimeters;
    index_ = (index_ + 1) % 3;
    count_ = std::min(3u, count_ + 1);
    last_ms_ = now;
    ++serial_;
    return true;
}
Range RangeFilter::read(uint32_t now) const {
    int latest = values_[(index_ + 2) % 3], filtered = latest;
    if (count_ == 3) {
        int a = values_[0], b = values_[1];
        filtered = std::clamp(values_[2], std::min(a, b), std::max(a, b));
    }
    return {serial_, latest, filtered,
            freshness_ms_ && count_ != 0 && now - last_ms_ <= freshness_ms_};
}
const char *Key::label() const {
    static constexpr struct {
        uint8_t code;
        const char *name;
    } KEYS[] = {{0x16, "1"},    {0x19, "2"},     {0x0d, "3"},  {0x0c, "4"},    {0x18, "5"},
                {0x5e, "6"},    {0x08, "7"},     {0x1c, "8"},  {0x5a, "9"},    {0x42, "0"},
                {0x4a, "BACK"}, {0x45, "POWER"}, {0x46, "UP"}, {0x47, "MODE"}, {0x44, "PREV"},
                {0x40, "PLAY"}, {0x43, "NEXT"},  {7, "VOL-"},  {0x15, "DOWN"}, {9, "VOL+"}};
    for (auto k : KEYS)
        if (!address && code == k.code)
            return k.name;
    return "UNKNOWN";
}
bool Nec::finish(uint32_t now, Key &key, bool repeat) {
    part_ = Part::Idle;
    if (repeat) {
        if (!known_ || now - last_key_ > 160000) {
            ++errors;
            return false;
        }
    } else {
        if (((word_ ^ (word_ >> 8)) & 0x00ff00ff) != 0x00ff00ff) {
            known_ = false;
            ++errors;
            return false;
        }
        key_ = {uint8_t(word_), uint8_t(word_ >> 16), false};
        known_ = true;
    }
    key = key_;
    key.repeat = repeat;
    last_key_ = now;
    return true;
}
bool Nec::edge(uint32_t now, bool high, Key &key) {
    auto dt = now - last_edge_;
    last_edge_ = now;
    auto within = [dt](unsigned us) { return dt >= us * 3 / 4 && dt <= us * 5 / 4; };
    if (high && within(9000)) {
        part_ = Part::Space;
        return false;
    }
    switch (part_) {
    case Part::Idle:
        return false;
    case Part::Space:
        if (!high && within(4500)) {
            word_ = 0;
            bits_ = 0;
            part_ = Part::Mark;
            return false;
        }
        if (!high && within(2250)) {
            part_ = Part::Repeat;
            return false;
        }
        break;
    case Part::Mark:
        if (high && within(560)) {
            part_ = Part::Bit;
            return false;
        }
        break;
    case Part::Bit:
        if (!high && (within(560) || within(1690))) {
            if (within(1690))
                word_ |= uint32_t(1) << bits_;
            part_ = ++bits_ == 32 ? Part::End : Part::Mark;
            return false;
        }
        break;
    case Part::End:
    case Part::Repeat:
        if (high && within(560))
            return finish(now, key, part_ == Part::Repeat);
        break;
    }
    ++errors;
    part_ = Part::Idle;
    return false;
}
bool Nec::poll(uint32_t now, Key &key) {
    if (known_ && now - last_key_ > 160000)
        known_ = false;
    // Some receivers omit the trailing mark. The complement fixes the last bit.
    if (part_ == Part::Bit && bits_ == 31 && now - last_edge_ > 2500) {
        if (!(word_ & (1u << 23)))
            word_ |= 1u << 31;
        return finish(now, key, false);
    }
    if (part_ != Part::Idle && now - last_edge_ > 12000) {
        part_ = Part::Idle;
        ++errors;
    }
    return false;
}
} // namespace trail
