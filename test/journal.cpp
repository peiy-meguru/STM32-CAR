#include "trail/journal.hpp"
#include "check.hpp"
#include <cstring>
#include <vector>
using namespace trail;
struct Memory : Nor {
    std::vector<uint8_t> bytes = std::vector<uint8_t>(16 * Journal::REGION, 255);
    int writes = 0, fail = 0, erases = 0;
    bool read(uint32_t at, void *p, unsigned n) override {
        CHECK(at + n <= bytes.size());
        std::memcpy(p, &bytes[at], n);
        return true;
    }
    bool program(uint32_t at, const void *src, unsigned n) override {
        CHECK(at / 256 == (at + n - 1) / 256);
        if (++writes == fail)
            return false;
        for (unsigned i = 0; i < n; i++)
            bytes.at(at + i) &= static_cast<const uint8_t *>(src)[i];
        return true;
    }
    bool erase(uint32_t at, unsigned n) override {
        CHECK(at >= 14 * Journal::REGION && at + n <= 15 * Journal::REGION && at % n == 0);
        ++erases;
        if (n == 4096)
            std::memset(&bytes[at], 255, n);
        return true;
    }
};
int main() {
    Memory mem;
    mem.bytes.back() = 42;
    Journal log(mem);
    CHECK(!log.open(false) && !mem.writes);
    CHECK(log.open(true) && log.base() == 14 * Journal::REGION);
    CHECK(!log.recycle(true, true, 25));
    Ring ring{};
    for (unsigned i = 1; i <= 515; i++) {
        auto r = snapshot({}, {}, {}, i, i, 255);
        ring.publish(r);
        if (i <= 3)
            CHECK(log.append(r));
    }
    CHECK(ring.overwritten == 3 && ring.rows[2].commit == 515);
    // Fourth frame crosses a page. Lose power immediately before sealing it.
    mem.fail = mem.writes + 3;
    auto last = ring.rows[2];
    CHECK(!log.append(last) && !log.free_slots());
    mem.bytes.back() = 255;
    CHECK(log.open(true) && log.count() == 3 && log.span() == 320);
    CHECK(log.next_sequence() == 4 && log.next_session() == 0 && log.append(last));
    int before = mem.writes;
    CHECK(log.open(false) && log.count() == 4 && log.next_sequence() == 516);
    CHECK(!log.append(last) && mem.writes == before);
    Frame frame{};
    CHECK(log.extract(320, &frame, 80) && frame.payload.sequence == 515 &&
          frame.seal == Journal::SEAL);
    CHECK(!log.extract(321, &frame, 80));
    mem.bytes[log.base() + Journal::REGION - 1] = 0;
    CHECK(log.open(true) && !log.free_slots() && !log.append(last));
    CHECK(!log.recycle(false, true, 1) && !log.recycle(true, false, 1) && !mem.erases);
    CHECK(log.recycle(true, true, 25) && log.free_slots() == 13104 && mem.erases > 16);
    Confirmation c;
    CHECK(!c.update(10, true, true) && !c.update(30, false, false) && c.update(100, true, true));
    CHECK(!c.update(200, true, true) && c.update(3200, false, true));
    CHECK(!c.update(3300, true, true) && !c.update(3400, false, false) &&
          !c.update(6400, false, false) && !c.armed());
}
