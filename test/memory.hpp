#pragma once
#include "check.hpp"
#include "trail/journal.hpp"
#include <cstring>
#include <vector>
namespace trail {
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
} // namespace trail
