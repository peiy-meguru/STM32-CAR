#pragma once
#include "board.h"
#include "trail/navigation.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace trail {
struct DisplayData {
    Input input{};
    Motion motion{};
    TrailMotorOutput motor_output{}; // Adapter-confirmed output, for diagnostics only.
    Feedback feedback{};
    Key key{};
    const char *message = "READY";
    bool is_near = false;
    unsigned dropped = 0;
};
class Screen {
    static constexpr unsigned WHITE = 0xffff, GRAY = 0x39e7, CYAN = 0x07ff, YELLOW = 0xffe0,
                              RED = 0xf800;
    char cache_[10][20]{};
    unsigned width_, height_, old_mask_ = 255, old_bar_ = 0;
    static unsigned glyph(char ch) {
        // Each octal digit describes a row of three pixels, top first.
        constexpr unsigned letters[] = {027575, 065656, 034443, 065556, 074647, 074644, 034553,
                                        055755, 072227, 011152, 055655, 044447, 057755, 075555,
                                        025552, 065644, 025573, 065655, 034217, 072222, 055557,
                                        055552, 055775, 055255, 055222, 071247};
        constexpr unsigned digits[] = {075557, 026227, 071747, 071717, 055711,
                                       074717, 074757, 071111, 075757, 075717};
        if (ch >= '0' && ch <= '9')
            return digits[ch - '0'];
        if (ch >= 'A' && ch <= 'Z')
            return letters[ch - 'A'];
        return ch == '-'   ? 00700
               : ch == '+' ? 02720
               : ch == ':' ? 02020
               : ch == '%' ? 051245
               : ch == '.' ? 02
                           : 0;
    }
    template <class... A> void line(unsigned index, const char *format, A... args) {
        char text[64]{};
        std::snprintf(text, sizeof text, format, args...);
        unsigned pitch = height_ / 12, scale = pitch / 6;
        for (unsigned i = 0; i < 20; i++) {
            if (cache_[index][i] == text[i])
                continue;
            cache_[index][i] = text[i];
            unsigned bits = glyph(text[i]), x = i * width_ / 20, y = index * pitch;
            for (unsigned k = 0; k < 15; k++)
                pixels(x + k % 3 * scale, y + k / 3 * scale, scale, scale,
                       bits & (1u << (14 - k)) ? (index ? WHITE : CYAN) : 0);
        }
    }

  public:
    explicit Screen(unsigned orientation = 0)
        : width_(orientation % 2 ? 320 : 240), height_(560 - width_) {}
    void bars(bool initial, unsigned beat) {
        constexpr unsigned colors[] = {WHITE, YELLOW, RED, 0x07e0, 0x001f};
        if (initial)
            for (unsigned k = 0; k < 5; k++)
                pixels(k * width_ / 5, 0, width_ / 5, height_ - 32, colors[k]);
        pixels(width_ / 2 - 12, height_ - 28, 24, 24, colors[beat % 5]);
    }
    void draw(Mode mode, const DisplayData &d) {
        auto m = d.motion;
        auto f = d.feedback;
        auto in = d.input;
        auto io = levels();
        line(0, "%s %s", name(m.phase), d.message);
        if (mode == Mode::Remote) {
            line(1, "KEY %s", diagnostics.keys ? d.key.label() : "WAIT");
            line(2, "ADDR %02X CODE %02X", unsigned(d.key.address), unsigned(d.key.code));
            line(3, "%s N %u", d.key.repeat ? "REPEAT" : "PRESS", unsigned(diagnostics.keys));
            line(4, "ERR %u DROP %u", unsigned(diagnostics.decode_errors),
                 unsigned(diagnostics.overflows));
            return;
        }
        // Progress is meaningful only for missions with a fixed cruise budget.
        unsigned seconds = m.cruise_ms / 1000, hundredths = m.cruise_ms / 10 % 100;
        if (mode == Mode::Straight || mode == Mode::Ratio) {
            unsigned duration = mode == Mode::Straight ? STRAIGHT_MS : RATIO_MS;
            line(1, "T %u.%02uS P %u%%", seconds, hundredths, m.cruise_ms * 100 / duration);
        } else if (mode == Mode::Ramp)
            line(1, "T %u.%02uS CMD %u%%", seconds, hundredths,
                 unsigned(std::max(std::abs(m.applied.left), std::abs(m.applied.right))) / 10);
        else if (moves(mode))
            line(1, "T %u.%02uS", seconds, hundredths);
        else
            line(1, "%s", mode == Mode::Sonar ? "ULTRASOUND" : "REFLECTANCE");
        line(2, "REQ %d %d", m.request.left, m.request.right);
        line(3, "OUT %d %d", m.applied.left, m.applied.right);
        line(4, "IO%X%X EN%u/%u", unsigned(io.a), unsigned(io.d),
             unsigned(d.motor_output.right_enable), unsigned(d.motor_output.left_enable));
        line(5, "FAULT %04X LOG %u", unsigned(m.fault), unsigned(diagnostics.log_count));
        if (tracks(mode) || mode == Mode::Infrared) {
            line(6, "RAW %X BLACK %X %s", unsigned(in.line.raw), unsigned(in.line.black),
                 in.line.valid ? "OK" : "STALE");
            line(7, "E %d U %d", f.error, f.steering);
            unsigned mask = in.line.valid ? in.line.black : 16;
            if (mask != old_mask_) {
                for (int k = 0; k < 4; k++) {
                    unsigned x = k * width_ / 4, y = height_ - height_ / 6;
                    pixels(x, y, width_ / 4 - 4, 26, CYAN);
                    pixels(x + 2, y + 2, width_ / 4 - 8, 22,
                           mask == 16        ? GRAY
                           : mask & (1 << k) ? 0
                                             : WHITE);
                }
                old_mask_ = mask;
            }
        }
        if (measures(mode)) {
            if (mode == Mode::Sonar) {
                line(6, "ECHO %u US", unsigned(diagnostics.echo_us));
                line(7, "MISS %u BAD %u", unsigned(diagnostics.missed),
                     unsigned(diagnostics.rejected));
            }
            line(8, "DIST %d MM %s", in.range.nearest(), in.range.fresh ? "OK" : "STALE");
            line(9, "RAW %d MED %d", in.range.raw, in.range.median);
            unsigned bar = m.phase >= Phase::Stop && m.phase < Phase::Fault ? RED
                           : d.is_near                                      ? YELLOW
                                                                            : GRAY;
            if (bar != old_bar_)
                pixels(0, height_ - 10, width_, 10, bar);
            old_bar_ = bar;
        } else if (records(mode)) {
            line(8, "FREE %u", unsigned(diagnostics.free_slots));
            line(9, "DROP %u", d.dropped);
        }
    }
};
} // namespace trail
