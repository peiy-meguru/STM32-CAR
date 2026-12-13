#include "recording.hpp"
#include "memory.hpp"
#include <cstdio>
using namespace trail;
volatile Diagnostics diagnostics{};
namespace trail {
Ring trail_ring{};
}
bool nor_start() {
    return true;
}
uint32_t millis() {
    return 0;
}
static Bridge pins;
Levels levels() {
    // Include the instantaneous EN levels at a nonzero PWM phase. Stopped
    // samples must also reflect the most recently applied bridge command.
    unsigned d = (pins.pins >> 3) | (pins.enabled(1, 33) << 1) | (pins.enabled(2, 33) << 2);
    return {uint8_t(pins.pins & 7), uint8_t(d), 33};
}

// Exercise the firmware's actual ordering with a NOR substitute and a wrapping timer.
int main(int argc, char **argv) {
    Memory mem;
    Journal log(mem);
    uint32_t tick = 65530;
    for (auto mode : {Mode::Step, Mode::Record}) {
        Recorder recorder(log, mode == Mode::Step);
        recorder.open();
        Mission mission(mode);
        DisplayData view;
        view.input.line = {2, 2, true};
        unsigned before = log.count();
        for (int i = 0; i < 200; ++i, ++tick) {
            auto prev = view.motion.phase;
            view.input.pressed = i == 0 || i == 43;
            recorder.gate(view, view.input.pressed, tick * 10);
            view.motion = mission.tick(view.input);
            view.feedback = mission.feedback();
            pins = encode(view.motion.applied);
            recorder.sample(view, prev, tick);
            CHECK(view.motion.fault == Fault::None);
            if (!view.motion.active())
                break;
            if (mode == Mode::Step)
                CHECK(log.count() == before);
        }
        CHECK(log.count() - before == (mode == Mode::Step ? 25 : 7));
        tick += 30;
    }
    if (argc == 2) {
        std::vector<uint8_t> bytes(log.span());
        CHECK(log.extract(0, bytes.data(), bytes.size()));
        auto file = std::fopen(argv[1], "wb");
        CHECK(file && std::fwrite(bytes.data(), 1, bytes.size(), file) == bytes.size());
        CHECK(std::fclose(file) == 0);
    }
    // A blank chip which fails formatting must inhibit launch.
    Memory failed;
    failed.fail = 1;
    Journal broken(failed);
    Recorder recorder(broken, true);
    recorder.open();
    DisplayData view;
    view.input.pressed = true;
    recorder.gate(view, true, 100);
    CHECK(!view.input.pressed && !view.input.storage_ok);
}
