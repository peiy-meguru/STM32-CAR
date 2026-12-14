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
static TrailMotorOutput pins{};
static TrailWiring test_wiring = TRAIL_WIRING_DEFAULT;
Levels levels() {
    // Include the instantaneous EN levels at a nonzero PWM phase. Stopped
    // samples must also reflect the most recently applied bridge command.
    unsigned d = (pins.directions >> 3) | ((33u * 10u < pins.right_enable) << 1) |
                 ((33u * 10u < pins.left_enable) << 2);
    return {uint8_t(pins.directions & 7), uint8_t(d), 33};
}

// Exercise the firmware's actual ordering with a NOR substitute and a wrapping timer.
int main(int argc, char **argv) {
    // Inject a synthetic nonlinear physical-wheel curve and verify the recorder
    // stores adapter output while its logical command remains unchanged.
    test_wiring.left_wheel_curve.pwm_permille[2] = 800;
    Memory calibrated_memory;
    Journal calibrated_log(calibrated_memory);
    Recorder calibrated_recorder(calibrated_log, false);
    calibrated_recorder.open();
    DisplayData calibrated_view;
    calibrated_view.motion.phase = Phase::Run;
    calibrated_view.motion.applied = {1000, 1000, false};
    auto calibrated_output = trail_wiring_drive(&test_wiring, 1000, 1000, false);
    pins = calibrated_output;
    calibrated_recorder.sample(calibrated_view, Phase::Idle, 1, calibrated_output);
    Frame calibrated_frame{};
    CHECK(calibrated_log.count() == 1 && calibrated_log.extract(0, &calibrated_frame, 80));
    CHECK(calibrated_frame.payload.tag == MOTION_ADAPTED_RECORD_TAG);
    CHECK(calibrated_frame.payload.output_left == 1000 &&
          calibrated_frame.payload.output_right == 1000);
    CHECK(calibrated_frame.payload.left_en == 800 && calibrated_frame.payload.right_en == 1000);
    CHECK(calibrated_frame.payload.left_state == 2 && calibrated_frame.payload.right_state == 1);

    Memory mem;
    Journal log(mem);
    uint32_t tick = 65530;
    for (auto mode : {Mode::Step, Mode::Record}) {
        Recorder recorder(log, mode == Mode::Step);
        recorder.open();
        Mission mission(mode);
        DisplayData view;
        view.input.line = {2, 2, true, -245};
        unsigned before = log.count();
        for (int i = 0; i < 200; ++i, ++tick) {
            auto prev = view.motion.phase;
            view.input.pressed = i == 0 || i == 43;
            recorder.gate(view, view.input.pressed, tick * 10);
            view.motion = mission.tick(view.input);
            view.feedback = mission.feedback();
            pins = trail_wiring_drive(&test_wiring, view.motion.applied.left,
                                      view.motion.applied.right, view.motion.applied.brake);
            recorder.sample(view, prev, tick, pins);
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
