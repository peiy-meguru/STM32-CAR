#include "recording.hpp"
#include "settings.hpp"
#ifdef TRAIL_SUPERVISED
#include "supervisor.hpp"
#endif
using namespace trail::settings;
using namespace trail;
namespace trail {
Mailbox trail_export{};
Ring trail_ring{};
} // namespace trail
namespace {
constexpr Mode MODE = Mode::TRAIL_MODE;
[[noreturn]] void failed(unsigned code) {
    diagnostics.status = code;
    for (;;)
        ++diagnostics.heartbeat;
}
void receive(DisplayData &view, Nec &receiver) {
    Edge edge;
    while (pop_edge(&edge))
        if (receiver.edge(edge.us, edge.high, view.key))
            ++diagnostics.keys;
    if (receiver.poll(micros(), view.key))
        ++diagnostics.keys;
    diagnostics.decode_errors = receiver.errors;
}
void measure(DisplayData &view, Echo &echo, uint32_t now) {
    uint32_t duration;
    if (ping(&duration)) {
        diagnostics.echo_us = duration;
        if (echo.pulse(now, duration) && MODE == Mode::Sonar)
            view.near = duration <= (view.near ? 2200u : 2000u);
        diagnostics.missed = echo.timeouts;
        diagnostics.rejected = echo.rejected;
    }
    auto r = echo.read(now);
    view.input.range = r;
    diagnostics.distance_mm = r.nearest();
    if (!r.fresh)
        view.near = false;
    else if (MODE != Mode::Sonar)
        view.near = r.nearest() <= (view.near ? COURSE.clear_mm : COURSE.near_mm);
}
} // namespace
int main() {
    constexpr bool REFLECT = tracks(MODE) || MODE == Mode::Infrared;
    if (!board_start(moves(MODE), REFLECT, measures(MODE), MODE == Mode::Remote))
        failed(1);
    Flash<records(MODE)> chip;
    Journal log(chip);
    // Export must work even with the panel disconnected.
    if constexpr (MODE == Mode::Export)
        serve(log);
    if (!panel_start(ROTATION))
        failed(2);
    Screen lcd(ROTATION);
    DisplayData view;
    if constexpr (MODE == Mode::Display)
        lcd.bars(true, 0);
    else
        lcd.draw(MODE, view);
    backlight();
    Recorder recorder(log, MODE == Mode::Step);
    if constexpr (records(MODE))
        recorder.open();
    Echo echo;
    Nec receiver;
    Button button;
    Reflectance reflect;
#ifdef TRAIL_SUPERVISED
    Supervisor mission(SETTINGS, COURSE);
#else
    Mission mission(MODE, SETTINGS, COURSE);
#endif
    uint32_t last = millis(), paint = last, tick = 0;
    diagnostics.status = 3;
    for (;;) {
        uint32_t now = millis();
        if constexpr (measures(MODE))
            measure(view, echo, now);
        if constexpr (MODE == Mode::Remote)
            receive(view, receiver);
        unsigned dt = now - last;
        if (dt < 10)
            continue;
        // Preserve the phase of the control clock. Do not replay a late input
        // several times: it could advance a timed manoeuvre without feedback.
        view.input.on_time = dt < 20;
        if (dt >= 20 && view.motion.active())
            ++diagnostics.deadlines;
        tick += dt / 10;
        last += 10 * (dt / 10);
        ++diagnostics.heartbeat;
        if constexpr (REFLECT)
            view.input.line = reflect.sample(sensors(), true, BLACK_HIGH, VOTE);
        view.input.pressed = button.press(now, key_down());
        if constexpr (records(MODE))
            recorder.gate(view, button.down(), now);
        if constexpr (moves(MODE)) {
            auto previous = view.motion.phase;
            view.motion = mission.tick(view.input);
            view.feedback = mission.feedback();
#ifdef TRAIL_SUPERVISED
            diagnostics.supervisor = unsigned(mission.state());
#endif
            // Commit wheel state before sampling pins for the same log row.
            auto output = encode(view.motion.applied);
            wheels(output.pins, output.en1, output.en2);
            diagnostics.phase = unsigned(view.motion.phase);
            diagnostics.fault = unsigned(view.motion.fault);
            if constexpr (records(MODE))
                recorder.sample(view, previous, tick);
        }
        if constexpr (MODE == Mode::Display) {
            if (now - paint >= 500) {
                paint = now;
                lcd.bars(false, now / 500);
            }
        } else if (now - paint >= 100 && !(MODE == Mode::Step && view.motion.active())) {
            paint = now;
            lcd.draw(MODE, view);
        }
    }
}
