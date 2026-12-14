// Run the production tasks with a desktop FreeRTOS port. Only the hardware
// boundary is simulated. No host wall-clock or target GPIO is needed.
#include "board.h"
#include "check.hpp"
#include "trail/navigation.hpp"
#include <FreeRTOS.h>
#include <task.h>

volatile Diagnostics diagnostics{};
namespace {
unsigned samples = 0;
bool moved = false, stopped = false, displayed = false;
} // namespace

bool board_start(bool drive, bool reflect, bool echo, bool remote) {
    return drive && reflect && echo && !remote;
}
bool panel_start(unsigned) {
    return true;
}
void backlight() {
}
uint32_t millis() {
    return xTaskGetTickCount();
}
uint8_t sensors() {
    return 6;
}
bool key_down() {
    return samples >= 5 && samples < 10;
}
bool range_mm(uint32_t *millimeters) {
    ++samples;
    if (samples == 15) {
        CHECK(moved && !stopped);
        // Wait on the kernel clock so the safety task must time out even
        // without a new sensor frame or a call to the control algorithm.
        vTaskDelay(pdMS_TO_TICKS(40));
        CHECK(stopped && diagnostics.status == 4);
        CHECK(diagnostics.fault == unsigned(trail::Fault::Deadline));
    }
    if (samples == 40) {
        CHECK(displayed && diagnostics.heartbeat == 14);
        CHECK(diagnostics.status == 4);
        // The real application never leaves its scheduler.
        std::_Exit(EXIT_SUCCESS);
    }
    *millimeters = 600;
    return true;
}
TrailMotorOutput wheels(int16_t left, int16_t right, bool brake) {
    if (left || right || brake) {
        CHECK(!stopped && left && right);
        moved = true;
    } else if (moved) {
        stopped = true;
    }
    return {};
}
Levels levels() {
    if (stopped && diagnostics.status == 4)
        displayed = true;
    return {};
}
void pixels(unsigned, unsigned, unsigned, unsigned, uint16_t) {
}
