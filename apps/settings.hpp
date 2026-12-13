#pragma once
#include "trail/navigation.hpp"

// Settings for the application images. Library consumers pass their own values
// to Mission; changing this file does not change the library or simulator defaults.
namespace trail::settings {
constexpr unsigned ROTATION = 0;     // quarter-turns
constexpr uint8_t BLACK_HIGH = 0x0f; // one polarity bit per probe, bit zero at left
constexpr bool VOTE = true;

constexpr Tuning tracking() {
    Tuning t;
    t.peak = 500; // Review recordings before moving to 750 and then 1000.
    t.trim = 0;
    return t;
}
constexpr Course detour() {
    Course c;
    c.left_ratio = 400; // Straight-line open-loop approximation; calibrate on the chassis.
    c.side = 1;
    return c;
}
constexpr Tuning SETTINGS = tracking();
constexpr Course COURSE = detour();
static_assert(ROTATION < 4 && BLACK_HIGH < 16);
} // namespace trail::settings
