#pragma once
#include "trail/navigation.hpp"

// Settings for the application images. Library consumers pass their own values
// to Mission; changing this file does not change the library or simulator defaults.
namespace trail::settings {
constexpr unsigned ROTATION = 0; // quarter-turns
constexpr bool VOTE = true;      // Electrical polarity is handled by the board adapter.

constexpr Tuning tracking() {
    Tuning t;
    t.peak = 500; // Review recordings before moving to 750 and then 1000.
    t.trim = 0;
    return t;
}
constexpr Course detour() {
    Course c;
    c.side = 1;
    return c;
}
constexpr Tuning SETTINGS = tracking();
constexpr Course COURSE = detour();
static_assert(ROTATION < 4);
} // namespace trail::settings
