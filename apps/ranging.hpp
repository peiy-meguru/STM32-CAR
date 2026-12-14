#pragma once
#include "board.h"
#include "settings.h"
#include "settings.hpp"

namespace trail {
// Preserve near/far hysteresis between polls. The board adapter keeps raw pulse
// timing in diagnostics; this application path only handles normalized millimetres.
inline Range measure(RangeFilter &echo, uint32_t now, bool &is_near) {
    uint32_t millimeters;
    if (range_mm(&millimeters))
        echo.sample(now, true, (int)millimeters);
    auto r = echo.read(now);
    diagnostics.distance_mm = r.nearest();
    if (!r.fresh)
        is_near = false;
    else {
        const int threshold =
            static_cast<int>(is_near ? TRAIL_F103_SONAR_CLEAR_MM : TRAIL_F103_SONAR_ALERT_MM);
        is_near = r.nearest() <= threshold;
    }
    return r;
}
} // namespace trail
