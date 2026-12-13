#pragma once
#include "board.h"
#include "settings.hpp"

namespace trail {
// Preserve the near/far hysteresis between polls. The diagnostic image uses
// the pulse width directly; driving uses the more conservative range estimate.
inline Range measure(Mode mode, Echo &echo, uint32_t now, bool &near) {
    uint32_t duration;
    if (ping(&duration)) {
        diagnostics.echo_us = duration;
        if (echo.pulse(now, duration) && mode == Mode::Sonar)
            near = duration <= (near ? 2200u : 2000u);
        diagnostics.missed = echo.timeouts;
        diagnostics.rejected = echo.rejected;
    }
    auto r = echo.read(now);
    diagnostics.distance_mm = r.nearest();
    if (!r.fresh)
        near = false;
    else if (mode != Mode::Sonar)
        near = r.nearest() <= (near ? settings::COURSE.clear_mm : settings::COURSE.near_mm);
    return r;
}
} // namespace trail
