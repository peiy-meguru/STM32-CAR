#include "trail/navigation.hpp"
#include <algorithm>
#include <cstdlib>
namespace trail {
bool Tuning::valid() const {
    return kp >= 0 && kp <= 8192 && ki >= 0 && ki <= 8192 && kd >= 0 && kd <= 1024 && peak >= 300 &&
           peak <= 1000 && trim >= -250 && trim <= 250 && left_scale >= 100 && left_scale <= 1000 &&
           right_scale >= 100 && right_scale <= 1000;
}
int Tracker::estimate(Line line, const Tuning &cfg) {
    auto &s = state_;
    s.position = line.position();
    s.lost_ms = line.black == 0 && cfg.search_white ? s.lost_ms + 10 : 0;
    s.uncertain_ms = line.black == 9 || line.black == 15 ? s.uncertain_ms + 10 : 0;
    if (s.lost_ms)
        return previous_ < 0 ? -650 : 650;
    if (s.uncertain_ms) {
        if (s.uncertain_ms > 40)
            return 0;
        int vote = 0;
        for (auto h : history_)
            vote += h;
        return vote == 0 ? 0 : (vote > 0 ? 350 : -350);
    }
    int error = s.position;
    if (cfg.sharp) {
        switch (line.black) {
        case 1:
            error = -1000;
            break;
        case 2:
            error = -333;
            break;
        case 4:
            error = 222;
            break;
        case 8:
            error = 1000;
            break;
        }
    }
    history_[samples_] = (error > 0) - (error < 0);
    samples_ = (samples_ + 1) % 6;
    return error;
}
Drive Tracker::steer(Line line, const Tuning &cfg) {
    if (!line.valid || !cfg.valid()) {
        *this = Tracker{};
        return {};
    }
    auto &s = state_;
    s.error = estimate(line, cfg);
    int change = ready_ ? (s.error - previous_) * 100 : 0;
    ready_ = true;
    previous_ = s.error;
    s.derivative = (3 * s.derivative + change) / 4;
    // Freeze integration while clipped; leak old bias when centered.
    if (!s.error || s.lost_ms || s.uncertain_ms)
        s.integral = s.integral * 7 / 8;
    else if (!s.saturated)
        s.integral = std::clamp(s.integral + s.error / 100, -2000, 2000);
    int u = (cfg.kp * s.error + cfg.ki * s.integral + cfg.kd * s.derivative) / 1024;
    s.steering = std::clamp(u, -1000, 1000);
    int a = std::abs(s.error);
    if (!ramp_ms_)
        s.trim = cfg.trim;
    // Ramp and adaptation use separate clocks: adaptation continues after startup.
    ramp_ms_ = std::min(1000, ramp_ms_ + 10);
    trim_ticks_ = (trim_ticks_ + 1) % 10;
    if (cfg.adapt && !trim_ticks_ && line.centered() && a <= 250)
        s.trim = std::clamp(s.trim + s.error / 30, -250, 250);
    int base = cfg.sharp ? (a > 750 ? 400 : a > 350 ? 600 : a ? 900 : 1000) : 1000 - a * 2 / 5;
    if (s.lost_ms)
        base = 0;
    int l = base + s.steering + s.trim, r = base - s.steering - s.trim;
    if (cfg.sharp) {
        if (s.steering < 0)
            l += 3 * s.steering;
        else
            r -= 3 * s.steering;
    }
    int ceiling = std::min(cfg.peak, 300 + ramp_ms_ * 3);
    // Common scaling preserves curvature. Only a clipped PID value loses gain information.
    s.saturated = u != s.steering;
    return Drive{l, r}.limited(ceiling);
}
} // namespace trail
