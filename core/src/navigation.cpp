#include "trail/navigation.hpp"
#include <algorithm>
#include <cmath>
namespace trail {
const char *name(Phase p) {
    constexpr const char *NAMES[] = {"IDLE", "RUN",  "BRAKE",  "STOP",     "REVERSE", "RIGHT",
                                     "LEFT", "OUT",  "OFFSET", "PARALLEL", "PASS",    "VERIFY",
                                     "IN",   "SEEK", "ALIGN",  "FAULT"};
    return NAMES[static_cast<unsigned>(p)];
}
bool Course::valid() const {
    return left_ratio > 0 && left_ratio <= 1000 && (side == 1 || side == -1) &&
           emergency_mm >= 20 && emergency_mm < near_mm && near_mm >= 40 && near_mm < clear_mm &&
           clear_mm < approach_mm && approach_mm <= 4000 && confirmations >= 1 &&
           confirmations <= 10 && clearance_mm > 0 && clearance_mm < 1000 && speed_mm_s >= 50 &&
           speed_mm_s <= 3000 && turn_deg_s >= 20 && turn_deg_s <= 500 && turn_ms >= 10 &&
           turn_ms <= 1000 && offset_ms >= 10 && offset_ms <= 5000 && pass_ms >= 10 &&
           pass_ms <= 5000 && seek_ms >= 10 && seek_ms <= 5000;
}
void Mission::enter(Phase phase) {
    elapsed_ = 0;
    clear_ = false;
    motion_.phase = phase;
    if (phase == Phase::Run) {
        tracker_ = Tracker{};
        motion_.limit = tracks(mode_) ? tune_.peak : 1000;
        hits_ = last_mm_ = 0;
        approaching_ = false;
    }
}
void Mission::stop(Fault fault) {
    motion_.fault = fault;
    enter(Phase::Brake);
}
void Mission::observe(int mm) {
    const auto &c = course_;
    if (mm >= c.approach_mm || mm > last_mm_ + 30)
        approaching_ = false;
    if (last_mm_ - mm >= 8 || mm <= c.near_mm)
        approaching_ = true;
    last_mm_ = mm;
    int peak = tracks(mode_) ? tune_.peak : 1000;
    int span = c.approach_mm - c.near_mm;
    motion_.limit =
        approaching_ ? 300 + (peak - 300) * std::clamp(mm - c.near_mm, 0, span) / span : peak;
    if (mm >= c.clear_mm)
        hits_ = 0;
    if (mm <= c.near_mm && ++hits_ >= c.confirmations) {
        obstacle_ = mm;
        side_ = c.side;
        right_mm_ = left_mm_ = 0;
        enter(Phase::Stop);
    }
}
void Mission::detour(const Input &in) {
    const auto &c = course_;
    bool timed = mode_ == Mode::Straight;
    int mm = in.range.nearest();
    // A pivot changes the sensor's field of view. Never carry a clearance
    // decision across that boundary, or drive into a new close obstruction.
    if (new_echo_) {
        clear_ = mm >= c.clear_mm;
        bool translating = motion_.phase == Phase::Offset || motion_.phase == Phase::Pass ||
                           motion_.phase == Phase::Seek;
        if (translating && mm <= c.emergency_mm) {
            stop(Fault::Blocked);
            return;
        }
    }
    switch (motion_.phase) {
    case Phase::Stop:
        if (elapsed_ >= 150)
            enter(timed ? Phase::Reverse : Phase::Out);
        break;
    case Phase::Reverse:
        if (elapsed_ >= 250)
            enter(Phase::Right);
        break;
    case Phase::Right:
    case Phase::Left: {
        bool right = motion_.phase == Phase::Right;
        // The first half of a left sweep retraces the right sweep.
        if (new_echo_ && (right || elapsed_ > 450)) {
            int &best = right ? right_mm_ : left_mm_;
            best = std::max(best, mm);
        }
        if (right && right_mm_ < 350) {
            if (elapsed_ >= 450)
                enter(Phase::Left);
            break;
        }
        if (!right && left_mm_ < 350 && elapsed_ < 900)
            break;
        if (std::max(right_mm_, left_mm_) <= 200) {
            stop(Fault::Blocked);
            break;
        }
        side_ = right_mm_ >= left_mm_ ? 1 : -1;
        int heading = right ? elapsed_ : 450 - elapsed_;
        // Convert radians to milliseconds of pivot; subtract the signed scan already made.
        turn_ = std::clamp(
            int(std::atan(float(c.clearance_mm) / obstacle_) * 57295.78f / c.turn_deg_s), 20, 600);
        turn_ = (turn_ + 9) / 10 * 10;
        delta_ = side_ * turn_ - heading;
        offset_ = (obstacle_ + 150) * 1000 / c.speed_mm_s;
        enter(delta_ ? Phase::Out : Phase::Offset);
        break;
    }
    case Phase::Out:
        if (timed) {
            if (elapsed_ >= std::abs(delta_))
                enter(Phase::Offset);
        } else if (elapsed_ >= c.turn_ms && clear_) {
            turn_ = elapsed_;
            offset_ = c.offset_ms;
            enter(Phase::Offset);
        } else if (elapsed_ >= c.turn_ms + 600)
            stop(Fault::Blocked);
        break;
    case Phase::Offset:
        if (elapsed_ >= offset_)
            enter(Phase::Parallel);
        break;
    case Phase::Parallel:
        if (elapsed_ >= turn_)
            enter(Phase::Pass);
        break;
    case Phase::Pass:
        if (elapsed_ >= c.pass_ms)
            enter(timed ? Phase::Verify : Phase::In);
        break;
    case Phase::Verify:
        if (clear_)
            enter(Phase::In);
        else if (elapsed_ >= 1500)
            stop(Fault::Blocked);
        break;
    case Phase::In:
        if (elapsed_ >= turn_)
            enter(Phase::Seek);
        break;
    case Phase::Seek:
        if (timed ? elapsed_ >= 120 : in.line.centered())
            enter(Phase::Align);
        else if (elapsed_ >= c.seek_ms)
            stop(Fault::Lost);
        break;
    case Phase::Align:
        if (elapsed_ >= turn_)
            enter(Phase::Run);
        break;
    default:
        break;
    }
}
void Mission::advance(const Input &in) {
    auto &m = motion_;
    if (m.phase == Phase::Fault)
        return;
    if (m.phase == Phase::Idle) {
        if (!in.pressed || !moves(mode_))
            return;
        if (!course_.valid() || !tune_.valid()) {
            m.fault = Fault::Config;
            enter(Phase::Fault);
            return;
        }
        repeat_ = mode_ == Mode::Repeat;
        m.cruise_ms = 0;
        serial_ = in.range.serial - 1;
        enter(Phase::Run);
    } else if (m.phase == Phase::Brake) {
        if (in.pressed)
            repeat_ = false;
        if (elapsed_ >= 120)
            enter(m.fault != Fault::None ? Phase::Fault : repeat_ ? Phase::Run : Phase::Idle);
        if (m.phase != Phase::Run)
            return;
    } else if (in.pressed) {
        repeat_ = false;
        stop();
        return;
    }
    if (!in.on_time) {
        stop(Fault::Deadline);
        return;
    }
    if (records(mode_) && !in.storage_ok) {
        stop(Fault::Storage);
        return;
    }
    if (tracks(mode_) && !in.line.valid) {
        stop(Fault::Sensor);
        return;
    }
    if (measures(mode_) && (!in.range.fresh || in.range.nearest() <= 0)) {
        stop(Fault::Range);
        return;
    }
    new_echo_ = serial_ != in.range.serial;
    serial_ = in.range.serial;
    if (m.phase != Phase::Run) {
        detour(in);
        return;
    }
    if ((mode_ == Mode::Straight && m.cruise_ms >= STRAIGHT_MS) ||
        (mode_ == Mode::Ratio && m.cruise_ms >= RATIO_MS) ||
        ((mode_ == Mode::Step || mode_ == Mode::Repeat) && elapsed_ >= 120)) {
        stop();
        return;
    }
    if (measures(mode_) && new_echo_)
        observe(in.range.nearest());
}
Drive Mission::command(const Input &in) {
    auto forward = [this](int speed) { return Drive{speed * course_.left_ratio / 1000, speed}; };
    auto pivot = [](int sign) { return Drive{350 * sign, -350 * sign}; };
    switch (motion_.phase) {
    case Phase::Run:
        if (mode_ == Mode::Ratio)
            return {500, 1000};
        if (mode_ == Mode::Ramp) {
            int speed = 150 + 10 * ((elapsed_ / 1000) % 86);
            return {speed, speed};
        }
        if (mode_ == Mode::Straight)
            return forward(1000);
        return tracker_.steer(in.line, tune_);
    case Phase::Stop:
    case Phase::Verify:
    case Phase::Brake:
        return Drive::hold();
    case Phase::Reverse:
        return forward(-800);
    case Phase::Right:
        return pivot(1);
    case Phase::Left:
        return pivot(-1);
    case Phase::Out:
        return pivot(mode_ == Mode::Straight ? (delta_ > 0 ? 1 : -1) : side_);
    case Phase::Parallel:
    case Phase::In:
        return pivot(-side_);
    case Phase::Align:
        return pivot(side_);
    case Phase::Seek:
        return forward(600);
    case Phase::Offset:
    case Phase::Pass:
        return forward(800);
    default:
        return {};
    }
}
Motion Mission::tick(const Input &in) {
    advance(in);
    auto &m = motion_;
    m.request = command(in);
    if (m.phase == Phase::Run && feedback().lost_ms >= 500) {
        stop(Fault::Lost);
        m.request = Drive::hold();
    }
    if (m.phase == Phase::Run)
        m.cruise_ms += 10;
    m.applied = m.request.limited(m.phase == Phase::Run ? m.limit : 1000);
    if (m.phase == Phase::Run && tracks(mode_)) {
        m.applied.left = m.applied.left * tune_.left_scale / 1000;
        m.applied.right = m.applied.right * tune_.right_scale / 1000;
    }
    if (tune_.swap)
        std::swap(m.applied.left, m.applied.right);
    elapsed_ = (elapsed_ + 10) % 86000;
    return m;
}
} // namespace trail
