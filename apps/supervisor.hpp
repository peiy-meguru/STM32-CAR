#pragma once
#include "trail/navigation.hpp"
#include <boost/sml.hpp>

namespace trail {
// Values are also exposed to the debugger through diagnostics.supervisor.
enum class Stage { Idle, Following, Avoiding, Braking, Finished, Fault };

namespace lifecycle {
// The screen and the SML guard must agree about why a start is blocked.
inline const char *blocker(const Input &in, int clearance_mm) {
    if (!in.on_time)
        return "LATE";
    if (!in.line.centered())
        return "CENTER LINE";
    if (in.range.nearest() <= 0)
        return "NO ECHO";
    if (in.range.nearest() < clearance_mm)
        return "TOO CLOSE";
    return nullptr;
}

struct Start {
    const Input &input;
    int clearance_mm;
};
struct Obstacle {};
struct Rejoin {};
struct Brake {};
struct Halt {};
struct Failure {};

struct Rules {
    auto operator()() const {
        using namespace boost::sml;
        auto ready = [](const Start &e) {
            return e.input.pressed && !blocker(e.input, e.clearance_mm);
        };
        // clang-format off
        return make_transition_table(
            *"idle"_s      + event<Start>[ready] = "following"_s,
             "finished"_s  + event<Start>[ready] = "following"_s,
             "following"_s + event<Obstacle>     = "avoiding"_s,
             "avoiding"_s  + event<Rejoin>       = "following"_s,
             "following"_s + event<Brake>        = "braking"_s,
             "avoiding"_s  + event<Brake>        = "braking"_s,
             "braking"_s   + event<Halt>         = "finished"_s,
             "following"_s + event<Failure>      = "fault"_s,
             "braking"_s   + event<Failure>      = "fault"_s
        );
        // clang-format on
    }
};
} // namespace lifecycle

// SML owns permission to launch. Mission owns all motion and braking timers,
// including the distinction between an obstacle stop and a final stop.
class Supervisor {
    boost::sml::sm<lifecycle::Rules> machine_{};
    Mission drive_;
    int clearance_mm_;

  public:
    explicit Supervisor(Tuning tuning = {}, Course course = {})
        : drive_(Mode::Avoid, tuning, course), clearance_mm_(course.clear_mm) {}

    Stage state() const {
        using namespace boost::sml;
        if (machine_.is("idle"_s))
            return Stage::Idle;
        if (machine_.is("following"_s))
            return Stage::Following;
        if (machine_.is("avoiding"_s))
            return Stage::Avoiding;
        if (machine_.is("braking"_s))
            return Stage::Braking;
        if (machine_.is("finished"_s))
            return Stage::Finished;
        return Stage::Fault;
    }

    const char *message(const Input &in) const {
        switch (state()) {
        case Stage::Idle:
        case Stage::Finished:
            if (const auto reason = lifecycle::blocker(in, clearance_mm_))
                return reason;
            return state() == Stage::Idle ? "READY" : "FINISHED";
        case Stage::Following:
            return "TRACK";
        case Stage::Avoiding:
            return "DETOUR";
        case Stage::Braking:
            return "STOPPING";
        default:
            return "RESET";
        }
    }

    // A finish input is a level, never an instruction to start another run.
    Motion tick(Input in, bool finish = false) {
        using namespace lifecycle;
        const auto stage = state();
        if (stage == Stage::Idle || stage == Stage::Finished) {
            if (finish || !machine_.process_event(Start{in, clearance_mm_}))
                return {};
        } else if (finish) {
            in.pressed = true;
        }
        auto motion = drive_.tick(in);
        switch (motion.phase) {
        case Phase::Stop:
            machine_.process_event(Obstacle{});
            break;
        case Phase::Run:
            machine_.process_event(Rejoin{});
            break;
        case Phase::Brake:
            machine_.process_event(Brake{});
            break;
        case Phase::Idle:
            machine_.process_event(Halt{});
            break;
        case Phase::Fault:
            machine_.process_event(Failure{});
            break;
        default:
            break; // Intermediate detour phases stay inside Avoiding.
        }
        return motion;
    }
    const Feedback &feedback() const { return drive_.feedback(); }
};
} // namespace trail
