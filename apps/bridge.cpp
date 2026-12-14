// Host-only C boundary. Each experiment owns its filters and state machine.
#include "trail/navigation.hpp"
#include <new>
#ifdef _WIN32
#define TRAIL_API extern "C" __declspec(dllexport)
#else
#define TRAIL_API extern "C"
#endif
using namespace trail;
namespace {
struct Experiment {
    Mission mission;
    Reflectance sensors;
    uint32_t now_ms = 0, range_serial = 0, range_updated_ms = 0;
    int range_mm = 0;
    bool first = true, has_range = false;
    uint32_t range_freshness_ms;

    Experiment(Mission control, LineGeometry geometry, uint32_t freshness_ms)
        : mission(control), sensors(geometry), range_freshness_ms(freshness_ms) {}
};
Experiment *create(const int *v, int count, int mode, Course course, const int16_t *positions,
                   int range_freshness_ms) {
    if (!v || !positions || count != 8 || mode < 0 || mode > 3 || range_freshness_ms < 1 ||
        range_freshness_ms > 60000)
        return nullptr;
    Tuning cfg{v[0], v[1], v[2], v[3], v[4], bool(v[5]), bool(v[6]), bool(v[7])};
    LineGeometry geometry{{positions[0], positions[1], positions[2], positions[3]}};
    if (!cfg.valid() || !course.valid() || !geometry.valid())
        return nullptr;
    constexpr Mode modes[] = {Mode::Follow, Mode::Step, Mode::Repeat, Mode::Avoid};
    return new (std::nothrow)
        Experiment(Mission(modes[mode], cfg, course), geometry, uint32_t(range_freshness_ms));
}
bool tick(Experiment *ctx, int mask, bool press, int range_mm, int *out, int count) {
    if (!ctx || !out || count != 9 || mask < 0 || mask > 15 || range_mm < -1 ||
        range_mm > MAX_LOGICAL_RANGE_MM)
        return false;
    if (ctx->first) {
        // A stationary vehicle already has a full debounce window at launch.
        ctx->sensors.sample(mask);
        ctx->sensors.sample(mask);
        ctx->first = false;
    }
    Input in{ctx->sensors.sample(mask)};
    // The lab boundary uses logical millimetres; echo timing and conversion stay
    // inside the board adapter. -1 means no new sensor sample this control tick.
    if (range_mm >= 0) {
        ctx->range_mm = range_mm;
        ctx->range_updated_ms = ctx->now_ms;
        ctx->range_serial++;
        ctx->has_range = true;
    }
    in.range = {ctx->range_serial, ctx->range_mm, ctx->range_mm,
                ctx->has_range && ctx->now_ms - ctx->range_updated_ms <= ctx->range_freshness_ms};
    ctx->now_ms += 10;
    in.pressed = press;
    auto m = ctx->mission.tick(in);
    auto &f = ctx->mission.feedback();
    out[0] = m.applied.left;
    out[1] = m.applied.right;
    out[2] = m.applied.brake;
    out[3] = int(m.phase);
    out[4] = int(m.fault);
    out[5] = in.line.black;
    out[6] = f.error;
    out[7] = f.steering;
    out[8] = f.saturated;
    return true;
}
} // namespace
TRAIL_API Experiment *trail_create(const int *v, int count, int mode, const int16_t *positions,
                                   int range_freshness_ms) {
    return mode == 3 ? nullptr : create(v, count, mode, {}, positions, range_freshness_ms);
}
TRAIL_API Experiment *trail_create_avoid(const int *v, int count, int side, int turn_ms,
                                         int offset_ms, const int16_t *positions,
                                         int range_freshness_ms) {
    Course course;
    course.side = side;
    course.turn_ms = turn_ms;
    course.offset_ms = offset_ms;
    return create(v, count, 3, course, positions, range_freshness_ms);
}
TRAIL_API void trail_free(Experiment *ctx) {
    delete ctx;
}
TRAIL_API bool trail_tick(Experiment *ctx, int mask, bool press, int *out, int count) {
    return tick(ctx, mask, press, -1, out, count);
}
TRAIL_API bool trail_tick_range(Experiment *ctx, int mask, bool press, int range_mm, int *out,
                                int count) {
    return tick(ctx, mask, press, range_mm, out, count);
}
