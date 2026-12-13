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
    Reflectance sensors{};
    bool first = true;
};
} // namespace
TRAIL_API Experiment *trail_create(const int *v, int count, int mode) {
    if (!v || count != 11 || mode < 0 || mode > 2)
        return nullptr;
    Tuning cfg{v[0],       v[1],       v[2],       v[3], v[4], bool(v[5]),
               bool(v[6]), bool(v[7]), bool(v[8]), v[9], v[10]};
    if (!cfg.valid())
        return nullptr;
    constexpr Mode modes[] = {Mode::Follow, Mode::Step, Mode::Repeat};
    return new (std::nothrow) Experiment{Mission(modes[mode], cfg)};
}
TRAIL_API void trail_free(Experiment *ctx) {
    delete ctx;
}
TRAIL_API bool trail_tick(Experiment *ctx, int mask, bool press, int *out, int count) {
    if (!ctx || !out || count != 9 || mask < 0 || mask > 15)
        return false;
    if (ctx->first) {
        // A stationary vehicle already has a full debounce window at launch.
        ctx->sensors.sample(mask);
        ctx->sensors.sample(mask);
        ctx->first = false;
    }
    Input in{ctx->sensors.sample(mask)};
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
