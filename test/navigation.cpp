#include "trail/navigation.hpp"
#include "check.hpp"
#include <initializer_list>
using namespace trail;
int main() {
    Input in{{6, 6, true}, {1, 500, 500, true}, true};
    for (int mask = 0; mask < 16; mask++) {
        constexpr int positions[] = {-1000, -245, 245, 1000};
        int total = 0, count = 0;
        for (int probe = 0; probe < 4; ++probe)
            if (mask & (1 << probe)) {
                total += positions[probe];
                ++count;
            }
        Line line{uint8_t(mask), uint8_t(mask), true, count ? total / count : 0};
        Tracker t;
        for (int i = 0; i < 40; i++) {
            Drive d = t.steer(line, {});
            CHECK(d.left >= -500 && d.right >= -500 && d.left <= 500 && d.right <= 500);
            CHECK((d.left - d.right) * line.position() >= 0);
        }
    }
    // Exercise physical bench profiles without line or range hardware.
    Mission ratio(Mode::Ratio), ramp(Mode::Ramp);
    Input bench;
    for (unsigned tick = 0; tick <= 8600; ++tick) {
        bench.pressed = tick == 0;
        auto r = ramp.tick(bench);
        if (tick == 0 || tick == 8600)
            CHECK(r.applied.left == 150 && r.applied.right == 150);
        if (tick == 8500)
            CHECK(r.applied.left == 1000 && r.applied.right == 1000);
        auto pair = ratio.tick(bench);
        if (tick < 500)
            CHECK(pair.applied.left == 500 && pair.applied.right == 1000);
        else if (tick < 512)
            CHECK(pair.applied.brake && pair.cruise_ms == 5000);
        else
            CHECK(pair.phase == Phase::Idle && !pair.applied.brake);
    }
    // Run a full million milliseconds without a restart or accumulated overflow.
    Mission sustained(Mode::Follow);
    Input centered{{6, 6, true}};
    for (unsigned tick = 0; tick < 100000; ++tick) {
        centered.pressed = tick == 0;
        const auto state = sustained.tick(centered);
        CHECK(state.phase == Phase::Run && state.fault == Fault::None);
        CHECK(state.applied.left >= -1000 && state.applied.left <= 1000);
        CHECK(state.applied.right >= -1000 && state.applied.right <= 1000);
    }
    CHECK(sustained.feedback().lost_ms == 0);

    Tuning cfg;
    cfg.search_white = true;
    Mission follow(Mode::Follow, cfg);
    CHECK(follow.tick(in).phase == Phase::Run);
    Input white{{0, 0, true}};
    for (int i = 1; i < 50; i++)
        CHECK(follow.tick(white).applied.right < 0);
    CHECK(follow.tick(white).fault == Fault::Lost);
    for (int i = 0; i < 15; i++)
        follow.tick(white);
    CHECK(follow.tick(in).phase == Phase::Fault);
    Mission step(Mode::Step), repeat(Mode::Repeat);
    for (int i = 0; i < 50; i++) {
        in.pressed = !i;
        CHECK(step.tick(in).phase == (i < 12 ? Phase::Run : i < 24 ? Phase::Brake : Phase::Idle));
        CHECK(repeat.tick(in).phase == (i % 24 < 12 ? Phase::Run : Phase::Brake));
    }
    in.pressed = true;
    CHECK(repeat.tick(in).applied.brake);
    in.pressed = false;
    for (int i = 0; i < 12; i++)
        repeat.tick(in);
    CHECK(repeat.tick(in).phase == Phase::Idle);
    Course c;
    c.confirmations = 2;
    Mission avoid(Mode::Avoid, {}, c);
    in.pressed = true;
    CHECK(avoid.tick(in).limit == 500);
    in.pressed = false;
    in.range = {2, 350, 350, true};
    CHECK(avoid.tick(in).limit == 400);
    in.range = {3, 220, 350, true};
    for (int i = 0; i < 10; i++)
        CHECK(avoid.tick(in).phase == Phase::Run);
    in.range.serial++;
    CHECK(avoid.tick(in).phase == Phase::Stop);
    for (auto mode : {Mode::Straight, Mode::Avoid}) {
        Mission m(mode);
        in.pressed = true;
        Motion state = m.tick(in);
        CHECK(state.phase == Phase::Stop);
        in.pressed = false;
        bool seek = false, scanned = false;
        int balance = 0;
        for (int i = 1; i < 800 && state.phase != Phase::Run; i++) {
            if (i % 10 == 0)
                in.range = {in.range.serial + 1, 700, 700, true};
            state = m.tick(in);
            if (state.applied.left * state.applied.right < 0)
                balance += state.applied.left;
            seek |= state.phase == Phase::Seek;
            scanned |= state.phase == Phase::Right;
            CHECK(state.fault == Fault::None);
        }
        CHECK(seek && scanned == (mode == Mode::Straight) && state.phase == Phase::Run &&
              balance == 0);
        CHECK(state.cruise_ms == 10);
        if (mode == Mode::Straight) {
            for (int i = 1; i < 1000; i++) {
                Motion straight = m.tick(in);
                CHECK(straight.applied.left == straight.applied.right && straight.applied.left > 0);
            }
            CHECK(m.tick(in).applied.brake);
        }
        in.range = {1, 200, 200, true};
    }
    // A new obstacle during the open-loop segment must cancel translation.
    for (auto mode : {Mode::Avoid, Mode::Straight}) {
        Mission m(mode);
        Input sample{{15, 15, true}, {1, 200, 200, true}, true};
        Motion state = m.tick(sample);
        sample.pressed = false;
        for (int i = 0; i < 800 && state.phase != Phase::Offset; ++i) {
            sample.range = {sample.range.serial + 1, 500, 500, true};
            state = m.tick(sample);
        }
        CHECK(state.phase == Phase::Offset);
        auto blocked = m;
        auto is_near = sample;
        is_near.range = {is_near.range.serial + 1, 45, 500, true};
        auto stop = blocked.tick(is_near);
        CHECK(stop.applied.brake && stop.fault == Fault::Blocked);
        auto waiting = mode == Mode::Straight ? Phase::Verify : Phase::Seek;
        for (int i = 0; i < 800 && state.phase != waiting; ++i) {
            ++sample.range.serial;
            state = m.tick(sample);
        }
        CHECK(state.phase == waiting);
        for (int i = 0; i < 200 && state.fault == Fault::None; ++i) {
            sample.range = {sample.range.serial + 1, 200, 200, true};
            state = m.tick(sample);
            if (waiting == Phase::Verify)
                CHECK(state.applied.brake);
        }
        CHECK(state.fault == (mode == Mode::Straight ? Fault::Blocked : Fault::Lost));
    }
    in.pressed = true;
    in.on_time = false;
    CHECK(Mission(Mode::Ramp).tick(in).fault == Fault::Deadline);
    in.on_time = true;
    in.storage_ok = false;
    CHECK(Mission(Mode::Record).tick(in).fault == Fault::Storage);
    in.range.fresh = false;
    CHECK(Mission(Mode::Straight).tick(in).fault == Fault::Range);
    in.line.valid = false;
    CHECK(Mission(Mode::Step).tick(in).fault == Fault::Storage);
    CHECK(Mission(Mode::Follow).tick(in).fault == Fault::Sensor);
}
