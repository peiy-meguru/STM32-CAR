#include "supervisor.hpp"
#include "check.hpp"
#include <cstring>
using namespace trail;

namespace {
Input start() {
    return {{6, 6, true}, {1, 600, 600, true}, true};
}
void rejected(Input in) {
    Supervisor car;
    CHECK(!car.tick(in).active());
    CHECK(std::strcmp(car.message(in), "READY") != 0);
    in = start();
    in.pressed = false;
    CHECK(!car.tick(in).active()); // Recovery must not replay the rejected edge.
    CHECK(car.state() == Stage::Idle);
    CHECK(std::strcmp(car.message(in), "READY") == 0);
}
void launch() {
    auto in = start();
    in.on_time = false;
    rejected(in);
    in = start();
    in.line.black = 1;
    rejected(in);
    in = start();
    in.range.fresh = false;
    rejected(in);
    in = start();
    in.range.raw = 279;
    rejected(in);
    Tuning invalid;
    invalid.peak = 1200;
    Supervisor car(invalid);
    CHECK(car.tick(start()).fault == Fault::Config);
    CHECK(car.state() == Stage::Fault);
}
void detour(bool cancel) {
    Supervisor car;
    CHECK(car.tick(start()).phase == Phase::Run);
    CHECK(car.state() == Stage::Following);
    auto in = start();
    in.pressed = false;
    in.range = {2, 200, 200, true};
    CHECK(car.tick(in).phase == Phase::Stop);
    CHECK(car.state() == Stage::Avoiding);
    if (!cancel) {
        in.range.raw = in.range.median = 600;
        for (int i = 0; i < 500 && car.state() == Stage::Avoiding; ++i) {
            ++in.range.serial;
            car.tick(in);
        }
        CHECK(car.state() == Stage::Following);
    }
    CHECK(car.tick(in, true).applied.brake);
    CHECK(car.state() == Stage::Braking);
    for (int i = 0; i < 12; ++i)
        car.tick(in);
    CHECK(car.state() == Stage::Finished);
    CHECK(!car.tick(start(), true).active());
    CHECK(!car.tick(in).active());
    CHECK(car.tick(start()).phase == Phase::Run);
}
void missed_deadline() {
    Supervisor car;
    car.tick(start());
    auto in = start();
    in.pressed = false;
    in.on_time = false;
    CHECK(car.tick(in).fault == Fault::Deadline);
    CHECK(car.state() == Stage::Braking);
    for (int i = 0; i < 12; ++i)
        car.tick(in);
    CHECK(car.state() == Stage::Fault);
    CHECK(car.tick(start()).phase == Phase::Fault);
}
} // namespace
int main() {
    launch();
    detour(false);
    detour(true);
    missed_deadline();
}
