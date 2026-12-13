#include "watchdog.hpp"
#include "check.hpp"
using namespace trail;

int main() {
    CommandWatchdog normal;
    CHECK(normal.accept({0, UINT32_MAX - 5}, UINT32_MAX - 1));
    CHECK(normal.accept({1, 4}, 13)); // Both clocks crossed zero, 9 ms old.
    CHECK(!normal.accept({2, 14}, 24));
    CHECK(!normal.accept({2, 24}, 25)); // A fresh retry cannot unlock the bridge.

    CommandWatchdog overwritten;
    CHECK(overwritten.accept({0, 100}, 101));
    CHECK(!overwritten.accept({2, 116}, 116));
    CommandWatchdog replay;
    CHECK(replay.accept({0, 0}, 0));
    CHECK(!replay.accept({0, 0}, 1));

    CommandWatchdog slow_sensor;
    CHECK(slow_sensor.accept({0, 100}, 105));
    CHECK(!slow_sensor.accept({1, 120}, 120));
    CommandWatchdog slow_actuator;
    CHECK(slow_actuator.accept({0, 100}, 100));
    CHECK(!slow_actuator.accept({1, 112}, 120));
}
