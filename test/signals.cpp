#include "trail/signals.hpp"
#include "check.hpp"
#include <algorithm>
#include <cstdlib>
#include <cstring>
using namespace trail;
int main() {
    for (int i = -1000; i <= 1000; ++i) {
        auto output = Drive{i, -i}.limited(700);
        CHECK(std::max(std::abs(output.left), std::abs(output.right)) <= 700);
        CHECK((i == 0) || (output.left == -output.right));
    }
    CHECK(Drive::hold().brake && !Drive{}.brake);
    auto limited = Drive{2000, -1000}.limited(500);
    CHECK(limited.left == 500 && limited.right == -250);
    Button b{30};
    // Holding the key through reset must not create a start edge. A short
    // bounce near release must not arm it either.
    CHECK(!b.press(0, true) && !b.press(3000, true));
    CHECK(!b.press(3010, false) && !b.press(3030, true) && !b.press(3090, true));
    CHECK(!b.press(3100, false) && !b.press(3130, false) && !b.down());
    CHECK(!b.press(0xfffffff0, true) && b.press(14, true) && !b.press(100, true));
    LineGeometry geometry{{-1000, -250, 250, 1000}};
    CHECK(geometry.valid());
    LineGeometry invalid_geometry{{-1000, 100, 50, 1000}};
    CHECK(!invalid_geometry.valid());
    for (int mask = 0; mask < 16; ++mask) {
        Reflectance sensor(geometry);
        Line sample = sensor.sample(mask, true, false);
        CHECK(sample.valid && sample.raw == mask && sample.black == mask);
        int total = 0, count = 0;
        for (int i = 0; i < 4; ++i)
            if (mask & (1 << i)) {
                total += geometry.positions[i];
                ++count;
            }
        CHECK(sample.position() == (count ? total / count : 0));
        CHECK(!sensor.sample(mask, false).valid);
    }
    Reflectance voted(geometry);
    CHECK(!voted.sample(2).valid && !voted.sample(2).valid);
    Line voted_sample = voted.sample(6);
    CHECK(voted_sample.valid && voted_sample.black == 2);
    CHECK(!voted.sample(6, false).valid && !voted.sample(6).valid);
    RangeFilter ranges{300};
    CHECK(!ranges.read(0).fresh && !ranges.sample(0, false, 0));
    CHECK(ranges.sample(100, true, 1000));
    CHECK(ranges.sample(200, true, 1000));
    CHECK(ranges.sample(300, true, 100));
    CHECK(ranges.read(300).nearest() == 100 && ranges.read(300).median == 1000);
    CHECK(ranges.read(601).nearest() == 0 && !ranges.read(601).fresh);
    CHECK(!ranges.sample(602, true, -1));
    CHECK(ranges.sample(700, true, 0) && ranges.read(700).nearest() == 0);
    Nec n;
    Key key;
    uint32_t t = 0xfffffff0;
    auto edge = [&](unsigned dt, bool high) { return n.edge(t += dt, high, key); };
    auto frame = [&](uint32_t data) {
        edge(20000, false);
        edge(9000, true);
        edge(4500, false);
        for (int i = 0; i < 32; i++) {
            edge(560, true);
            edge((data >> i) & 1 ? 1690 : 560, false);
        }
        return edge(560, true);
    };
    CHECK(frame(0xba45ff00) && !std::strcmp(key.label(), "POWER"));
    edge(30000, false);
    edge(9000, true);
    edge(2250, false);
    CHECK(edge(560, true) && key.repeat);
    CHECK(!frame(0xba44ff00) && n.errors);
}
