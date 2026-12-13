#include "trail/signals.hpp"
#include "check.hpp"
#include <cstring>
using namespace trail;
int main() {
    for (int i = -1000; i <= 1000; ++i) {
        auto output = encode({i, -i});
        CHECK(output.pins == (i > 0 ? 10 : i < 0 ? 5 : 0));
        int active = 0;
        for (unsigned p = 0; p < 100; ++p)
            active += output.enabled(1, p);
        CHECK(active == (std::abs(i) + 9) / 10);
    }
    CHECK(encode({500, 1000}).pins == 9);
    CHECK(encode(Drive::hold()).en1 == 1000 && encode({}).en1 == 0);
    CHECK((Drive{2000, -1000}.limited(500).right == -250));
    Button b;
    // Holding the key through reset must not create a start edge. A short
    // bounce near release must not arm it either.
    CHECK(!b.press(0, true) && !b.press(3000, true));
    CHECK(!b.press(3010, false) && !b.press(3030, true) && !b.press(3090, true));
    CHECK(!b.press(3100, false) && !b.press(3130, false) && !b.down());
    CHECK(!b.press(0xfffffff0, true) && b.press(14, true) && !b.press(100, true));
    for (int i = 0; i < 16; ++i)
        for (int m = 0; m < 16; ++m) {
            Reflectance s;
            CHECK(!s.sample(i, true, m).valid);
            s.sample(15 - i, true, m);
            auto v = s.sample(i, true, m);
            CHECK(v.valid && v.raw == i && v.black == (15 ^ (i ^ m)));
            CHECK(!s.sample(0, false).valid && !s.sample(i).valid);
        }
    Echo e;
    CHECK(!e.read(0).fresh && !e.pulse(0, 70));
    e.pulse(100, 5800);
    e.pulse(200, 5800);
    e.pulse(300, 580);
    CHECK(e.read(300).nearest() == 100 && e.read(300).median == 1000);
    CHECK(e.read(601).nearest() == 0 && !e.pulse(602, 0));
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
