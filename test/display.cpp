#include "check.hpp"
#include "screen.hpp"
volatile Diagnostics diagnostics{};
static unsigned width, height, count;
Levels levels() {
    return {};
}
void pixels(unsigned x, unsigned y, unsigned w, unsigned h, uint16_t) {
    CHECK(x + w <= width && y + h <= height);
    ++count;
}
int main() {
    for (int n = 0; n < 4; n++) {
        width = n % 2 ? 320 : 240;
        height = 560 - width;
        trail::Screen screen(n);
        screen.bars(true, 4);
        for (int i = 1; i < int(trail::Mode::Export); i++) {
            auto mode = trail::Mode(i);
            trail::DisplayData data;
            data.input.line = {15, 15, true};
            data.motion.applied = {-1000, 1000};
            screen.draw(mode, data);
            count = 0;
            screen.draw(mode, data);
            CHECK(count == 0);
        }
    }
}
