#include <cstdio>
#include <trail/navigation.hpp>

int main() {
    trail::Reflectance probes({{-1000, -245, 245, 1000}});
    trail::Mission car(trail::Mode::Follow);
    trail::Input input;
    bool turned_left = false;
    bool braked = false;

    // No wall clock needed: each iteration models one 10 ms sample period.
    for (int tick = 0; tick < 24; ++tick) {
        input.line = probes.sample(tick < 5 ? 0b0110 : 0b0010);
        // The first two samples warm up the vote. Supply a press edge only once.
        input.pressed = tick == 2 || tick == 10;
        const auto motion = car.tick(input);
        const auto &wheels = motion.applied;
        std::printf("%3d ms  %-5s  L=%4d  R=%4d\n", tick * 10, trail::name(motion.phase),
                    wheels.left, wheels.right);
        if (motion.fault != trail::Fault::None)
            return 1;
        if (tick == 7)
            turned_left = wheels.left < wheels.right;
        if (tick == 10)
            braked = wheels.brake;
        if (tick >= 22 && (motion.active() || wheels.left || wheels.right || wheels.brake))
            return 2;
    }
    return turned_left && braked ? 0 : 3;
}
