#include "wiring.h"
#include "check.hpp"
#include <algorithm>
#include <cstdint>

int main() {
    uint32_t mm = 0;
    CHECK(!trail_wiring_echo_mm(115, 116, 23200, 10, 58, &mm));
    CHECK(trail_wiring_echo_mm(116, 116, 23200, 10, 58, &mm) && mm == 20);
    CHECK(trail_wiring_echo_mm(23200, 116, 23200, 10, 58, &mm) && mm == 4000);
    CHECK(!trail_wiring_echo_mm(23201, 116, 23200, 10, 58, &mm));
    CHECK(!trail_wiring_echo_mm(580, 116, 23200, 10, 0, &mm));
    CHECK(!trail_wiring_echo_mm(580, 116, 23200, 10, 58, nullptr));

    TrailWiring defaults = TRAIL_WIRING_DEFAULT;
    TrailWiring wiring = defaults;
    CHECK(trail_wiring_valid(&wiring));

    // Every four-channel cable permutation and per-channel active polarity.
    uint8_t order[] = {0, 1, 2, 3};
    do {
        for (unsigned polarity = 0; polarity < 16; ++polarity) {
            std::copy(order, order + 4, wiring.probe_bit);
            wiring.black_high_mask = (uint8_t)polarity;
            wiring.probe_pull_up_mask = 5;
            wiring.probe_pull_down_mask = 10;
            uint8_t pull_up = 0, pull_down = 0;
            CHECK(trail_wiring_probe_pulls(&wiring, &pull_up, &pull_down));
            uint8_t expected_up = 0, expected_down = 0;
            for (unsigned i = 0; i < 4; ++i) {
                if (i & 1)
                    expected_down |= 1u << order[i];
                else
                    expected_up |= 1u << order[i];
            }
            CHECK(pull_up == expected_up && pull_down == expected_down);
            for (unsigned levels = 0; levels < 16; ++levels) {
                uint8_t black = 0xff;
                CHECK(trail_wiring_line(&wiring, (uint8_t)levels, &black));
                uint8_t expected = 0;
                for (unsigned i = 0; i < 4; ++i) {
                    bool high = (levels & (1u << order[i])) != 0;
                    bool black_high = (polarity & (1u << i)) != 0;
                    if (high == black_high)
                        expected |= 1u << i;
                }
                CHECK(black == expected);
            }
        }
    } while (std::next_permutation(order, order + 4));

    uint8_t black = 0;
    wiring.probe_bit[2] = wiring.probe_bit[1];
    CHECK(!trail_wiring_valid(&wiring));
    CHECK(!trail_wiring_line(&wiring, 15, &black));
    wiring = defaults;
    wiring.black_high_mask = 16;
    CHECK(!trail_wiring_valid(&wiring));
    wiring.black_high_mask = 15;
    wiring.probe_pull_up_mask = 1;
    wiring.probe_pull_down_mask = 1;
    CHECK(!trail_wiring_valid(&wiring));
    CHECK(!trail_wiring_line(&wiring, 15, nullptr));
    CHECK(trail_wiring_asserted(true, 1) && !trail_wiring_asserted(false, 1));
    CHECK(trail_wiring_asserted(false, 0) && !trail_wiring_asserted(true, 0));
    CHECK(trail_wiring_output_level(1, true) && !trail_wiring_output_level(1, false));
    CHECK(!trail_wiring_output_level(0, true) && trail_wiring_output_level(0, false));
    CHECK(trail_wiring_motor_enable_level(&defaults, 0, true));
    CHECK(!trail_wiring_motor_enable_level(&defaults, 1, false));
    CHECK(!trail_wiring_motor_enable_level(&defaults, 2, true));
    wiring = defaults;
    wiring.motor_enable_active_high[0] = 0;
    wiring.motor_enable_active_high[1] = 0;
    CHECK(trail_wiring_valid(&wiring));
    CHECK(!trail_wiring_motor_enable_level(&wiring, 0, true));
    CHECK(trail_wiring_motor_enable_level(&wiring, 1, false));
    CHECK(trail_wiring_remote_level(&defaults, true));
    wiring = defaults;
    wiring.remote_idle_high = 0;
    wiring.remote_pull = 2;
    CHECK(trail_wiring_valid(&wiring));
    CHECK(trail_wiring_remote_level(&wiring, false) && !trail_wiring_remote_level(&wiring, true));
    wiring.remote_pull = 3;
    CHECK(!trail_wiring_valid(&wiring));
    wiring = defaults;

    // Wiring correction preserves logical requests while moving them at the pin edge.
    for (unsigned swap = 0; swap < 2; ++swap)
        for (unsigned reverse = 0; reverse < 4; ++reverse)
            for (unsigned request = 0; request < 16; ++request) {
                wiring = defaults;
                wiring.swap_motors = (uint8_t)swap;
                wiring.reverse_motors = (uint8_t)reverse;
                auto actual = trail_wiring_motors(&wiring, (uint8_t)request, 321, 654);
                uint8_t right = request & 3, left = (request >> 2) & 3;
                uint16_t right_enable = 321, left_enable = 654;
                if (reverse & 1)
                    right = (uint8_t)(((right & 1) << 1) | ((right & 2) >> 1));
                if (reverse & 2)
                    left = (uint8_t)(((left & 1) << 1) | ((left & 2) >> 1));
                if (swap) {
                    std::swap(right, left);
                    std::swap(right_enable, left_enable);
                }
                CHECK(actual.directions == (right | (left << 2)));
                CHECK(actual.right_enable == right_enable);
                CHECK(actual.left_enable == left_enable);
            }
    CHECK(defaults.black_high_mask == 15);
    CHECK(defaults.right_forward_pair == 1 && defaults.left_forward_pair == 2);
    CHECK(trail_wiring_curve_apply(&defaults.right_wheel_curve, 375) == 375);
    CHECK(trail_wiring_curve_apply(&defaults.left_wheel_curve, 875) == 875);
    CHECK(defaults.button_active_high == 1 && defaults.echo_active_high == 1);
    // Per-wheel compensation follows the physical wheel after a channel swap,
    // rounds in permille and caps at the physical output range.
    wiring = defaults;
    wiring.left_wheel_curve.pwm_permille[2] = 800;
    constexpr uint16_t requests[] = {0, 250, 500, 750, 1000};
    constexpr uint16_t expected_left_pwm[] = {0, 250, 500, 650, 800};
    TrailMotorOutput sweep[5]{};
    for (unsigned i = 0; i < 5; ++i) {
        sweep[i] = trail_wiring_drive(&wiring, requests[i], requests[i], false);
        CHECK(sweep[i].left_enable == expected_left_pwm[i]);
        CHECK(sweep[i].right_enable == requests[i]);
    }
    CHECK((uint32_t)sweep[3].right_enable * sweep[2].left_enable >
          (uint32_t)sweep[3].left_enable * sweep[2].right_enable);
    CHECK((uint32_t)sweep[4].right_enable * sweep[3].left_enable >
          (uint32_t)sweep[4].left_enable * sweep[3].right_enable);
    CHECK(sweep[4].right_enable - sweep[4].left_enable >
          sweep[1].right_enable - sweep[1].left_enable);
    CHECK(sweep[3].directions == sweep[1].directions);
    auto backward = trail_wiring_drive(&wiring, -750, -750, false);
    CHECK(backward.directions == 6 && backward.left_enable == 650 && backward.right_enable == 750);
    wiring.right_forward_pair = 2;
    wiring.left_forward_pair = 1;
    auto crossed_forward = trail_wiring_drive(&wiring, 250, 250, false);
    auto crossed_backward = trail_wiring_drive(&wiring, -250, -250, false);
    CHECK(crossed_forward.directions == 6 && crossed_backward.directions == 9);
    wiring.right_forward_pair = 0;
    CHECK(!trail_wiring_valid(&wiring));
    wiring.right_forward_pair = 1;
    wiring.left_forward_pair = 3;
    CHECK(!trail_wiring_valid(&wiring));
    wiring.left_forward_pair = 2;
    auto calibrated = trail_wiring_motors(&wiring, 9, 800, 800);
    CHECK(calibrated.right_enable == 800 && calibrated.left_enable == 680);
    auto logical = trail_wiring_drive(&wiring, -800, 800, false);
    CHECK(logical.directions == 5 && logical.right_enable == 800 && logical.left_enable == 680);
    wiring.swap_motors = 1;
    calibrated = trail_wiring_motors(&wiring, 9, 800, 800);
    CHECK(calibrated.right_enable == 680 && calibrated.left_enable == 800);
    logical = trail_wiring_drive(&wiring, 1200, -1200, false);
    CHECK(logical.directions == 10 && logical.right_enable == 800 && logical.left_enable == 1000);
    wiring.reverse_motors = 3;
    for (unsigned pair = 0; pair < 4; ++pair) {
        wiring.brake_pair = (uint8_t)pair;
        logical = trail_wiring_drive(&wiring, 0, 0, true);
        CHECK(logical.directions == (pair | (pair << 2)));
        CHECK(logical.right_enable == 1000 && logical.left_enable == 1000);
    }
    wiring.brake_pair = 4;
    CHECK(!trail_wiring_valid(&wiring));
    wiring.brake_pair = 0;
    wiring.right_wheel_curve.logical_permille[1] = 0;
    CHECK(!trail_wiring_valid(&wiring));
    wiring = defaults;
    wiring.left_wheel_curve.pwm_permille[1] = 1100;
    CHECK(!trail_wiring_valid(&wiring));
    wiring = defaults;
    wiring.left_wheel_curve.pwm_permille[2] = 400;
    wiring.left_wheel_curve.pwm_permille[1] = 500;
    CHECK(!trail_wiring_valid(&wiring));
    wiring = defaults;
    wiring.swap_motors = 2;
    CHECK(!trail_wiring_valid(&wiring));
}
