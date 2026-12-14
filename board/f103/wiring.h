#pragma once
#include <stdbool.h>
#include <stdint.h>

/*
 * Convert the four sampled sensor contacts and logical wheel commands at the
 * board boundary. Keep cable order, active levels, and motor polarity out of
 * the tracker and mission state machine. Edit TRAIL_WIRING_DEFAULT for the measured
 * board harness; never compensate for wiring in the controller or simulator.
 */
/*
 * A monotone transfer curve from logical wheel demand to PWM duty. Three knots
 * allow speed-dependent wheel compensation without putting motor
 * characteristics in control policy. Real board values must come from measured
 * calibration data; synthetic curves belong only in tests.
 */
typedef struct {
    uint16_t logical_permille[3];
    uint16_t pwm_permille[3];
} TrailWheelCurve;

typedef struct {
    uint8_t probe_bit[4];       // Logical left-to-right probe -> sampled GPIO bit.
    uint8_t black_high_mask;    // Per logical probe: 1 means high voltage detects black.
    uint8_t probe_pull_up_mask; // Optional weak bias for open-collector sensor outputs.
    uint8_t probe_pull_down_mask;
    uint8_t swap_motors;               // Physical left/right motor channels are crossed.
    uint8_t reverse_motors;            // Bit 0/1 reverses physical right/left polarity.
    uint8_t right_forward_pair;        // Physical right wheel's logical-forward H-bridge input.
    uint8_t left_forward_pair;         // Physical left wheel's logical-forward H-bridge input.
    TrailWheelCurve right_wheel_curve; // Physical wheel calibration, before channel swapping.
    TrailWheelCurve left_wheel_curve;
    uint8_t button_active_high; // Start input's asserted electrical level.
    uint8_t echo_active_high;   // Echo pulse's asserted electrical level.
    uint8_t remote_idle_high;   // Idle voltage mapped to the decoder's logical high level.
    uint8_t remote_pull;        // 0 none, 1 pull up, 2 pull down.
    uint8_t range_trigger_active_high;
    uint8_t motor_enable_active_high[2]; // Right and left driver output channels.
    uint8_t brake_pair; // Both bridge inputs: 0 coast, 3 active brake (driver-dependent).
} TrailWiring;

typedef struct {
    uint8_t directions; // Logical bridge pin order: right pair, then left pair.
    uint16_t right_enable;
    uint16_t left_enable;
} TrailMotorOutput;

static inline bool trail_wiring_curve_valid(const TrailWheelCurve *curve) {
    if (!curve || curve->logical_permille[0] != 0 || curve->logical_permille[2] != 1000 ||
        curve->pwm_permille[0] != 0 || curve->pwm_permille[2] > 1000)
        return false;
    for (unsigned i = 0; i < 2; ++i) {
        if (curve->logical_permille[i] >= curve->logical_permille[i + 1] ||
            curve->logical_permille[i + 1] > 1000 || curve->pwm_permille[i] > 1000 ||
            curve->pwm_permille[i] > curve->pwm_permille[i + 1])
            return false;
    }
    return true;
}

/* Piecewise-linear interpolation keeps measured calibration in the adapter. */
static inline uint16_t trail_wiring_curve_apply(const TrailWheelCurve *curve,
                                                uint16_t logical_permille) {
    if (!trail_wiring_curve_valid(curve))
        return 0;
    if (logical_permille >= curve->logical_permille[2])
        return curve->pwm_permille[2];
    for (unsigned i = 0; i < 2; ++i) {
        uint16_t begin = curve->logical_permille[i];
        uint16_t end = curve->logical_permille[i + 1];
        if (logical_permille <= end) {
            uint32_t span = end - begin;
            uint32_t offset = logical_permille - begin;
            uint32_t pwm_span = curve->pwm_permille[i + 1] - curve->pwm_permille[i];
            return (uint16_t)(curve->pwm_permille[i] + (offset * pwm_span + span / 2u) / span);
        }
    }
    return curve->pwm_permille[2];
}

static inline bool trail_wiring_valid(const TrailWiring *wiring) {
    if (!wiring || wiring->black_high_mask > 15 || wiring->probe_pull_up_mask > 15 ||
        wiring->probe_pull_down_mask > 15 ||
        (wiring->probe_pull_up_mask & wiring->probe_pull_down_mask) || wiring->swap_motors > 1 ||
        wiring->reverse_motors > 3 ||
        (wiring->right_forward_pair != 1 && wiring->right_forward_pair != 2) ||
        (wiring->left_forward_pair != 1 && wiring->left_forward_pair != 2) ||
        !trail_wiring_curve_valid(&wiring->right_wheel_curve) ||
        !trail_wiring_curve_valid(&wiring->left_wheel_curve) || wiring->button_active_high > 1 ||
        wiring->echo_active_high > 1 || wiring->remote_idle_high > 1 || wiring->remote_pull > 2 ||
        wiring->range_trigger_active_high > 1 || wiring->motor_enable_active_high[0] > 1 ||
        wiring->motor_enable_active_high[1] > 1 || wiring->brake_pair > 3)
        return false;
    uint8_t seen = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (wiring->probe_bit[i] > 3 || (seen & (1u << wiring->probe_bit[i])))
            return false;
        seen |= 1u << wiring->probe_bit[i];
    }
    return true;
}

/* Translate logical sensor bias settings into the sampled GPIO-bit order. */
static inline bool trail_wiring_probe_pulls(const TrailWiring *wiring, uint8_t *pull_up,
                                            uint8_t *pull_down) {
    if (!trail_wiring_valid(wiring) || !pull_up || !pull_down)
        return false;
    uint8_t up = 0, down = 0;
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t sampled_bit = (uint8_t)(1u << wiring->probe_bit[i]);
        if (wiring->probe_pull_up_mask & (1u << i))
            up |= sampled_bit;
        if (wiring->probe_pull_down_mask & (1u << i))
            down |= sampled_bit;
    }
    *pull_up = up;
    *pull_down = down;
    return true;
}

/* Return canonical black-on bits, regardless of sensor order or polarity. */
static inline bool trail_wiring_line(const TrailWiring *wiring, uint8_t levels,
                                     uint8_t *black_mask) {
    if (!trail_wiring_valid(wiring) || !black_mask)
        return false;
    uint8_t black = 0;
    for (unsigned i = 0; i < 4; ++i) {
        bool high = (levels & (1u << wiring->probe_bit[i])) != 0;
        bool black_high = (wiring->black_high_mask & (1u << i)) != 0;
        if (high == black_high)
            black |= 1u << i;
    }
    *black_mask = black;
    return true;
}

static inline bool trail_wiring_asserted(bool high, uint8_t active_high) {
    return high == (active_high != 0);
}
/* Convert a logical asserted/deasserted output to its configured electrical level. */
static inline bool trail_wiring_output_level(uint8_t active_high, bool asserted) {
    return asserted == (active_high != 0);
}
static inline bool trail_wiring_motor_enable_level(const TrailWiring *wiring,
                                                   unsigned output_channel, bool enabled) {
    return wiring && output_channel < 2 &&
           trail_wiring_output_level(wiring->motor_enable_active_high[output_channel], enabled);
}
static inline bool trail_wiring_echo_mm(uint32_t width_us, uint32_t min_width_us,
                                        uint32_t max_width_us, uint32_t mm_numerator,
                                        uint32_t mm_denominator, uint32_t *millimeters) {
    if (!millimeters || !min_width_us || min_width_us >= max_width_us || width_us < min_width_us ||
        width_us > max_width_us || !mm_numerator || !mm_denominator ||
        (uint64_t)width_us > (UINT64_MAX - mm_denominator / 2u) / mm_numerator)
        return false;
    uint64_t scaled = (uint64_t)width_us * mm_numerator;
    uint64_t rounded = (scaled + mm_denominator / 2u) / mm_denominator;
    if (rounded > 2147483647u)
        return false;
    *millimeters = (uint32_t)rounded;
    return true;
}

/* Convert the receiver's configurable idle level to NEC's canonical high gap. */
static inline bool trail_wiring_remote_level(const TrailWiring *wiring, bool raw_high) {
    return wiring && raw_high == (wiring->remote_idle_high != 0);
}

static inline uint8_t trail_wiring_reverse_pair(uint8_t pair) {
    return (uint8_t)(((pair & 1u) << 1) | ((pair & 2u) >> 1));
}

/* Calibrate logical physical wheels, correct their polarity, then route to GPIO channels. */
static inline TrailMotorOutput trail_wiring_motors(const TrailWiring *wiring, uint8_t directions,
                                                   uint16_t right_enable, uint16_t left_enable) {
    TrailMotorOutput output = {0, 0, 0};
    if (!trail_wiring_valid(wiring))
        return output;
    uint8_t right = directions & 3u, left = (directions >> 2) & 3u;
    /* Calibrate and correct polarity by physical wheel before routing to output channels. */
    right_enable = trail_wiring_curve_apply(&wiring->right_wheel_curve, right_enable);
    left_enable = trail_wiring_curve_apply(&wiring->left_wheel_curve, left_enable);
    if (wiring->reverse_motors & 1u)
        right = trail_wiring_reverse_pair(right);
    if (wiring->reverse_motors & 2u)
        left = trail_wiring_reverse_pair(left);
    if (wiring->swap_motors) {
        uint8_t pair = right;
        right = left;
        left = pair;
        uint16_t enable = right_enable;
        right_enable = left_enable;
        left_enable = enable;
    }
    output.directions = right | (left << 2);
    output.right_enable = right_enable;
    output.left_enable = left_enable;
    return output;
}

/* Convert signed logical wheel requests at the physical adapter boundary. */
static inline TrailMotorOutput trail_wiring_drive(const TrailWiring *wiring, int16_t left,
                                                  int16_t right, bool brake) {
    if (brake) {
        if (!trail_wiring_valid(wiring)) {
            TrailMotorOutput output = {0, 0, 0};
            return output;
        }
        uint8_t pair = wiring->brake_pair;
        uint8_t directions = (uint8_t)(pair | (pair << 2));
        // brake_pair describes raw bridge inputs, so motor polarity and speed curves do not apply.
        TrailMotorOutput output = {directions, 1000, 1000};
        return output;
    }
    if (!trail_wiring_valid(wiring)) {
        TrailMotorOutput output = {0, 0, 0};
        return output;
    }
    int32_t l = left, r = right;
    if (l > 1000)
        l = 1000;
    if (l < -1000)
        l = -1000;
    if (r > 1000)
        r = 1000;
    if (r < -1000)
        r = -1000;
    uint8_t right_pair = r > 0   ? wiring->right_forward_pair
                         : r < 0 ? trail_wiring_reverse_pair(wiring->right_forward_pair)
                                 : 0;
    uint8_t left_pair = l > 0   ? wiring->left_forward_pair
                        : l < 0 ? trail_wiring_reverse_pair(wiring->left_forward_pair)
                                : 0;
    uint8_t directions = right_pair | (left_pair << 2);
    uint16_t left_enable = (uint16_t)(l < 0 ? -l : l);
    uint16_t right_enable = (uint16_t)(r < 0 ? -r : r);
    return trail_wiring_motors(wiring, directions, right_enable, left_enable);
}

/* Default wiring values are software assumptions until the harness is measured. */
#define TRAIL_WIRING_DEFAULT                                                                       \
    {{0, 1, 2, 3},                                                                                 \
     0x0f,                                                                                         \
     0,                                                                                            \
     0,                                                                                            \
     0,                                                                                            \
     0,                                                                                            \
     1,                                                                                            \
     2,                                                                                            \
     {{0, 500, 1000}, {0, 500, 1000}},                                                             \
     {{0, 500, 1000}, {0, 500, 1000}},                                                             \
     1,                                                                                            \
     1,                                                                                            \
     1,                                                                                            \
     1,                                                                                            \
     1,                                                                                            \
     {1, 1},                                                                                       \
     0}
