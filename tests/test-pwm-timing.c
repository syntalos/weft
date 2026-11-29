/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * Unit tests for the firmware's PWM timing (firmware/src/weft-pwm.h).
 */

#include <stdio.h>
#include <stdlib.h>

#include "weft-pwm.h"

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        g_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            g_failures++;                                                                                              \
            fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                                   \
        }                                                                                                              \
    } while (0)

#define CHECK_EQ(a, b) CHECK((a) == (b))

static void
test_pwm_timing(void)
{
    /* 1 kHz at 150 MHz: the smallest divider that fits, with the finest resolution */
    WeftPwmTiming t;
    CHECK(weft_pwm_timing_for(150000000, 1000, &t));
    CHECK_EQ(t.div16, 37u);
    CHECK_EQ(t.wrap, 64864u);

    /* at divider 1, the counter period is the clock divided by the frequency */
    CHECK(weft_pwm_timing_for(150000000, 100000, &t));
    CHECK_EQ(t.div16, 16u);
    CHECK_EQ(t.wrap, 1499u);

    /* the divider ends at 255 + 15/16, so the lowest frequency depends on the system clock */
    CHECK(!weft_pwm_timing_for(150000000, 8, &t));
    CHECK(weft_pwm_timing_for(150000000, 9, &t));
    CHECK(weft_pwm_timing_for(125000000, 8, &t));
    CHECK(!weft_pwm_timing_for(125000000, 7, &t));

    /* a counter needs two steps, faster requests are rejected instead of rounded */
    CHECK(weft_pwm_timing_for(150000000, 75000000, &t));
    CHECK_EQ(t.div16, 16u);
    CHECK_EQ(t.wrap, 1u);
    CHECK(!weft_pwm_timing_for(150000000, 75000001, &t));
    CHECK(!weft_pwm_timing_for(150000000, 150000000, &t));
    CHECK(!weft_pwm_timing_for(150000000, 0, &t));

    /* a frequency that can not be generated leaves the timing alone */
    CHECK(weft_pwm_timing_for(150000000, 1000, &t));
    CHECK(!weft_pwm_timing_for(150000000, 8, &t));
    CHECK_EQ(t.div16, 37u);
    CHECK_EQ(t.wrap, 64864u);
}

static void
test_pwm_freq_range(void)
{
    const unsigned clocks[] = {125000000u, 150000000u};
    WeftPwmTiming t;
    for (unsigned i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
        const unsigned sys = clocks[i];
        const uint32_t lo = weft_pwm_min_freq_hz(sys);
        const uint32_t hi = weft_pwm_max_freq_hz(sys);
        CHECK(weft_pwm_timing_for(sys, lo, &t));
        CHECK(!weft_pwm_timing_for(sys, lo - 1, &t));
        CHECK(weft_pwm_timing_for(sys, hi, &t));
        CHECK(!weft_pwm_timing_for(sys, hi + 1, &t));
        CHECK(lo <= 1000 && hi >= 1000); /* WEFT_PWM_DEFAULT_FREQ_HZ */
    }
    CHECK_EQ(weft_pwm_min_freq_hz(150000000), 9u);
    CHECK_EQ(weft_pwm_min_freq_hz(125000000), 8u);
    CHECK_EQ(weft_pwm_max_freq_hz(150000000), 75000000u);
}

int
main(void)
{
    test_pwm_timing();
    test_pwm_freq_range();

    if (g_failures) {
        fprintf(stderr, "FAILED: %d of %d checks\n", g_failures, g_checks);
        return 1;
    }
    printf("ok: %d checks passed\n", g_checks);
    return 0;
}
