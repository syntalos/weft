/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_PWM_H
#define WEFT_PWM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * PWM timing of the firmware. Hosts only see the result, in the PWM_CONFIG reply, and the
 * frequency range, in IDENT.
 *
 * A PWM slice counts from 0 to WRAP at the system clock divided by an 8.4 fixed-point divider
 * (1 to 255 + 15/16). The frequency is sys_clock / (div × (WRAP + 1)). The divider is chosen
 * as small as possible, which gives the finest duty resolution.
 */

#define WEFT_PWM_MAX_DIV16 0xFFFu /* 255 + 15/16, in 1/16 */

typedef struct {
    bool valid;     /* false if the frequency can not be generated at this system clock */
    uint16_t wrap;  /* counter top value, the duty resolution is wrap + 1 steps */
    uint16_t div16; /* clock divider in 1/16 */
} WeftPwmTiming;

/** Highest PWM frequency at a system clock of @p sys_clock_hz, with two counts at divider 1. */
static inline uint32_t weft_pwm_max_freq_hz(uint32_t sys_clock_hz)
{
    return sys_clock_hz / 2;
}

/** Counter setup for @p freq_hz at a system clock of @p sys_clock_hz. */
static inline WeftPwmTiming weft_pwm_timing_for(uint32_t sys_clock_hz, uint32_t freq_hz)
{
    WeftPwmTiming t = {false, 0, 0};
    /* two counts at divider 1 are the fastest output, faster requests are rejected instead of rounded */
    if (freq_hz == 0 || freq_hz > weft_pwm_max_freq_hz(sys_clock_hz))
        return t;

    /* PWM period in 1/16 system clock cycles, i.e. div16 × (wrap + 1) */
    const uint64_t period16 = ((uint64_t)sys_clock_hz * 16u + freq_hz / 2) / freq_hz;

    /* smallest divider that fits the period into 65535 counts, then the wrap for it */
    uint64_t div16 = (period16 + 65534u) / 65535u;
    if (div16 < 16)
        div16 = 16;
    if (div16 > WEFT_PWM_MAX_DIV16)
        return t; /* frequency too low */
    const uint64_t counts = (period16 + div16 / 2) / div16;
    if (counts < 2)
        return t; /* frequency too high */

    t.wrap = (uint16_t)(counts - 1);
    t.div16 = (uint16_t)div16;
    t.valid = true;
    return t;
}

/** Lowest PWM frequency at a system clock of @p sys_clock_hz, limited by WEFT_PWM_MAX_DIV16. */
static inline uint32_t weft_pwm_min_freq_hz(uint32_t sys_clock_hz)
{
    /* valid frequencies form one range, so search for its lower end */
    uint32_t lo = 1, hi = weft_pwm_max_freq_hz(sys_clock_hz);
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2;
        if (weft_pwm_timing_for(sys_clock_hz, mid).valid)
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}

#ifdef __cplusplus
}
#endif

#endif /* WEFT_PWM_H */
