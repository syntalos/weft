/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_ADC_H
#define WEFT_ADC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * ADC timing of the firmware. Hosts only see the result, in the ADC_CONFIG reply to SET_ADC.
 * Free of SDK dependencies, so the tests and their simulated board can use it as well.
 *
 * The RP2040/RP2350 ADC runs at 48 MHz and needs 96 cycles per conversion. In free-running
 * mode the 16.8 fixed-point divider sets the conversion period to (INT + FRAC/256 + 1) cycles.
 * Channels are converted round-robin, so the per-channel period is nchan conversions. Periods
 * beyond the divider's range use a timer-paced mode with whole-microsecond periods.
 *
 * Divider periods below 97 cycles skip conversions, because the ADC ignores a trigger while it
 * is still converting (measured on RP2350: 96 cycles give half the rate). Back-to-back
 * conversions at 96 cycles need the divider set to 0.
 *
 * Periods are kept in ticks of 1/256 ADC cycle, the divider resolution, so they are exact.
 */

#define WEFT_ADC_CLOCK_HZ            48000000u
#define WEFT_ADC_MIN_CYCLES          96u                  /* back-to-back conversions (divider 0) */
#define WEFT_ADC_MIN_DIV_CYCLES      97u                  /* shortest divider period that works */
#define WEFT_ADC_MAX_DIV_REG         0xFFFFFFu            /* INT 0xFFFF, FRAC 0xFF */
#define WEFT_ADC_TIMER_MAX_PERIOD_US (UINT32_MAX / 1000u) /* period_ns must fit in 32 bit */
#define WEFT_ADC_TICKS_PER_CYCLE     256u
#define WEFT_ADC_TICKS_PER_US        (WEFT_ADC_CLOCK_HZ / 1000000u * WEFT_ADC_TICKS_PER_CYCLE) /* 12288 */
#define WEFT_ADC_MAX_RATE            (WEFT_ADC_CLOCK_HZ / WEFT_ADC_MIN_CYCLES) /* conversions per second */

typedef struct {
    bool valid;            /* false if the rate is too high for the ADC */
    bool use_dma;          /* free-running ADC + DMA (true) or timer-paced conversions (false) */
    uint32_t div_reg;      /* ADC divider register value (DMA mode) */
    uint32_t period_us;    /* per-channel period in µs (timer mode) */
    uint32_t period_ns;    /* actual per-channel sampling period, rounded to ns */
    uint64_t period_ticks; /* actual per-channel sampling period, in 1/256 ADC cycles */
    uint32_t column_ticks; /* ticks from one channel's conversion to the next within a row */
} WeftAdcTiming;

/** Shortest per-channel sampling period with @p nchan channels, in ticks (1/256 ADC cycle). */
static inline uint64_t weft_adc_min_period_ticks(unsigned nchan)
{
    return (uint64_t)WEFT_ADC_MIN_CYCLES * WEFT_ADC_TICKS_PER_CYCLE * nchan;
}

/** Acquisition parameters for a requested per-channel period. */
static inline WeftAdcTiming weft_adc_timing_for(uint32_t requested_period_ns, unsigned nchan)
{
    WeftAdcTiming t = {false, false, 0, 0, 0, 0, 0};
    if (nchan == 0 || requested_period_ns == 0)
        return t;

    /* per conversion, i.e. the shortest period of a single channel */
    const uint64_t min_ticks = weft_adc_min_period_ticks(1);
    const uint64_t min_div_ticks = WEFT_ADC_MIN_DIV_CYCLES * WEFT_ADC_TICKS_PER_CYCLE;

    /* conversion period in ticks: requested_period_ns / nchan, rounded */
    const uint64_t num = (uint64_t)WEFT_ADC_TICKS_PER_US * requested_period_ns;
    const uint64_t den = 1000ull * nchan;
    uint64_t conv_ticks = (num + den / 2) / den;
    if (conv_ticks < min_ticks)
        return t; /* faster than the ADC can convert */

    /* snap to the nearer of 96 (divider 0) and 97 cycles */
    if (conv_ticks < min_div_ticks)
        conv_ticks = conv_ticks - min_ticks < WEFT_ADC_TICKS_PER_CYCLE / 2 ? min_ticks : min_div_ticks;

    /* the divider register holds the period minus one cycle */
    const uint64_t div = conv_ticks - WEFT_ADC_TICKS_PER_CYCLE;
    if (div <= WEFT_ADC_MAX_DIV_REG) {
        t.use_dma = true;
        t.div_reg = conv_ticks == min_ticks ? 0 : (uint32_t)div;
        t.period_ticks = conv_ticks * nchan;
        /* round robin spreads the conversions evenly over the period */
        t.column_ticks = (uint32_t)conv_ticks;
    } else {
        uint64_t period_us = ((uint64_t)requested_period_ns + 500u) / 1000u;
        if (period_us > WEFT_ADC_TIMER_MAX_PERIOD_US)
            period_us = WEFT_ADC_TIMER_MAX_PERIOD_US;
        t.period_us = (uint32_t)period_us;
        t.period_ticks = period_us * WEFT_ADC_TICKS_PER_US;
        /* the timer starts back-to-back conversions, one per channel */
        t.column_ticks = (uint32_t)min_ticks;
    }
    t.period_ns = (uint32_t)((t.period_ticks * 1000u + WEFT_ADC_TICKS_PER_US / 2) / WEFT_ADC_TICKS_PER_US);
    t.valid = true;
    return t;
}

/** Ticks (1/256 ADC cycle) to µs, rounded. */
static inline uint64_t weft_adc_ticks_to_us(uint64_t ticks)
{
    return (ticks + WEFT_ADC_TICKS_PER_US / 2) / WEFT_ADC_TICKS_PER_US;
}

/**
 * Time of row @p row relative to row 0, in µs (rounded). Unlike row * period_ns, the rounding
 * error does not grow with the row count.
 */
static inline uint64_t weft_adc_row_offset_us(uint64_t period_ticks, uint64_t row)
{
    return weft_adc_ticks_to_us(row * period_ticks);
}

#ifdef __cplusplus
}
#endif

#endif /* WEFT_ADC_H */
