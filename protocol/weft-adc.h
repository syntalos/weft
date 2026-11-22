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
 * ADC timing helpers shared by the firmware and the host, so both sides agree exactly
 * on the sampling period the hardware will actually produce.
 *
 * The RP2040/RP2350 ADC is clocked at 48 MHz and needs 96 cycles per conversion. In
 * free-running mode its 16.8 fixed-point divider sets the conversion period to
 * (INT + FRAC/256 + 1) cycles. Channels are converted round-robin, so the per-channel
 * period is nchan conversions. Below the divider's range the firmware falls back to a
 * timer-driven mode with whole-microsecond periods.
 *
 * The ADC ignores a divider trigger while a conversion is still running, and a period of
 * exactly 96 cycles is already too short for that: with any divider period below 97 cycles,
 * conversions are skipped (measured on an RP2350, 96 cycles yield half the rate). Back-to-back
 * conversions at 96 cycles need the divider set to 0 instead.
 *
 * Periods are computed in ticks of 1/256 ADC clock cycle, the divider's resolution, which
 * represents every possible sampling period exactly.
 */

#define WEFT_ADC_CLOCK_HZ            48000000u
#define WEFT_ADC_MIN_CYCLES          96u       /* back-to-back conversions (divider 0) */
#define WEFT_ADC_MIN_DIV_CYCLES      97u       /* shortest divider period that works */
#define WEFT_ADC_MAX_DIV_REG         0xFFFFFFu /* INT 0xFFFF, FRAC 0xFF */
#define WEFT_ADC_TIMER_MIN_PERIOD_US 100u
#define WEFT_ADC_TIMER_MAX_PERIOD_US (UINT32_MAX / 1000u)
#define WEFT_ADC_TICKS_PER_US        (WEFT_ADC_CLOCK_HZ / 1000000u * 256u) /* 12288 */

typedef struct {
    bool valid;            /* false if the rate is too high for the ADC */
    bool use_dma;          /* free-running ADC + DMA (true) or timer-paced conversions (false) */
    uint32_t div_reg;      /* ADC divider register value (DMA mode) */
    uint32_t period_us;    /* per-channel period in µs (timer mode) */
    uint32_t period_ns;    /* actual per-channel sampling period, rounded to ns */
    uint64_t period_ticks; /* actual per-channel sampling period in WEFT_ADC_TICKS_PER_US units */
} WeftAdcTiming;

/**
 * Compute the acquisition parameters for a requested per-channel period.
 */
static inline WeftAdcTiming weft_adc_timing_for(uint32_t requested_period_ns, unsigned nchan)
{
    WeftAdcTiming t = {false, false, 0, 0, 0, 0};
    if (nchan == 0 || requested_period_ns == 0)
        return t;

    /* conversion period in ticks: requested_period_ns / nchan, rounded */
    const uint64_t num = (uint64_t)WEFT_ADC_TICKS_PER_US * requested_period_ns;
    const uint64_t den = 1000ull * nchan;
    uint64_t conv_ticks = (num + den / 2) / den;
    if (conv_ticks < WEFT_ADC_MIN_CYCLES * 256u)
        return t; /* faster than the ADC can convert */

    if (conv_ticks < WEFT_ADC_MIN_DIV_CYCLES * 256u) {
        /* the divider cannot produce this period, take the nearest one that works */
        const uint64_t mid = (WEFT_ADC_MIN_CYCLES + WEFT_ADC_MIN_DIV_CYCLES) * 128u;
        conv_ticks = conv_ticks < mid ? WEFT_ADC_MIN_CYCLES * 256u : WEFT_ADC_MIN_DIV_CYCLES * 256u;
    }

    if (conv_ticks - 256u <= WEFT_ADC_MAX_DIV_REG) {
        t.use_dma = true;
        t.div_reg = conv_ticks == WEFT_ADC_MIN_CYCLES * 256u ? 0 : (uint32_t)(conv_ticks - 256u);
        t.period_ticks = conv_ticks * nchan;
    } else {
        uint64_t period_us = ((uint64_t)requested_period_ns + 500u) / 1000u;
        if (period_us < WEFT_ADC_TIMER_MIN_PERIOD_US)
            period_us = WEFT_ADC_TIMER_MIN_PERIOD_US;
        if (period_us > WEFT_ADC_TIMER_MAX_PERIOD_US)
            period_us = WEFT_ADC_TIMER_MAX_PERIOD_US;
        t.period_us = (uint32_t)period_us;
        t.period_ticks = period_us * WEFT_ADC_TICKS_PER_US;
    }
    t.period_ns = (uint32_t)((t.period_ticks * 1000u + WEFT_ADC_TICKS_PER_US / 2) / WEFT_ADC_TICKS_PER_US);
    t.valid = true;
    return t;
}

/**
 * Time of sample row @p row relative to row 0, in µs (rounded).
 *
 * Unlike multiplying with the rounded period_ns, this does not accumulate any error,
 * no matter how many rows have been sampled.
 */
static inline uint64_t weft_adc_row_offset_us(const WeftAdcTiming *t, uint64_t row)
{
    return (row * t->period_ticks + WEFT_ADC_TICKS_PER_US / 2) / WEFT_ADC_TICKS_PER_US;
}

#ifdef __cplusplus
}
#endif

#endif /* WEFT_ADC_H */
