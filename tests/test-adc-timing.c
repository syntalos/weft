/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * Unit tests for the firmware's ADC timing (firmware/src/weft-adc.h).
 */

#include <stdio.h>
#include <stdlib.h>

#include "weft-adc.h"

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
test_adc_timing(void)
{
    /* 1 kHz, 2 channels: 2000 conversions/s -> 24000 cycles, DMA mode, exact */
    WeftAdcTiming t;
    CHECK(weft_adc_timing_for(1000000, 2, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_DMA);
    CHECK_EQ(t.dma.div_reg, (24000u - 1u) * 256u);
    CHECK_EQ(t.period_ns, 1000000u);
    /* round robin: the second channel is converted half a period after the first */
    CHECK_EQ(t.column_ticks, 24000u * 256u);
    CHECK_EQ(t.period_ticks, 2u * t.column_ticks);

    /* too fast: 4 channels at 200 kHz = 800 kS/s */
    CHECK(!weft_adc_timing_for(5000, 4, &t));

    /* exactly at the limit: 500 kS/s single channel needs back-to-back conversions (divider 0) */
    CHECK(weft_adc_timing_for(2000, 1, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_DMA);
    CHECK_EQ(t.dma.div_reg, 0u);
    CHECK_EQ(t.period_ns, 2000u);
    /* divider 0 is still 96 cycles (2 µs) per conversion */
    CHECK_EQ(t.period_ticks, 96u * WEFT_ADC_TICKS_PER_CYCLE);
    CHECK_EQ(weft_adc_ticks_to_us(t.period_ticks), 2u);

    /* between 96 and 97 cycles the divider skips conversions, so weft_adc_timing_for() snaps to the nearer one */
    CHECK(weft_adc_timing_for(2010, 1, &t));
    CHECK_EQ(t.dma.div_reg, 0u);
    CHECK_EQ(t.period_ns, 2000u);
    CHECK(weft_adc_timing_for(2015, 1, &t));
    CHECK_EQ(t.dma.div_reg, 96u * 256u);
    CHECK_EQ(t.period_ns, 2021u);
    CHECK(weft_adc_timing_for(4000, 2, &t)); /* round robin: same limit per conversion */
    CHECK_EQ(t.dma.div_reg, 0u);
    CHECK_EQ(t.period_ticks, 2u * 96u * 256u);

    /* slow: 20 Hz single channel -> timer mode, whole microseconds */
    CHECK(weft_adc_timing_for(50000000, 1, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_TIMER);
    CHECK_EQ(t.timer.period_us, 50000u);
    CHECK_EQ(t.period_ns, 50000000u);
    /* the timer starts back-to-back conversions of 96 cycles each */
    CHECK_EQ(t.column_ticks, 96u * WEFT_ADC_TICKS_PER_CYCLE);

    /* 3 channels at 1234 Hz: rounding to the 1/256-cycle divider grid */
    CHECK(weft_adc_timing_for(810373, 3, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_DMA);
    const double cycles = (t.dma.div_reg + WEFT_ADC_TICKS_PER_CYCLE) / (double)WEFT_ADC_TICKS_PER_CYCLE;
    const double expect_ns = cycles * 3 * 1e9 / 48e6;
    const double diff = (double)t.period_ns - expect_ns;
    CHECK(diff <= 1.0 && diff >= -1.0);
    CHECK_EQ(t.period_ticks, (uint64_t)(t.dma.div_reg + WEFT_ADC_TICKS_PER_CYCLE) * 3);

    /* very long periods must not overflow period_ns */
    CHECK(weft_adc_timing_for(UINT32_MAX, 1, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_TIMER);
    CHECK_EQ(t.timer.period_us, WEFT_ADC_TIMER_MAX_PERIOD_US);
    CHECK_EQ(t.period_ns, WEFT_ADC_TIMER_MAX_PERIOD_US * 1000u);

    CHECK(!weft_adc_timing_for(1000, 0, &t));
    CHECK(!weft_adc_timing_for(0, 1, &t));

    /* a period the ADC can not do leaves t untouched */
    CHECK(weft_adc_timing_for(50000000, 1, &t));
    CHECK(!weft_adc_timing_for(5000, 4, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_TIMER);
    CHECK_EQ(t.timer.period_us, 50000u);
}

static void
test_adc_row_offset(void)
{
    /* 2023 ns requested: the ADC runs at 24859 ticks = 2023.031 ns, rounded to 2023 ns */
    WeftAdcTiming t;
    CHECK(weft_adc_timing_for(2023, 1, &t));
    CHECK_EQ(t.pacing, WEFT_ADC_PACING_DMA);
    CHECK_EQ(t.period_ticks, 24859u);
    CHECK_EQ(t.period_ns, 2023u);
    CHECK_EQ(weft_adc_row_offset_us(t.period_ticks, 0), 0u);
    CHECK_EQ(weft_adc_row_offset_us(t.period_ticks, WEFT_ADC_TICKS_PER_US), 24859u);
    /* after about an hour, rows * period_ns is off by more than 55 ms */
    const uint64_t rows_per_hour = 1800000000ull;
    CHECK_EQ(weft_adc_row_offset_us(t.period_ticks, rows_per_hour), 3641455078ull);
    CHECK(weft_adc_row_offset_us(t.period_ticks, rows_per_hour) - rows_per_hour * t.period_ns / 1000u > 55000u);

    /* timer mode: whole microseconds */
    CHECK(weft_adc_timing_for(50000000, 1, &t));
    CHECK_EQ(weft_adc_ticks_to_us(t.period_ticks), 50000u);
    CHECK_EQ(weft_adc_row_offset_us(t.period_ticks, 7), 350000u);

    /* 30 days at the fastest rate stay far from overflowing */
    CHECK(weft_adc_timing_for(2000, 1, &t));
    const uint64_t rows_per_month = 500000ull * 3600ull * 24ull * 30ull;
    CHECK_EQ(weft_adc_row_offset_us(t.period_ticks, rows_per_month), 3600000000ull * 24ull * 30ull);
}

int
main(void)
{
    test_adc_timing();
    test_adc_row_offset();

    /* the ADC converts at 500 kS/s at most */
    CHECK_EQ(WEFT_ADC_MAX_RATE, 500000u);

    if (g_failures) {
        fprintf(stderr, "FAILED: %d of %d checks\n", g_failures, g_checks);
        return 1;
    }
    printf("ok: %d checks passed\n", g_checks);
    return 0;
}
