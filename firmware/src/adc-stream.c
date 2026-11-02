/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 *
 * Continuous ADC acquisition into channel-interleaved blocks.
 *
 * Two acquisition paths share the same block format:
 *  - DMA mode (fast rates): the ADC runs free in round-robin mode, paced by its
 * own divider (48 MHz USB clock), and DMA fills two ping-pong block buffers.
 *  - Timer mode (slow rates, below the ADC divider's range): a hardware alarm
 * samples all channels once per row. Sample rows are timestamped as t_first +
 * row_index * period.
 */

#include "adc-stream.h"

#include <math.h>
#include <string.h>

#include "weft-adc.h"

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/platform_defs.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/time.h"

#define WEFT_ADC_CLOCK_HZ_F ((double)WEFT_ADC_CLOCK_HZ)
#define WEFT_ADC_TEMP_CHANNEL (NUM_ADC_CHANNELS - 1)
#define WEFT_BLOCK_TARGET_US 10000 /* auto block size: ~10 ms of data */

typedef struct {
    volatile bool ready;
    uint32_t block_idx;
} WeftBlockState;

static uint16_t g_buf[2][WEFT_ADC_MAX_BLOCK_SAMPLES];
static WeftBlockState g_blocks[2];

static bool g_configured = false;
static volatile bool g_running = false;
static bool g_use_dma = false;

static uint16_t g_mask = 0;
static uint8_t
    g_channels[NUM_ADC_CHANNELS]; /* ascending channel numbers in the mask */
static uint8_t g_nchan = 0;
static uint16_t g_block_samples = 0;
static uint16_t g_rows_per_block = 0;
static double g_period_ns_actual = 0; /* per channel */
static uint32_t g_div_reg = 0; /* ADC divider register value (DMA mode) */
static uint32_t g_period_us_timer = 0; /* per row (timer mode) */

static volatile uint64_t g_t0_us = 0; /* time of the first sample row */
static volatile uint32_t g_next_block_idx = 0;
static volatile uint16_t g_dropped = 0;

static int g_dma_ch[2] = {-1, -1};
static alarm_id_t g_timer_alarm = -1;
static uint8_t g_timer_buf = 0;
static uint16_t g_timer_pos = 0;

static volatile uint16_t g_last_value[NUM_ADC_CHANNELS];
static volatile uint64_t g_last_value_t[NUM_ADC_CHANNELS];

static inline uint8_t
wf_popcount16(uint16_t v)
{
    return (uint8_t)__builtin_popcount(v);
}

void
weft_adc_stream_init(void)
{
    adc_init();
    memset(g_blocks, 0, sizeof(g_blocks));
    g_dma_ch[0] = dma_claim_unused_channel(true);
    g_dma_ch[1] = dma_claim_unused_channel(true);
}

uint16_t
weft_adc_ext_channel_mask(void)
{
    return (uint16_t)((1u << WEFT_ADC_TEMP_CHANNEL) - 1u);
}

bool
weft_adc_stream_configured(void)
{
    return g_configured;
}

bool
weft_adc_stream_running(void)
{
    return g_running;
}

/* mark the block in buffer i as complete; called from IRQ context */
static inline void
wf_block_complete(uint8_t i)
{
    if (g_blocks[i].ready)
        g_dropped++; /* main loop did not send this buffer in time; overwrite it
                      */
    g_blocks[i].block_idx = g_next_block_idx++;
    __dmb();
    g_blocks[i].ready = true;
}

/*
 * DMA mode
 */

static void
wf_dma_irq_handler(void)
{
    for (uint8_t i = 0; i < 2; i++) {
        const int ch = g_dma_ch[i];
        if (!dma_channel_get_irq0_status(ch))
            continue;
        dma_channel_acknowledge_irq0(ch);
        if (!g_running)
            continue;

        wf_block_complete(i);
        /* re-arm for the block after next; the chain from the other channel
         * triggers it */
        dma_channel_set_write_addr(ch, g_buf[i], false);
        dma_channel_set_trans_count(ch, g_block_samples, false);
    }
}

static void
wf_dma_mode_start(void)
{
    for (uint8_t i = 0; i < 2; i++) {
        dma_channel_config cfg = dma_channel_get_default_config(g_dma_ch[i]);
        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
        channel_config_set_read_increment(&cfg, false);
        channel_config_set_write_increment(&cfg, true);
        channel_config_set_dreq(&cfg, DREQ_ADC);
        channel_config_set_chain_to(&cfg, g_dma_ch[i ^ 1]);
        dma_channel_configure(
            g_dma_ch[i],
            &cfg,
            g_buf[i],
            &adc_hw->fifo,
            g_block_samples,
            false);
        dma_channel_set_irq0_enabled(g_dma_ch[i], true);
    }
    irq_set_exclusive_handler(DMA_IRQ_0, wf_dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    adc_run(false);
    adc_fifo_drain();
    adc_set_round_robin(g_mask);
    adc_select_input(g_channels[0]); /* round robin starts at the selected
                                        input: keeps block alignment */
    adc_hw->div = g_div_reg;
    adc_fifo_setup(true, true, 1, false, false);

    dma_channel_start(g_dma_ch[0]);
    const uint64_t start = time_us_64();
    adc_run(true);
    /* the first conversion completes one divider period after start */
    g_t0_us =
        start
        + (uint64_t)((double)(g_div_reg + 256u) / 256.0 / WEFT_ADC_CLOCK_HZ_F * 1e6);
}

static void
wf_dma_mode_stop(void)
{
    adc_run(false);
    irq_set_enabled(DMA_IRQ_0, false);
    dma_channel_abort(g_dma_ch[0]);
    dma_channel_abort(g_dma_ch[1]);
    dma_channel_acknowledge_irq0(g_dma_ch[0]);
    dma_channel_acknowledge_irq0(g_dma_ch[1]);
    dma_channel_set_irq0_enabled(g_dma_ch[0], false);
    dma_channel_set_irq0_enabled(g_dma_ch[1], false);
    irq_remove_handler(DMA_IRQ_0, wf_dma_irq_handler);
    adc_fifo_setup(false, false, 0, false, false);
    adc_fifo_drain();
    adc_set_round_robin(0);
}

/*
 * Timer mode
 */

static int64_t
wf_timer_sample_cb(alarm_id_t id, void *user_data)
{
    (void)id;
    (void)user_data;
    if (!g_running)
        return 0;

    if (g_t0_us == 0)
        g_t0_us = time_us_64();

    uint16_t *buf = g_buf[g_timer_buf];
    for (uint8_t c = 0; c < g_nchan; c++) {
        adc_select_input(g_channels[c]);
        const uint16_t v = adc_read();
        buf[g_timer_pos++] = v;
        g_last_value[g_channels[c]] = v;
    }
    const uint64_t now = time_us_64();
    for (uint8_t c = 0; c < g_nchan; c++)
        g_last_value_t[g_channels[c]] = now;

    if (g_timer_pos >= g_block_samples) {
        wf_block_complete(g_timer_buf);
        g_timer_buf ^= 1;
        g_timer_pos = 0;
    }
    /* negative: reschedule relative to the previous scheduled time (no drift)
     */
    return -(int64_t)g_period_us_timer;
}

static void
wf_timer_mode_start(void)
{
    g_timer_buf = 0;
    g_timer_pos = 0;
    g_t0_us = 0;
    adc_run(false);
    adc_set_round_robin(0);
    g_timer_alarm =
        add_alarm_in_us(g_period_us_timer, wf_timer_sample_cb, NULL, true);
}

static void
wf_timer_mode_stop(void)
{
    if (g_timer_alarm >= 0) {
        cancel_alarm(g_timer_alarm);
        g_timer_alarm = -1;
    }
}

/*
 * Public API
 */

WeftError
weft_adc_stream_configure(
    uint16_t channel_mask,
    uint32_t period_ns,
    uint16_t block_samples)
{
    if (g_running)
        return WEFT_ERROR_BUSY;
    if (channel_mask == 0 || (channel_mask & ~weft_adc_ext_channel_mask()) != 0)
        return WEFT_ERROR_PIN_NOT_ADC;
    if (period_ns == 0)
        return WEFT_ERROR_BAD_RATE;

    const uint8_t nchan = wf_popcount16(channel_mask);
    const WeftAdcTiming timing = weft_adc_timing_for(period_ns, nchan);
    if (!timing.valid)
        return WEFT_ERROR_BAD_RATE;
    const bool use_dma = timing.use_dma;
    const double period_ns_actual = (double)timing.period_ns;
    const uint32_t div_reg = timing.div_reg;
    const uint32_t period_us_timer = timing.period_us;

    /* pick a block size: multiple of the channel count, bounded by the frame
     * capacity */
    const uint16_t max_samples =
        (uint16_t)((WEFT_ADC_MAX_BLOCK_SAMPLES / nchan) * nchan);
    if (block_samples == 0) {
        double rows = (double)WEFT_BLOCK_TARGET_US * 1000.0 / period_ns_actual;
        if (rows < 1)
            rows = 1;
        block_samples = (uint16_t)(rows * nchan);
    }
    block_samples = (uint16_t)((block_samples / nchan) * nchan);
    if (block_samples < nchan)
        block_samples = nchan;
    if (block_samples > max_samples)
        block_samples = max_samples;
    /* keep the DMA IRQ rate sane at very high rates */
    if (use_dma && block_samples < 8 * nchan && (8u * nchan) <= max_samples)
        block_samples = (uint16_t)(8 * nchan);

    g_mask = channel_mask;
    g_nchan = 0;
    for (uint8_t c = 0; c < NUM_ADC_CHANNELS; c++) {
        if (channel_mask & (1u << c))
            g_channels[g_nchan++] = c;
    }
    g_block_samples = block_samples;
    g_rows_per_block = (uint16_t)(block_samples / nchan);
    g_period_ns_actual = period_ns_actual;
    g_div_reg = div_reg;
    g_period_us_timer = period_us_timer;
    g_use_dma = use_dma;

    for (uint8_t i = 0; i < g_nchan; i++)
        adc_gpio_init(ADC_BASE_PIN + g_channels[i]);

    g_configured = true;
    return WEFT_ERROR_NONE;
}

WeftError
weft_adc_stream_start(void)
{
    if (!g_configured)
        return WEFT_ERROR_NOT_SUPPORTED;
    if (g_running)
        return WEFT_ERROR_NONE;

    g_blocks[0].ready = false;
    g_blocks[1].ready = false;
    g_next_block_idx = 0;
    g_dropped = 0;
    g_running = true;

    if (g_use_dma)
        wf_dma_mode_start();
    else
        wf_timer_mode_start();
    return WEFT_ERROR_NONE;
}

void
weft_adc_stream_stop(void)
{
    if (!g_running)
        return;
    g_running = false;
    if (g_use_dma)
        wf_dma_mode_stop();
    else
        wf_timer_mode_stop();
    g_blocks[0].ready = false;
    g_blocks[1].ready = false;
}

void
weft_adc_stream_reset(void)
{
    weft_adc_stream_stop();
    g_configured = false;
    g_mask = 0;
    g_nchan = 0;
}

static int g_taken = -1;

bool
weft_adc_stream_take_block(WeftMsgAdcBlockHdr *hdr, const uint16_t **samples)
{
    if (!g_running || g_taken >= 0)
        return false;

    int pick = -1;
    const uint32_t irq_state = save_and_disable_interrupts();
    const bool r0 = g_blocks[0].ready, r1 = g_blocks[1].ready;
    if (r0 && r1)
        pick = (g_blocks[0].block_idx < g_blocks[1].block_idx) ? 0 : 1;
    else if (r0)
        pick = 0;
    else if (r1)
        pick = 1;
    if (pick < 0) {
        restore_interrupts(irq_state);
        return false;
    }
    const uint32_t block_idx = g_blocks[pick].block_idx;
    const uint16_t dropped = g_dropped;
    g_dropped = 0;
    const uint64_t t0 = g_t0_us;
    restore_interrupts(irq_state);

    hdr->channel_mask = g_mask;
    hdr->sample_count = g_block_samples;
    hdr->period_ns = (uint32_t)lround(g_period_ns_actual);
    hdr->dropped_blocks = dropped;
    hdr->_pad = 0;
    const double row0 = (double)block_idx * (double)g_rows_per_block;
    hdr->t_first_us =
        t0 + (uint64_t)llround(row0 * g_period_ns_actual / 1000.0);

    if (g_use_dma) {
        /* remember the most recent value per channel for single reads */
        const uint16_t *b = g_buf[pick];
        const uint32_t last_row = (uint32_t)(g_block_samples - g_nchan);
        const uint64_t t_last =
            hdr->t_first_us
            + (uint64_t)llround(
                (double)(g_rows_per_block - 1) * g_period_ns_actual / 1000.0);
        for (uint8_t c = 0; c < g_nchan; c++) {
            g_last_value[g_channels[c]] = b[last_row + c];
            g_last_value_t[g_channels[c]] = t_last;
        }
    }

    *samples = g_buf[pick];
    g_taken = pick;
    return true;
}

void
weft_adc_stream_release_block(void)
{
    if (g_taken < 0)
        return;
    g_blocks[g_taken].ready = false;
    g_taken = -1;
}

WeftError
weft_adc_read_once(uint8_t channel, uint16_t *value, uint64_t *t_us)
{
    if (channel >= NUM_ADC_CHANNELS)
        return WEFT_ERROR_PIN_NOT_ADC;

    if (g_running) {
        if ((g_mask & (1u << channel)) == 0)
            return WEFT_ERROR_BUSY;
        const uint32_t irq_state = save_and_disable_interrupts();
        *value = g_last_value[channel];
        *t_us = g_last_value_t[channel];
        restore_interrupts(irq_state);
        return *t_us == 0 ? WEFT_ERROR_BUSY : WEFT_ERROR_NONE;
    }

    if (channel == WEFT_ADC_TEMP_CHANNEL) {
        adc_set_temp_sensor_enabled(true);
    } else {
        adc_gpio_init(ADC_BASE_PIN + channel);
    }
    adc_select_input(channel);
    *value = adc_read();
    *t_us = time_us_64();
    if (channel == WEFT_ADC_TEMP_CHANNEL)
        adc_set_temp_sensor_enabled(false);
    return WEFT_ERROR_NONE;
}
