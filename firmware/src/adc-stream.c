/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "adc-stream.h"

#include <string.h>

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/platform_defs.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/time.h"

#include "pins.h"
#include "weft-adc.h"

/*
 * Continuous ADC acquisition into channel-interleaved blocks.
 *
 * In DMA mode (fast rates), the ADC runs free in round-robin mode, paced by its own divider
 * (48 MHz USB clock), and DMA fills two ping-pong block buffers.
 * In timer mode (rates too slow for the divider), a hardware alarm samples all channels once per row.
 * Both acquisition modes produce the same block format.
 *
 * Row timestamps are g_t0_us plus row * period_ticks converted to µs. The period is exact in
 * ticks of 1/256 ADC cycle, so the timestamps do not drift.
 *
 * The hardware fills one buffer while the main loop copies out the other. If a buffer completes
 * while the other one still holds an untaken block, that older block is dropped, as the
 * hardware overwrites it next.
 */

#define WEFT_BLOCK_TARGET_US 10000 /* auto block size: ~10 ms of data */
#define WEFT_DMA_MIN_BLOCK_US 250  /* shortest DMA block, the IRQ must re-arm a buffer within one block period */

/* configuration */
static bool g_configured;
static WeftAdcTiming g_timing;
static uint16_t g_mask;
static uint8_t g_channels[NUM_ADC_CHANNELS]; /* ascending channel numbers in the mask */
static uint8_t g_nchan;
static uint16_t g_block_samples;
static uint16_t g_rows_per_block;

/* acquisition state, shared with the DMA / timer interrupt */
static volatile bool g_running;
static uint16_t g_buf[2][WEFT_ADC_MAX_BLOCK_SAMPLES];
static volatile bool g_ready[2];         /* buffer holds a complete, untaken block */
static volatile uint64_t g_block_idx[2]; /* index of the block in each buffer */
static volatile uint64_t g_next_block_idx;
static volatile uint16_t g_dropped; /* blocks dropped since the last one taken */
static uint64_t g_t0_us;            /* device time of row 0 */

static int g_dma_ch[2] = {-1, -1};
static alarm_id_t g_timer_alarm;
static uint g_timer_buf;
static uint16_t g_timer_pos;

/* most recent streamed value per channel, for single reads while streaming */
static uint16_t g_last_value[NUM_ADC_CHANNELS];
static uint64_t g_last_value_t; /* 0 = no block taken yet */

/* mark buffer @i complete, the hardware refills the other one from now on (IRQ context) */
static void
wf_block_complete(uint i)
{
    const uint other = i ^ 1u;
    if (g_ready[other]) {
        g_ready[other] = false;
        if (g_dropped < UINT16_MAX)
            g_dropped++;
    }
    g_block_idx[i] = g_next_block_idx++;
    __dmb();
    g_ready[i] = true;
}

/*
 * DMA mode
 */

static void
wf_dma_irq_handler(void)
{
    for (uint i = 0; i < 2; i++) {
        const int ch = g_dma_ch[i];
        if (!dma_channel_get_irq0_status(ch))
            continue;
        dma_channel_acknowledge_irq0(ch);
        if (!g_running)
            continue;

        wf_block_complete(i);
        /* re-arm for the block after next, the other channel triggers ch via chain_to */
        dma_channel_set_write_addr(ch, g_buf[i], false);
        dma_channel_set_trans_count(ch, g_block_samples, false);
    }
}

static void
wf_dma_mode_start(void)
{
    for (uint i = 0; i < 2; i++) {
        dma_channel_config cfg = dma_channel_get_default_config(g_dma_ch[i]);
        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
        channel_config_set_read_increment(&cfg, false);
        channel_config_set_write_increment(&cfg, true);
        channel_config_set_dreq(&cfg, DREQ_ADC);
        channel_config_set_chain_to(&cfg, g_dma_ch[i ^ 1]);
        dma_channel_configure(g_dma_ch[i], &cfg, g_buf[i], &adc_hw->fifo, g_block_samples, false);
        dma_channel_set_irq0_enabled(g_dma_ch[i], true);
    }
    irq_set_enabled(DMA_IRQ_0, true);

    adc_set_round_robin(g_mask);
    /* round robin starts at the selected input, so each block starts with the lowest channel */
    adc_select_input(g_channels[0]);
    adc_hw->div = g_timing.dma.div_reg;
    adc_fifo_setup(true, true, 1, false, false);

    dma_channel_start(g_dma_ch[0]);
    const uint64_t start = time_us_64();
    adc_run(true);
    /* the first conversion completes one conversion period after start */
    g_t0_us = start + weft_adc_ticks_to_us(g_timing.period_ticks / g_nchan);
}

static void
wf_dma_mode_stop(void)
{
    adc_run(false);
    adc_fifo_setup(false, false, 0, false, false); /* DREQ off */
    irq_set_enabled(DMA_IRQ_0, false);

    /* clear EN before the abort, so a completing channel can not trigger its chained partner (see RP2350-E5) */
    const uint32_t mask = (1u << g_dma_ch[0]) | (1u << g_dma_ch[1]);
    for (uint i = 0; i < 2; i++)
        hw_clear_bits(&dma_hw->ch[g_dma_ch[i]].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    dma_hw->abort = mask;
    while (dma_hw->abort & mask)
        tight_loop_contents();

    for (uint i = 0; i < 2; i++) {
        dma_channel_acknowledge_irq0(g_dma_ch[i]);
        dma_channel_set_irq0_enabled(g_dma_ch[i], false);
    }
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

    uint16_t *buf = g_buf[g_timer_buf];
    for (uint c = 0; c < g_nchan; c++) {
        adc_select_input(g_channels[c]);
        buf[g_timer_pos++] = adc_read();
    }
    if (g_timer_pos >= g_block_samples) {
        wf_block_complete(g_timer_buf);
        g_timer_buf ^= 1u;
        g_timer_pos = 0;
    }

    /* a negative value reschedules relative to the previous target time, so the period does not drift */
    return -(int64_t)g_timing.timer.period_us;
}

static WeftError
wf_timer_mode_start(void)
{
    g_timer_buf = 0;
    g_timer_pos = 0;

    g_t0_us = time_us_64() + g_timing.timer.period_us;
    g_timer_alarm = add_alarm_at(from_us_since_boot(g_t0_us), wf_timer_sample_cb, NULL, true);
    return g_timer_alarm > 0 ? WEFT_ERROR_NONE : WEFT_ERROR_NO_ALARM_SLOT;
}

static void
wf_timer_mode_stop(void)
{
    if (g_timer_alarm > 0)
        cancel_alarm(g_timer_alarm);
    g_timer_alarm = 0;
}

/*
 * Public API
 */

void
weft_adc_stream_init(void)
{
    adc_init();
    g_dma_ch[0] = dma_claim_unused_channel(true);
    g_dma_ch[1] = dma_claim_unused_channel(true);
    irq_set_exclusive_handler(DMA_IRQ_0, wf_dma_irq_handler);
}

uint16_t
weft_adc_stream_ext_channel_mask(void)
{
    /* GPIO channels minus weft_pins_reserved_mask(), e.g. GPIO 29 (VSYS on the Pico) */
    const uint16_t gpio_channels = (uint16_t)((1u << ADC_TEMPERATURE_CHANNEL_NUM) - 1u);
    return gpio_channels & (uint16_t)~(weft_pins_reserved_mask() >> ADC_BASE_PIN);
}

bool
weft_adc_stream_uses_pin(uint pin)
{
    if (!g_running || !weft_adc_stream_pin_has_channel(pin))
        return false;
    return (g_mask & (1u << (pin - ADC_BASE_PIN))) != 0;
}

uint32_t
weft_adc_stream_max_rate(void)
{
    return WEFT_ADC_MAX_RATE < WEFT_ADC_STREAM_USB_MAX_RATE ? WEFT_ADC_MAX_RATE : WEFT_ADC_STREAM_USB_MAX_RATE;
}

WeftError
weft_adc_stream_configure(uint16_t channel_mask, uint32_t period_ns, uint16_t block_samples, WeftMsgAdcConfig *config)
{
    if (g_running)
        return WEFT_ERROR_BUSY;
    if (channel_mask == 0 || (channel_mask & ~weft_adc_stream_ext_channel_mask()) != 0)
        return WEFT_ERROR_PIN_NOT_ADC;

    /* rounded down, so a rate of exactly weft_adc_stream_max_rate() passes (see WeftMsgSetAdc) */
    const uint nchan = (uint)__builtin_popcount(channel_mask);
    if (period_ns < (uint64_t)nchan * 1000000000u / weft_adc_stream_max_rate())
        return WEFT_ERROR_BAD_RATE;
    WeftAdcTiming timing;
    if (!weft_adc_timing_for(period_ns, nchan, &timing))
        return WEFT_ERROR_BAD_RATE;

    /* rows per block: as requested or ~WEFT_BLOCK_TARGET_US of data, at least WEFT_DMA_MIN_BLOCK_US long in
     * DMA mode, and at most WEFT_ADC_MAX_BLOCK_SAMPLES */
    uint32_t rows = block_samples ? block_samples / nchan : WEFT_BLOCK_TARGET_US * 1000u / timing.period_ns;
    if (timing.pacing == WEFT_ADC_PACING_DMA) {
        const uint32_t min_rows = (WEFT_DMA_MIN_BLOCK_US * 1000u + timing.period_ns - 1) / timing.period_ns;
        if (rows < min_rows)
            rows = min_rows;
    }
    if (rows > WEFT_ADC_MAX_BLOCK_SAMPLES / nchan)
        rows = WEFT_ADC_MAX_BLOCK_SAMPLES / nchan;
    if (rows < 1)
        rows = 1;

    /* switch the pins of channel_mask to analog input, can not fail as the mask was checked above */
    for (uint ch = 0; ch < ADC_TEMPERATURE_CHANNEL_NUM; ch++) {
        const uint pin = ADC_BASE_PIN + ch;
        if ((channel_mask & (1u << ch)) != 0 && weft_pins_get_mode(pin) != WEFT_PIN_AIN)
            weft_pins_set_mode(pin, WEFT_PIN_AIN, 0, 0);
    }

    g_timing = timing;
    g_mask = channel_mask;
    g_nchan = 0;
    for (uint c = 0; c < NUM_ADC_CHANNELS; c++) {
        if (channel_mask & (1u << c))
            g_channels[g_nchan++] = (uint8_t)c;
    }
    g_rows_per_block = (uint16_t)rows;
    g_block_samples = (uint16_t)(rows * nchan);
    g_configured = true;

    *config = (WeftMsgAdcConfig){
        .period_ticks = timing.period_ticks,
        .ticks_per_us = WEFT_ADC_TICKS_PER_US,
        .column_ticks = timing.column_ticks,
        .period_ns = timing.period_ns,
    };
    return WEFT_ERROR_NONE;
}

WeftError
weft_adc_stream_start(void)
{
    if (!g_configured)
        return WEFT_ERROR_NOT_SUPPORTED;
    if (g_running)
        return WEFT_ERROR_NONE;
    for (uint c = 0; c < g_nchan; c++) {
        if (weft_pins_get_mode(ADC_BASE_PIN + g_channels[c]) != WEFT_PIN_AIN)
            return WEFT_ERROR_PIN_NOT_ADC;
    }

    g_ready[0] = g_ready[1] = false;
    g_next_block_idx = 0;
    g_dropped = 0;
    g_last_value_t = 0;
    g_running = true;

    if (g_timing.pacing == WEFT_ADC_PACING_DMA) {
        wf_dma_mode_start();
        return WEFT_ERROR_NONE;
    }

    const WeftError err = wf_timer_mode_start();
    if (err != WEFT_ERROR_NONE)
        g_running = false;
    return err;
}

void
weft_adc_stream_stop(void)
{
    if (!g_running)
        return;
    g_running = false;
    if (g_timing.pacing == WEFT_ADC_PACING_DMA)
        wf_dma_mode_stop();
    else
        wf_timer_mode_stop();
}

void
weft_adc_stream_reset(void)
{
    weft_adc_stream_stop();
    g_configured = false;
}

/* true while the hardware writes into buffer @i */
static bool
wf_buffer_filling(uint i)
{
    /* chain_to restarts buffer @i in hardware before the IRQ of the other channel drops its block,
     * timer mode only switches buffers in the alarm callback */
    return g_timing.pacing == WEFT_ADC_PACING_DMA && dma_channel_is_busy(g_dma_ch[i]);
}

uint16_t
weft_adc_stream_take_block(uint8_t *payload)
{
    if (!g_running)
        return 0;
    const uint i = g_ready[0] ? 0 : 1;
    if (!g_ready[i])
        return 0;

    const uint64_t block_idx = g_block_idx[i];
    __dmb();
    const size_t data_len = (size_t)g_block_samples * sizeof(uint16_t);
    uint8_t *data = payload + sizeof(WeftMsgAdcBlockHdr);
    memcpy(data, g_buf[i], data_len);

    /* if the hardware started refilling g_buf[i] during the memcpy(), wf_block_complete() drops that block */
    uint16_t dropped = 0;
    const uint32_t irq_state = save_and_disable_interrupts();
    const bool intact = g_ready[i] && g_block_idx[i] == block_idx && !wf_buffer_filling(i);
    if (intact) {
        g_ready[i] = false;
        dropped = g_dropped;
        g_dropped = 0;
    }
    restore_interrupts(irq_state);
    if (!intact)
        return 0;

    const uint64_t row0 = block_idx * g_rows_per_block;
    const WeftMsgAdcBlockHdr hdr = {
        .channel_mask = g_mask,
        .sample_count = g_block_samples,
        .period_ns = g_timing.period_ns,
        .t_first_us = g_t0_us + weft_adc_row_offset_us(g_timing.period_ticks, row0),
        .dropped_blocks = dropped,
        ._pad = 0,
    };
    memcpy(payload, &hdr, sizeof(hdr));

    /* remember the last row for single reads (from the copy, g_buf may be refilled already) */
    const uint8_t *last_row = data + data_len - g_nchan * sizeof(uint16_t);
    for (uint c = 0; c < g_nchan; c++)
        memcpy(&g_last_value[g_channels[c]], last_row + c * sizeof(uint16_t), sizeof(uint16_t));
    g_last_value_t = g_t0_us + weft_adc_row_offset_us(g_timing.period_ticks, row0 + g_rows_per_block - 1);

    return (uint16_t)(sizeof(hdr) + data_len);
}

/* internal channels with a signal we can measure */
static bool
wf_internal_channel_readable(uint channel)
{
    if (channel == ADC_TEMPERATURE_CHANNEL_NUM)
        return true;
#if defined(PICO_VSYS_PIN) && !(defined(CYW43_USES_VSYS_PIN) && CYW43_USES_VSYS_PIN)
    /* on the wireless boards, the VSYS pin is the wireless chip's SPI clock */
    if (channel == PICO_VSYS_PIN - ADC_BASE_PIN)
        return true;
#endif
    return false;
}

WeftError
weft_adc_stream_read_once(uint8_t channel, uint16_t *value, uint64_t *t_us)
{
    if (channel >= NUM_ADC_CHANNELS)
        return WEFT_ERROR_PIN_NOT_ADC;
    const uint16_t bit = (uint16_t)(1u << channel);
    const bool internal = (weft_adc_stream_ext_channel_mask() & bit) == 0;
    if (internal && !wf_internal_channel_readable(channel))
        return WEFT_ERROR_PIN_NOT_ADC;
    if (!internal && weft_pins_get_mode(ADC_BASE_PIN + channel) != WEFT_PIN_AIN)
        return WEFT_ERROR_PIN_NOT_ADC;

    if (g_running) {
        /* the ADC belongs to the stream, answer with the latest streamed value */
        if ((g_mask & bit) == 0 || g_last_value_t == 0)
            return WEFT_ERROR_BUSY;
        *value = g_last_value[channel];
        *t_us = g_last_value_t;
        return WEFT_ERROR_NONE;
    }

    if (channel == ADC_TEMPERATURE_CHANNEL_NUM)
        adc_set_temp_sensor_enabled(true);
    else if (internal)
        adc_gpio_init(ADC_BASE_PIN + channel); /* reserved pin with a board signal, i.e. VSYS */
    adc_select_input(channel);
    *value = adc_read();
    *t_us = time_us_64();
    if (channel == ADC_TEMPERATURE_CHANNEL_NUM)
        adc_set_temp_sensor_enabled(false);
    return WEFT_ERROR_NONE;
}
