/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * Weft firmware for Raspberry Pi Pico (RP2040 / RP2350): timestamped,
 * low-latency digital and analog I/O over USB CDC.
 */

#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "pico/binary_info.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"

#include "adc-stream.h"
#include "outputs.h"
#include "pins.h"
#include "usb-link.h"
#include "weft-frame.h"

#define WEFT_WATCHDOG_TIMEOUT_MS 3000
#define WEFT_MAX_EVENTS_PER_LOOP 32

static WeftDecoder g_decoder;

/* received bytes not yet fed to the decoder */
static uint8_t g_rx_buf[256];
static uint32_t g_rx_len;
static uint32_t g_rx_pos;

/* active streams, a session is open while g_streams != 0 */
static WeftStreamMask g_streams;

/* events lost to queue overflow, not yet reported to the host */
static uint32_t g_lost_events;
/* ADC block still waiting for room in the TX FIFO */
static uint8_t g_adc_payload[WEFT_MAX_PAYLOAD];
static uint16_t g_adc_payload_len;

static void
wf_reset_all(void)
{
    weft_adc_stream_reset();
    weft_pins_reset_all();
    g_streams = 0;
    g_lost_events = 0;
    g_adc_payload_len = 0;
}

/*
 * Requests
 */

/* reply with ACK or NACK */
static void
wf_send_result(const WeftDecoder *d, WeftError err)
{
    if (err == WEFT_ERROR_NONE) {
        const WeftMsgAck ack = {.req_type = d->type};
        weft_usb_link_send(WEFT_MSG_ACK, d->seq, &ack, sizeof(ack));
    } else {
        const WeftMsgNack nack = {.req_type = d->type, .error = (uint8_t)err};
        weft_usb_link_send(WEFT_MSG_NACK, d->seq, &nack, sizeof(nack));
    }
}

/* copy the request payload into @msg, or NACK the request if its length is not @size */
static bool
wf_take_payload(const WeftDecoder *d, void *msg, size_t size)
{
    if (d->len != size) {
        wf_send_result(d, WEFT_ERROR_BAD_LENGTH);
        return false;
    }
    memcpy(msg, d->payload, size);
    return true;
}

/* RESET and REBOOT_BOOTSEL must carry WEFT_RESET_MAGIC, so junk data can not trigger them */
static bool
wf_take_reset_magic(const WeftDecoder *d)
{
    WeftMsgReset m;
    if (!wf_take_payload(d, &m, sizeof(m)))
        return false;
    if (m.magic != WEFT_RESET_MAGIC) {
        wf_send_result(d, WEFT_ERROR_BAD_VALUE);
        return false;
    }
    return true;
}

static void
wf_send_ident(const WeftDecoder *d)
{
    WeftMsgIdentReply r = {
        .proto_major = WEFT_PROTO_VERSION_MAJOR,
        .proto_minor = WEFT_PROTO_VERSION_MINOR,
        .fw_major = WEFT_FW_VERSION_MAJOR,
        .fw_minor = WEFT_FW_VERSION_MINOR,
        .fw_patch = WEFT_FW_VERSION_PATCH,
        .gpio_count = NUM_BANK0_GPIOS,
        .adc_channel_count = NUM_ADC_CHANNELS,
        .adc_ext_channel_mask = weft_adc_stream_ext_channel_mask(),
        .pwm_slices = NUM_PWM_SLICES,
        .max_payload = WEFT_MAX_PAYLOAD,
        .adc_base_pin = ADC_BASE_PIN,
#if defined(PICO_DEFAULT_LED_PIN)
        .led_pin = PICO_DEFAULT_LED_PIN,
#else
        .led_pin = WEFT_PIN_NONE,
#endif
        .sys_clock_hz = clock_get_hz(clk_sys),
        .reserved_pin_mask = weft_pins_reserved_mask(),
        .adc_max_rate = weft_adc_stream_max_rate(),
        .pwm_min_freq_hz = weft_outputs_pwm_min_freq_hz(),
        .pwm_max_freq_hz = weft_outputs_pwm_max_freq_hz(),
    };
#if PICO_RP2040
    r.chip = WEFT_CHIP_RP2040;
#elif PICO_RP2350 && PICO_RP2350A
    r.chip = WEFT_CHIP_RP2350A;
#elif PICO_RP2350
    r.chip = WEFT_CHIP_RP2350B;
#else
    r.chip = WEFT_CHIP_UNKNOWN;
#endif

    pico_unique_board_id_t uid;
    pico_get_unique_board_id(&uid);
    memcpy(r.unique_id, uid.id, sizeof(r.unique_id));
    strncpy(r.board, PICO_BOARD, sizeof(r.board) - 1);

    weft_usb_link_send(WEFT_MSG_IDENT_REPLY, d->seq, &r, sizeof(r));
}

/* reply with PWM_CONFIG for a slice running at @freq_hz (0 = default) */
static void
wf_send_pwm_config(const WeftDecoder *d, uint32_t freq_hz)
{
    WeftMsgPwmConfig r;
    weft_outputs_pwm_config(freq_hz, &r);
    weft_usb_link_send(WEFT_MSG_PWM_CONFIG, d->seq, &r, sizeof(r));
}

static WeftError
wf_stream_start(WeftStreamMask mask)
{
    if (mask & WEFT_STREAM_ADC) {
        const WeftError err = weft_adc_stream_start();
        if (err != WEFT_ERROR_NONE)
            return err;
    }
    if ((mask & WEFT_STREAM_DIGITAL) && !(g_streams & WEFT_STREAM_DIGITAL)) {
        weft_pins_set_reporting(true);
        weft_pins_emit_initial_snapshots();
    }
    g_streams |= mask;
    return WEFT_ERROR_NONE;
}

static void
wf_stream_stop(WeftStreamMask mask)
{
    if (mask & WEFT_STREAM_DIGITAL) {
        weft_pins_set_reporting(false);
        g_lost_events = 0;
    }
    if (mask & WEFT_STREAM_ADC) {
        weft_adc_stream_stop();
        g_adc_payload_len = 0;
    }
    g_streams &= ~mask;
}

static void
wf_dispatch(const WeftDecoder *d, uint64_t t_rx)
{
    switch (d->type) {
    case WEFT_MSG_PING: {
        WeftMsgPing m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        const WeftMsgPong pong = {.t1_host_us = m.t1_host_us, .t_rx_us = t_rx, .t_tx_us = time_us_64()};
        weft_usb_link_send(WEFT_MSG_PONG, d->seq, &pong, sizeof(pong));
        return;
    }

    case WEFT_MSG_IDENT_REQ:
        wf_send_ident(d);
        return;

    case WEFT_MSG_RESET:
        if (!wf_take_reset_magic(d))
            return;
        wf_reset_all();
        wf_send_result(d, WEFT_ERROR_NONE);
        return;

    case WEFT_MSG_SET_PIN_MODE: {
        WeftMsgSetPinMode m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        const WeftError err = weft_pins_set_mode(m.pin, m.mode, m.flags, m.param);
        if (err == WEFT_ERROR_NONE && m.mode == WEFT_PIN_PWM)
            wf_send_pwm_config(d, m.param);
        else
            wf_send_result(d, err);
        return;
    }

    case WEFT_MSG_SET_ADC: {
        WeftMsgSetAdc m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        WeftMsgAdcConfig r;
        const WeftError err = weft_adc_stream_configure(m.channel_mask, m.period_ns, m.block_samples, &r);
        if (err != WEFT_ERROR_NONE) {
            wf_send_result(d, err);
            return;
        }
        weft_usb_link_send(WEFT_MSG_ADC_CONFIG, d->seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_WRITE_DIGITAL: {
        WeftMsgWriteDigital m;
        if (wf_take_payload(d, &m, sizeof(m)))
            wf_send_result(d, weft_outputs_write_digital(m.pin, m.level, m.exec_at_us));
        return;
    }

    case WEFT_MSG_WRITE_PWM: {
        WeftMsgWritePwm m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        const WeftError err = weft_outputs_write_pwm(m.pin, m.duty, m.freq_hz, m.exec_at_us);
        if (err == WEFT_ERROR_NONE && m.freq_hz != 0)
            wf_send_pwm_config(d, m.freq_hz);
        else
            wf_send_result(d, err);
        return;
    }

    case WEFT_MSG_PULSE_DIGITAL: {
        WeftMsgPulseDigital m;
        if (wf_take_payload(d, &m, sizeof(m)))
            wf_send_result(d, weft_outputs_pulse_digital(m.pin, m.level, m.duration_us, m.exec_at_us));
        return;
    }

    case WEFT_MSG_PULSE_PWM: {
        WeftMsgPulsePwm m;
        if (wf_take_payload(d, &m, sizeof(m)))
            wf_send_result(d, weft_outputs_pulse_pwm(m.pin, m.duty, m.duration_us, m.exec_at_us));
        return;
    }

    case WEFT_MSG_READ_ANALOG_ONCE: {
        WeftMsgReadAnalogOnce m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        uint16_t value;
        uint64_t t_us;
        const WeftError err = weft_adc_stream_read_once(m.channel, &value, &t_us);
        if (err != WEFT_ERROR_NONE) {
            wf_send_result(d, err);
            return;
        }
        const WeftMsgAdcOnce r = {.channel = m.channel, .value = value, .t_us = t_us};
        weft_usb_link_send(WEFT_MSG_ADC_ONCE, d->seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_READ_DIGITAL_ONCE: {
        WeftMsgReadDigitalOnce m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        uint8_t level;
        uint64_t t_us;
        const WeftError err = weft_pins_read_digital(m.pin, &level, &t_us);
        if (err != WEFT_ERROR_NONE) {
            wf_send_result(d, err);
            return;
        }
        const WeftMsgDigitalOnce r = {.pin = m.pin, .level = level, .t_us = t_us};
        weft_usb_link_send(WEFT_MSG_DIGITAL_ONCE, d->seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_STREAM_START:
    case WEFT_MSG_STREAM_STOP: {
        WeftMsgStream m;
        if (!wf_take_payload(d, &m, sizeof(m)))
            return;
        if (m.mask == 0 || (m.mask & ~WEFT_STREAM_ALL) != 0) {
            wf_send_result(d, WEFT_ERROR_BAD_VALUE);
        } else if (d->type == WEFT_MSG_STREAM_START) {
            wf_send_result(d, wf_stream_start(m.mask));
        } else {
            wf_stream_stop(m.mask);
            wf_send_result(d, WEFT_ERROR_NONE);
        }
        return;
    }

    case WEFT_MSG_REBOOT_BOOTSEL:
        if (!wf_take_reset_magic(d))
            return;
        wf_reset_all();
        wf_send_result(d, WEFT_ERROR_NONE);
        weft_usb_link_flush(500); /* let the ACK leave before the USB controller disappears */
        rom_reset_usb_boot_extra(-1, 0, false);
        return;

    default:
        wf_send_result(d, WEFT_ERROR_UNKNOWN_TYPE);
        return;
    }
}

/*
 * Main loop
 */

/*
 * Feed the decoder only while weft_usb_link_can_reply(), i.e. while the reply queue has room for the
 * largest reply. Otherwise requests stay in the RX FIFO, and once that is full, the host's writes
 * stall until we catch up.
 */
static void
wf_pump_rx(void)
{
    while (weft_usb_link_can_reply()) {
        if (g_rx_pos == g_rx_len) {
            g_rx_pos = 0;
            g_rx_len = weft_usb_link_read(g_rx_buf, sizeof(g_rx_buf));
            if (g_rx_len == 0)
                return;
        }
        if (weft_decoder_push(&g_decoder, g_rx_buf[g_rx_pos++]))
            wf_dispatch(&g_decoder, time_us_64());
    }
}

static void
wf_pump_digital_events(void)
{
    WeftMsgDigitalEvent ev;
    for (int i = 0; i < WEFT_MAX_EVENTS_PER_LOOP && weft_pins_peek_event(&ev); i++) {
        if (!weft_usb_link_send_unsolicited(WEFT_MSG_DIGITAL_EVENT, &ev, sizeof(ev)))
            return; /* stays queued, retried on the next pass */
        weft_pins_consume_event();
    }

    g_lost_events += weft_pins_take_overflow();
    if (g_lost_events > 0) {
        const WeftMsgEventOverflow ov = {.lost_count = g_lost_events};
        if (weft_usb_link_send_unsolicited(WEFT_MSG_EVENT_OVERFLOW, &ov, sizeof(ov)))
            g_lost_events = 0;
    }
}

static void
wf_pump_adc_blocks(void)
{
    if (g_adc_payload_len == 0)
        g_adc_payload_len = weft_adc_stream_take_block(g_adc_payload);
    if (g_adc_payload_len > 0 && weft_usb_link_send_unsolicited(WEFT_MSG_ADC_BLOCK, g_adc_payload, g_adc_payload_len))
        g_adc_payload_len = 0;
}

static void
wf_update_status_led(bool connected)
{
#if defined(PICO_DEFAULT_LED_PIN)
    /* the LED shows whether a host has the port open, unless the host configured PICO_DEFAULT_LED_PIN */
    if (weft_pins_get_mode(PICO_DEFAULT_LED_PIN) != WEFT_PIN_UNUSED)
        return;
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, connected);
#else
    (void)connected;
#endif
}

int
main(void)
{
    bi_decl(bi_program_feature("Weft protocol v" __XSTRING(WEFT_PROTO_VERSION_MAJOR)));

    weft_pins_init();
    weft_outputs_init();
    weft_adc_stream_init();
    weft_decoder_init(&g_decoder);
#if defined(PICO_DEFAULT_LED_PIN)
    gpio_init(PICO_DEFAULT_LED_PIN);
#endif

    weft_usb_link_init();
    watchdog_enable(WEFT_WATCHDOG_TIMEOUT_MS, true);

    bool was_connected = false;
    while (true) {
        watchdog_update();
        weft_usb_link_task();

        const bool connected = weft_usb_link_connected();
        if (was_connected && !connected) {
            weft_usb_link_discard();
            g_rx_len = g_rx_pos = 0;
            weft_decoder_init(&g_decoder);
            /* reset only if a session was running, so programs that just probe the port leave the pins alone */
            if (g_streams != 0)
                wf_reset_all();
        }
        was_connected = connected;
        wf_update_status_led(connected);
        if (!connected)
            continue;

        wf_pump_rx();
        weft_pins_resume_paused();
        if (g_streams & WEFT_STREAM_DIGITAL)
            wf_pump_digital_events();
        if (g_streams & WEFT_STREAM_ADC)
            wf_pump_adc_blocks();
    }
    return 0;
}
