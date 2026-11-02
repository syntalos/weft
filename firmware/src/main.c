/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 *
 * Weft firmware for Raspberry Pi Pico (RP2040 / RP2350): timestamped,
 * low-latency digital and analog I/O for Syntalos over USB CDC.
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
#include "weft-version.h"

#ifndef PICO_BOARD
#define PICO_BOARD "unknown"
#endif

#define WEFT_WATCHDOG_TIMEOUT_MS 3000
#define WEFT_MAX_EVENTS_PER_LOOP 32

static WeftDecoder g_decoder;
static WeftStreamMask g_streams = 0;
static uint8_t g_payload_scratch[WEFT_MAX_PAYLOAD];

/* A session is active while the host streams data. Only then does a DTR drop
 * reset the board; other programs poking at the port outside a session cannot
 * disturb anything. */
static bool g_session = false;

static void
wf_reset_all(void)
{
    weft_adc_stream_reset();
    weft_outputs_reset_all();
    weft_pins_reset_all();
    g_streams = 0;
    g_session = false;
    weft_decoder_init(&g_decoder);
}

static void
wf_send_ack(uint8_t req_seq, uint8_t req_type)
{
    const WeftMsgAck ack = {.req_seq = req_seq, .req_type = req_type};
    weft_usb_link_send(WEFT_MSG_ACK, req_seq, &ack, sizeof(ack));
}

static void
wf_send_nack(uint8_t req_seq, uint8_t req_type, WeftError err)
{
    const WeftMsgNack nack = {
        .req_seq = req_seq,
        .req_type = req_type,
        .error = (uint8_t)err,
        ._pad = 0};
    weft_usb_link_send(WEFT_MSG_NACK, req_seq, &nack, sizeof(nack));
}

static void
wf_send_result(uint8_t req_seq, uint8_t req_type, WeftError err)
{
    if (err == WEFT_ERROR_NONE)
        wf_send_ack(req_seq, req_type);
    else
        wf_send_nack(req_seq, req_type, err);
}

static void
wf_send_ident(uint8_t req_seq)
{
    WeftMsgIdentReply r;
    memset(&r, 0, sizeof(r));
    r.proto_major = WEFT_PROTO_VERSION_MAJOR;
    r.proto_minor = WEFT_PROTO_VERSION_MINOR;
    r.fw_major = WEFT_FW_VERSION_MAJOR;
    r.fw_minor = WEFT_FW_VERSION_MINOR;
    r.fw_patch = WEFT_FW_VERSION_PATCH;
#if PICO_RP2040
    r.chip = WEFT_CHIP_RP2040;
#elif PICO_RP2350
#if PICO_RP2350A
    r.chip = WEFT_CHIP_RP2350A;
#else
    r.chip = WEFT_CHIP_RP2350B;
#endif
#else
    r.chip = WEFT_CHIP_UNKNOWN;
#endif
    r.gpio_count = NUM_BANK0_GPIOS;
    r.adc_channel_count = NUM_ADC_CHANNELS;
    r.adc_ext_channel_mask = weft_adc_ext_channel_mask();
    r.pwm_slices = NUM_PWM_SLICES;
    r.max_payload = WEFT_MAX_PAYLOAD;
    r.adc_base_pin = ADC_BASE_PIN;

    pico_unique_board_id_t uid;
    pico_get_unique_board_id(&uid);
    memcpy(r.unique_id, uid.id, sizeof(r.unique_id));
    strncpy(r.board, PICO_BOARD, sizeof(r.board) - 1);
    r.sys_clock_hz = clock_get_hz(clk_sys);
    r.reserved_pin_mask = weft_pins_reserved_mask();

    weft_usb_link_send(WEFT_MSG_IDENT_REPLY, req_seq, &r, sizeof(r));
}

/* RESET / REBOOT_BOOTSEL must carry the magic value, so junk can never trigger
 * them */
static bool
wf_reset_magic_ok(const WeftDecoder *d)
{
    WeftMsgReset m;
    if (d->len != sizeof(m))
        return false;
    memcpy(&m, d->payload, sizeof(m));
    return m.magic == WEFT_RESET_MAGIC;
}

static void
wf_dispatch(const WeftDecoder *d, uint64_t t_rx)
{
    const uint8_t type = d->type;
    const uint8_t seq = d->seq;
    const uint8_t *p = d->payload;

    switch (type) {
    case WEFT_MSG_PING: {
        if (d->len != sizeof(WeftMsgPing)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgPong pong;
        memcpy(&pong.t1_host_us, p, sizeof(pong.t1_host_us));
        pong.t_rx_us = t_rx;
        pong.t_tx_us = time_us_64();
        weft_usb_link_send(WEFT_MSG_PONG, seq, &pong, sizeof(pong));
        return;
    }

    case WEFT_MSG_IDENT_REQ:
        wf_send_ident(seq);
        return;

    case WEFT_MSG_RESET:
        if (!wf_reset_magic_ok(d)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_VALUE);
            return;
        }
        wf_reset_all();
        wf_send_ack(seq, type);
        return;

    case WEFT_MSG_SET_PIN_MODE: {
        if (d->len != sizeof(WeftMsgSetPinMode)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgSetPinMode m;
        memcpy(&m, p, sizeof(m));
        wf_send_result(seq, type, weft_pins_set_mode(m.pin, m.mode, m.flags, m.param));
        return;
    }

    case WEFT_MSG_SET_ADC: {
        if (d->len != sizeof(WeftMsgSetAdc)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgSetAdc m;
        memcpy(&m, p, sizeof(m));
        const WeftError err =
            weft_adc_stream_configure(m.channel_mask, m.period_ns, m.block_samples);
        if (err == WEFT_ERROR_NONE) {
            for (uint8_t c = 0; c < NUM_ADC_CHANNELS - 1; c++) {
                if (m.channel_mask & (1u << c))
                    g_pins[ADC_BASE_PIN + c].mode = WEFT_PIN_AIN;
            }
        }
        wf_send_result(seq, type, err);
        return;
    }

    case WEFT_MSG_WRITE_DIGITAL: {
        if (d->len != sizeof(WeftMsgWriteDigital)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgWriteDigital m;
        memcpy(&m, p, sizeof(m));
        wf_send_result(
            seq,
            type,
            weft_outputs_write_digital(m.pin, m.level, m.exec_at_us));
        return;
    }

    case WEFT_MSG_WRITE_PWM: {
        if (d->len != sizeof(WeftMsgWritePwm)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgWritePwm m;
        memcpy(&m, p, sizeof(m));
        wf_send_result(
            seq,
            type,
            weft_outputs_write_pwm(m.pin, m.duty, m.freq_hz, m.exec_at_us));
        return;
    }

    case WEFT_MSG_PULSE_DIGITAL: {
        if (d->len != sizeof(WeftMsgPulseDigital)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgPulseDigital m;
        memcpy(&m, p, sizeof(m));
        wf_send_result(
            seq,
            type,
            weft_outputs_pulse_digital(m.pin, m.level, m.duration_us, m.exec_at_us));
        return;
    }

    case WEFT_MSG_PULSE_PWM: {
        if (d->len != sizeof(WeftMsgPulsePwm)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgPulsePwm m;
        memcpy(&m, p, sizeof(m));
        wf_send_result(
            seq,
            type,
            weft_outputs_pulse_pwm(m.pin, m.duty, m.duration_us, m.exec_at_us));
        return;
    }

    case WEFT_MSG_READ_ANALOG_ONCE: {
        if (d->len != sizeof(WeftMsgReadAnalogOnce)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        uint16_t value = 0;
        uint64_t t_us = 0;
        const WeftError err = weft_adc_read_once(p[0], &value, &t_us);
        if (err != WEFT_ERROR_NONE) {
            wf_send_nack(seq, type, err);
            return;
        }
        const WeftMsgAdcOnce r =
            {.req_seq = seq, .channel = p[0], .value = value, .t_us = t_us};
        weft_usb_link_send(WEFT_MSG_ADC_ONCE, seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_READ_DIGITAL_ONCE: {
        if (d->len != sizeof(WeftMsgReadDigitalOnce)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        WeftMsgDigitalEvent ev;
        const WeftError err = weft_pins_snapshot(p[0], &ev);
        if (err != WEFT_ERROR_NONE) {
            wf_send_nack(seq, type, err);
            return;
        }
        weft_usb_link_send(WEFT_MSG_DIGITAL_EVENT, seq, &ev, sizeof(ev));
        return;
    }

    case WEFT_MSG_STREAM_START: {
        if (d->len != sizeof(WeftMsgStream)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        const uint8_t mask = p[0];
        if ((mask & WEFT_STREAM_ADC) && !weft_adc_stream_configured()) {
            wf_send_nack(seq, type, WEFT_ERROR_NOT_SUPPORTED);
            return;
        }
        if (mask & WEFT_STREAM_DIGITAL) {
            const bool was_streaming = (g_streams & WEFT_STREAM_DIGITAL) != 0;
            weft_pins_set_reporting(true);
            if (!was_streaming)
                weft_pins_emit_initial_snapshots();
        }
        if (mask & WEFT_STREAM_ADC) {
            const WeftError err = weft_adc_stream_start();
            if (err != WEFT_ERROR_NONE) {
                wf_send_nack(seq, type, err);
                return;
            }
        }
        g_streams |= mask;
        g_session = true;
        wf_send_ack(seq, type);
        return;
    }

    case WEFT_MSG_STREAM_STOP: {
        if (d->len != sizeof(WeftMsgStream)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_LENGTH);
            return;
        }
        const uint8_t mask = p[0];
        if (mask & WEFT_STREAM_DIGITAL)
            weft_pins_set_reporting(false);
        if (mask & WEFT_STREAM_ADC)
            weft_adc_stream_stop();
        g_streams &= ~mask;
        if (g_streams == 0)
            g_session = false;
        wf_send_ack(seq, type);
        return;
    }

    case WEFT_MSG_REBOOT_BOOTSEL:
        if (!wf_reset_magic_ok(d)) {
            wf_send_nack(seq, type, WEFT_ERROR_BAD_VALUE);
            return;
        }
        wf_reset_all();
        wf_send_ack(seq, type);
        weft_usb_link_flush();
        busy_wait_ms(
            50); /* let the ACK leave before the USB controller disappears */
        rom_reset_usb_boot_extra(-1, 0, false);
        return;

    default:
        wf_send_nack(seq, type, WEFT_ERROR_UNKNOWN_TYPE);
        return;
    }
}

static void
wf_pump_rx(void)
{
    uint8_t buf[256];
    uint32_t n;
    while ((n = weft_usb_link_read(buf, sizeof(buf))) > 0) {
        for (uint32_t i = 0; i < n; i++) {
            if (weft_decoder_push(&g_decoder, buf[i]))
                wf_dispatch(&g_decoder, time_us_64());
        }
    }
}

static void
wf_pump_events(void)
{
    if (g_streams & WEFT_STREAM_DIGITAL) {
        WeftMsgDigitalEvent ev;
        for (int i = 0; i < WEFT_MAX_EVENTS_PER_LOOP && weft_pins_pop_event(&ev); i++) {
            if (!weft_usb_link_send(
                    WEFT_MSG_DIGITAL_EVENT,
                    weft_usb_link_next_seq(),
                    &ev,
                    sizeof(ev)))
                break;
        }
        const uint32_t lost = weft_pins_take_overflow();
        if (lost > 0) {
            const WeftMsgEventOverflow ov = {.lost_count = lost};
            weft_usb_link_send(
                WEFT_MSG_EVENT_OVERFLOW,
                weft_usb_link_next_seq(),
                &ov,
                sizeof(ov));
        }
    } else {
        /* drop anything captured while not streaming */
        WeftMsgDigitalEvent ev;
        while (weft_pins_pop_event(&ev)) {
        }
        weft_pins_take_overflow();
    }

    if (g_streams & WEFT_STREAM_ADC) {
        WeftMsgAdcBlockHdr hdr;
        const uint16_t *samples;
        if (weft_adc_stream_take_block(&hdr, &samples)) {
            const size_t data_len = (size_t)hdr.sample_count * sizeof(uint16_t);
            memcpy(g_payload_scratch, &hdr, sizeof(hdr));
            memcpy(&g_payload_scratch[sizeof(hdr)], samples, data_len);
            weft_adc_stream_release_block();
            weft_usb_link_send(
                WEFT_MSG_ADC_BLOCK,
                weft_usb_link_next_seq(),
                g_payload_scratch,
                (uint16_t)(sizeof(hdr) + data_len));
        }
    }
}

static void
wf_update_led(bool connected)
{
#if defined(PICO_DEFAULT_LED_PIN)
    /* status LED, unless the host has claimed the LED pin as an output */
    if (g_pins[PICO_DEFAULT_LED_PIN].mode == WEFT_PIN_UNUSED) {
        gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
        gpio_put(PICO_DEFAULT_LED_PIN, connected);
    }
#else
    (void)connected;
#endif
}

int
main(void)
{
    bi_decl(bi_program_feature(
        "Weft protocol v" __XSTRING(WEFT_PROTO_VERSION_MAJOR)));

    weft_pins_init();
    weft_outputs_init();
    weft_adc_stream_init();
    weft_decoder_init(&g_decoder);
#if defined(PICO_DEFAULT_LED_PIN)
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif

    weft_usb_link_init();
    watchdog_enable(WEFT_WATCHDOG_TIMEOUT_MS, true);

    bool was_connected = false;
    while (true) {
        watchdog_update();
        weft_usb_link_task();

        const bool connected = weft_usb_link_connected();
        if (was_connected && !connected) {
            weft_usb_link_clear_tx();
            if (g_session) {
                /* the active host went away: return to a safe, quiet state */
                wf_reset_all();
            } else {
                /* some other program closed the port: just forget partial input
                 */
                weft_decoder_init(&g_decoder);
            }
        }
        if (connected != was_connected) {
            was_connected = connected;
            wf_update_led(connected);
        }
        if (!connected)
            continue;

        wf_pump_rx();
        wf_pump_events();
        weft_usb_link_flush();
    }
    return 0;
}
