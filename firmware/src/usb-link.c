/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "usb-link.h"

#include "pico/time.h"
#include "tusb.h"

#include "weft-frame.h"

/* replies are tiny, the queue holds more than 100 encoded PONGs */
#define WEFT_REPLY_QUEUE_SIZE 4096
#define WEFT_REPLY_MAX_FRAME WEFT_ENCODED_MAX(sizeof(WeftMsgIdentReply))

static_assert(
    (WEFT_REPLY_QUEUE_SIZE & (WEFT_REPLY_QUEUE_SIZE - 1)) == 0,
    "the reply queue size must be a power of two");
static_assert(
    sizeof(WeftMsgAck) <= sizeof(WeftMsgIdentReply) && sizeof(WeftMsgNack) <= sizeof(WeftMsgIdentReply)
        && sizeof(WeftMsgPong) <= sizeof(WeftMsgIdentReply) && sizeof(WeftMsgAdcOnce) <= sizeof(WeftMsgIdentReply)
        && sizeof(WeftMsgDigitalOnce) <= sizeof(WeftMsgIdentReply)
        && sizeof(WeftMsgAdcConfig) <= sizeof(WeftMsgIdentReply)
        && sizeof(WeftMsgPwmConfig) <= sizeof(WeftMsgIdentReply),
    "IDENT_REPLY must be the largest reply");
static_assert(WEFT_MAX_FRAME <= CFG_TUD_CDC_TX_BUFSIZE, "the TX FIFO must hold a complete frame");

static uint8_t g_tx_frame[WEFT_MAX_FRAME];
static uint8_t g_dev_seq;

/* encoded replies not yet in the TX FIFO, g_replies_head and g_replies_tail are free-running byte counters */
static uint8_t g_replies[WEFT_REPLY_QUEUE_SIZE];
static uint32_t g_replies_head;
static uint32_t g_replies_tail;

static uint32_t
wf_replies_queued(void)
{
    return g_replies_head - g_replies_tail;
}

/* move as many queued reply bytes into the TX FIFO as fit */
static void
wf_pump_replies(void)
{
    bool wrote = false;
    while (wf_replies_queued() > 0) {
        const uint32_t pos = g_replies_tail % WEFT_REPLY_QUEUE_SIZE;
        uint32_t n = WEFT_REPLY_QUEUE_SIZE - pos;
        if (n > wf_replies_queued())
            n = wf_replies_queued();
        n = tud_cdc_write(&g_replies[pos], n);
        if (n == 0)
            break;
        g_replies_tail += n;
        wrote = true;
    }
    if (wrote)
        tud_cdc_write_flush();
}

void
weft_usb_link_init(void)
{
    tusb_rhport_init_t rh_init = {
        .role = TUSB_ROLE_DEVICE,
        .speed = TUSB_SPEED_FULL,
    };
    tusb_init(0, &rh_init);
}

void
weft_usb_link_task(void)
{
    tud_task();
    wf_pump_replies();
}

bool
weft_usb_link_connected(void)
{
    return tud_cdc_connected();
}

bool
weft_usb_link_reply_room(void)
{
    return WEFT_REPLY_QUEUE_SIZE - wf_replies_queued() >= WEFT_REPLY_MAX_FRAME;
}

bool
weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len)
{
    if (!tud_cdc_connected())
        return false;
    const size_t total = weft_frame_encode(g_tx_frame, WEFT_REPLY_MAX_FRAME, type, seq, payload, len);
    if (total == 0 || total > WEFT_REPLY_QUEUE_SIZE - wf_replies_queued())
        return false;

    for (size_t i = 0; i < total; i++)
        g_replies[(g_replies_head + i) % WEFT_REPLY_QUEUE_SIZE] = g_tx_frame[i];
    g_replies_head += total;
    wf_pump_replies();
    return true;
}

bool
weft_usb_link_send_unsolicited(WeftMsgType type, const void *payload, uint16_t len)
{
    if (!tud_cdc_connected())
        return false;
    /* a queued reply may already be partly in the TX FIFO, and frames must not interleave */
    if (wf_replies_queued() > 0 || tud_cdc_write_available() < (uint32_t)WEFT_ENCODED_MAX(len))
        return false;

    const size_t total = weft_frame_encode(g_tx_frame, sizeof(g_tx_frame), type, g_dev_seq, payload, len);
    if (total == 0)
        return false;
    tud_cdc_write(g_tx_frame, (uint32_t)total);
    tud_cdc_write_flush();
    /* g_dev_seq only advances for sent frames, so a SEQ gap on the host means a lost message */
    g_dev_seq++;
    return true;
}

bool
weft_usb_link_flush(uint32_t timeout_ms)
{
    const uint64_t until = time_us_64() + timeout_ms * 1000ull;
    while (wf_replies_queued() > 0 || tud_cdc_write_available() < CFG_TUD_CDC_TX_BUFSIZE) {
        if (!tud_cdc_connected() || time_us_64() >= until)
            return false;
        weft_usb_link_task();
    }

    /* the last transfer may still be in the endpoint buffer, give the host 20ms to fetch it */
    const uint64_t settle = time_us_64() + 20000;
    while (time_us_64() < settle)
        tud_task();
    return true;
}

void
weft_usb_link_discard(void)
{
    g_replies_head = g_replies_tail = 0;
    tud_cdc_write_clear();
    tud_cdc_read_flush();
}

uint32_t
weft_usb_link_read(uint8_t *buf, uint32_t cap)
{
    return tud_cdc_read(buf, cap);
}
