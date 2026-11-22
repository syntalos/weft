/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "usb-link.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/time.h"
#include "tusb.h"

#include "weft-frame.h"

/* give up sending once the host has not read anything for this long */
#define WEFT_TX_STALL_TIMEOUT_US (500 * 1000)

_Static_assert(WEFT_MAX_FRAME <= CFG_TUD_CDC_TX_BUFSIZE, "the TX FIFO must hold a complete frame");

static uint8_t g_tx_frame[WEFT_MAX_FRAME];
static uint8_t g_dev_seq = 0;

/* when we started waiting for the host to make room in the TX FIFO, 0 if not waiting */
static uint64_t g_tx_wait_since_us = 0;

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
}

bool
weft_usb_link_connected(void)
{
    return tud_cdc_connected();
}

/* wait until the TX FIFO can take @len bytes; false if the host stopped reading */
static bool
wf_wait_tx_room(uint32_t len)
{
    while (tud_cdc_write_available() < len) {
        const uint32_t room = tud_cdc_write_available();
        tud_cdc_write_flush();
        tud_task();
        if (!tud_cdc_connected())
            return false;

        /* the stall clock keeps running across calls, so a host that does not read costs
         * the main loop WEFT_TX_STALL_TIMEOUT_US once, not for every frame */
        const uint64_t now = time_us_64();
        if (g_tx_wait_since_us == 0 || tud_cdc_write_available() > room)
            g_tx_wait_since_us = now;
        else if (now - g_tx_wait_since_us > WEFT_TX_STALL_TIMEOUT_US)
            return false;
    }
    g_tx_wait_since_us = 0;
    return true;
}

bool
weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len)
{
    if (!tud_cdc_connected())
        return false;
    const size_t total = weft_frame_encode(g_tx_frame, sizeof(g_tx_frame), type, seq, payload, len);
    if (total == 0 || !wf_wait_tx_room((uint32_t)total))
        return false;

    tud_cdc_write(g_tx_frame, (uint32_t)total);
    tud_cdc_write_flush();
    return true;
}

bool
weft_usb_link_send_unsolicited(WeftMsgType type, const void *payload, uint16_t len)
{
    /* only count frames that were sent, so the host sees no gaps */
    if (!weft_usb_link_send(type, g_dev_seq, payload, len))
        return false;
    g_dev_seq++;
    return true;
}

void
weft_usb_link_drain(uint32_t ms)
{
    const uint64_t until = time_us_64() + ms * 1000ull;
    while (time_us_64() < until) {
        tud_task();
        tud_cdc_write_flush();
    }
}

void
weft_usb_link_clear_tx(void)
{
    tud_cdc_write_clear();
    g_tx_wait_since_us = 0;
}

uint32_t
weft_usb_link_read(uint8_t *buf, uint32_t cap)
{
    if (!tud_cdc_available())
        return 0;
    return tud_cdc_read(buf, cap);
}

void
weft_usb_link_log(uint8_t level, const char *fmt, ...)
{
    uint8_t payload[sizeof(WeftMsgLogHdr) + 120];
    WeftMsgLogHdr *hdr = (WeftMsgLogHdr *)payload;
    hdr->level = level;

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf((char *)&payload[sizeof(*hdr)], sizeof(payload) - sizeof(*hdr), fmt, ap);
    va_end(ap);
    if (n < 0)
        return;
    /* vsnprintf returns the untruncated length, and the text is sent without its NUL */
    if ((size_t)n > sizeof(payload) - sizeof(*hdr) - 1)
        n = (int)(sizeof(payload) - sizeof(*hdr) - 1);

    weft_usb_link_send_unsolicited(WEFT_MSG_LOG, payload, (uint16_t)(sizeof(*hdr) + n));
}
