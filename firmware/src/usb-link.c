/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#include "usb-link.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/time.h"
#include "tusb.h"

#include "weft-frame.h"

/* give up on a frame if the host has not drained the FIFO for this long */
#define WEFT_TX_STALL_TIMEOUT_US (500 * 1000)

static uint8_t g_tx_frame[WEFT_MAX_FRAME];
static uint8_t g_dev_seq = 0;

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

bool
weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len)
{
    const size_t total = weft_frame_encode(
        g_tx_frame,
        sizeof(g_tx_frame),
        type,
        seq,
        payload,
        len);
    if (total == 0)
        return false;
    if (!tud_cdc_connected())
        return false;

    size_t off = 0;
    uint64_t last_progress = time_us_64();
    while (off < total) {
        const uint32_t written =
            tud_cdc_write(&g_tx_frame[off], (uint32_t)(total - off));
        off += written;
        if (off >= total)
            break;

        /* FIFO is full: push data out and give the USB stack time to move it */
        tud_cdc_write_flush();
        tud_task();
        if (!tud_cdc_connected()) {
            tud_cdc_write_clear();
            return false;
        }

        const uint64_t now = time_us_64();
        if (written > 0)
            last_progress = now;
        else if (now - last_progress > WEFT_TX_STALL_TIMEOUT_US) {
            /* host is not reading; drop the partial frame so we don't hang
             * forever */
            tud_cdc_write_clear();
            return false;
        }
    }

    tud_cdc_write_flush();
    return true;
}

void
weft_usb_link_flush(void)
{
    tud_cdc_write_flush();
}

void
weft_usb_link_clear_tx(void)
{
    tud_cdc_write_clear();
}

uint32_t
weft_usb_link_read(uint8_t *buf, uint32_t cap)
{
    if (!tud_cdc_available())
        return 0;
    return tud_cdc_read(buf, cap);
}

uint8_t
weft_usb_link_next_seq(void)
{
    return g_dev_seq++;
}

void
weft_usb_link_log(uint8_t level, const char *fmt, ...)
{
    uint8_t payload[sizeof(WeftMsgLogHdr) + 120];
    WeftMsgLogHdr *hdr = (WeftMsgLogHdr *)payload;
    hdr->level = level;

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(
        (char *)&payload[sizeof(*hdr)],
        sizeof(payload) - sizeof(*hdr),
        fmt,
        ap);
    va_end(ap);
    if (n < 0)
        return;
    if ((size_t)n > sizeof(payload) - sizeof(*hdr))
        n = (int)(sizeof(payload) - sizeof(*hdr));

    weft_usb_link_send(
        WEFT_MSG_LOG,
        weft_usb_link_next_seq(),
        payload,
        (uint16_t)(sizeof(*hdr) + n));
}
