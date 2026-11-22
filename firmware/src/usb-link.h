/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_USB_LINK_H
#define WEFT_USB_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "weft-protocol.h"

void weft_usb_link_init(void);

/** Run the USB device task; call as often as possible. */
void weft_usb_link_task(void);

/** True while the host has the port open (DTR asserted). */
bool weft_usb_link_connected(void);

/**
 * Encode and transmit one frame. Waits (while servicing USB) until the TX FIFO has room
 * for the whole frame, so frames are never split by a full FIFO. Once the host has not read
 * anything for a while, this gives up and returns false right away, until the host reads again.
 */
bool weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len);

/** Like weft_usb_link_send(), for unsolicited messages: SEQ is the rolling device counter. */
bool weft_usb_link_send_unsolicited(WeftMsgType type, const void *payload, uint16_t len);

/** Service USB for @p ms milliseconds, so pending data reaches the host. */
void weft_usb_link_drain(uint32_t ms);

/** Discard all unsent data. */
void weft_usb_link_clear_tx(void);

/** Read up to @p cap received bytes into @p buf and return how many were read. */
uint32_t weft_usb_link_read(uint8_t *buf, uint32_t cap);

/** Send a text log message to the host (printf-style, truncated to ~120 chars). */
void weft_usb_link_log(uint8_t level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#endif /* WEFT_USB_LINK_H */
