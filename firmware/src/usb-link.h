/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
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
 * Encode and transmit one frame. Blocks (while servicing USB) until the frame has
 * been handed to the TX FIFO, or gives up if the host stops reading for too long.
 * The TX FIFO is flushed towards the host afterwards.
 */
bool weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len);

/** Push any pending TX FIFO contents to the host. */
void weft_usb_link_flush(void);

/** Discard all unsent data. */
void weft_usb_link_clear_tx(void);

/** Read up to @p cap received bytes into @p buf and return how many were read. */
uint32_t weft_usb_link_read(uint8_t *buf, uint32_t cap);

/** Next sequence number for unsolicited device -> host messages. */
uint8_t weft_usb_link_next_seq(void);

/** Send a text log message to the host (printf-style, truncated to ~120 chars). */
void weft_usb_link_log(uint8_t level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#endif /* WEFT_USB_LINK_H */
