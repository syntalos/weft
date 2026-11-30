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

/** Run the USB device task and move queued replies into the TX FIFO. Call it as often as possible. */
void weft_usb_link_task(void);

/** True while the host has the port open (DTR asserted). */
bool weft_usb_link_connected(void);

/** True if the reply queue can take another reply of any size. */
bool weft_usb_link_can_reply(void);

/**
 * Queue a reply and move as much of the queue into the TX FIFO as fits, without waiting.
 * Queued replies go out before any unsolicited message.
 * @p len must not exceed sizeof(WeftMsgIdentReply). Returns false if the host is disconnected
 * or the queue is full. Check weft_usb_link_can_reply() before taking a request.
 */
bool weft_usb_link_send(WeftMsgType type, uint8_t seq, const void *payload, uint16_t len);

/**
 * Send an unsolicited message with the rolling device counter as SEQ, without waiting.
 * Returns false if the host is disconnected, while replies are queued or if the TX FIFO has no
 * room for the whole frame. The caller keeps the message and retries later.
 */
bool weft_usb_link_send_unsolicited(WeftMsgType type, const void *payload, uint16_t len);

/**
 * Service USB until the reply queue and the TX FIFO are empty, for at most @p timeout_ms.
 * On success, we keep servicing USB for another 20ms, so the host can fetch the last transfer.
 * Returns false on timeout or if the host disconnected.
 */
bool weft_usb_link_flush(uint32_t timeout_ms);

/** Discard all unsent and unread data, including queued replies. */
void weft_usb_link_discard(void);

/** Read up to @p cap received bytes into @p buf and return how many were read. */
uint32_t weft_usb_link_read(uint8_t *buf, uint32_t cap);

#endif /* WEFT_USB_LINK_H */
