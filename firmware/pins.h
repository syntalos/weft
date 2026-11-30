/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_PINS_H
#define WEFT_PINS_H

#include <stdbool.h>
#include <stdint.h>

#include "pico/types.h"

#include "weft-protocol.h"

void weft_pins_init(void);

/** Bitmask of pins that may not be configured by the host. */
uint64_t weft_pins_reserved_mask(void);

/** True if the pin exists and is not reserved. */
bool weft_pins_valid(uint pin);

/** The mode of a pin, WEFT_PIN_UNUSED for invalid pins. */
WeftPinMode weft_pins_get_mode(uint pin);

/**
 * Configure a pin, releasing its previous configuration. The @p flags and @p param have the same
 * meaning as in WeftMsgSetPinMode. On error, the pin is left unchanged.
 */
WeftError weft_pins_set_mode(uint pin, WeftPinMode mode, WeftPinFlags flags, uint32_t param);

/** Return all pins to WEFT_PIN_UNUSED (input with the default pull-down) and disable reporting. */
void weft_pins_reset_all(void);

/**
 * Enable or disable queueing of digital edge events. Inputs keep tracking their level
 * either way. Disabling discards all queued events and the overflow count.
 */
void weft_pins_set_reporting(bool enabled);

/** Queue a level snapshot for every input with WEFT_PINF_REPORT_INITIAL. Reporting must be enabled. */
void weft_pins_emit_initial_snapshots(void);

/** Resume inputs that were paused for having too many edges, once their pause is over. */
void weft_pins_resume_paused(void);

/** Get the oldest queued event without removing it, returns false if the queue is empty. */
bool weft_pins_peek_event(WeftMsgDigitalEvent *ev);

/** Remove the oldest queued event, after weft_pins_peek_event() returned it. */
void weft_pins_consume_event(void);

/** Return and reset the number of events lost because the queue was full. */
uint32_t weft_pins_take_overflow(void);

/** Read the current level of a digital input or output, and the device time of the read. */
WeftError weft_pins_read_digital(uint pin, uint8_t *level, uint64_t *t_us);

#endif /* WEFT_PINS_H */
