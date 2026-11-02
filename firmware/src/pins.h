/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#ifndef WEFT_PINS_H
#define WEFT_PINS_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/platform_defs.h"
#include "pico/types.h"

#include "weft-protocol.h"

typedef struct {
    WeftPinMode mode;
    WeftPinFlags flags;
    uint8_t last_level;
    uint32_t param; /* debounce µs (inputs) or PWM frequency (PWM) */
    uint64_t last_edge_us;
} WeftPinState;

extern WeftPinState g_pins[NUM_BANK0_GPIOS];

void weft_pins_init(void);

/** Bitmask of pins that may not be configured by the host. */
uint64_t weft_pins_reserved_mask(void);

/** True if the pin exists and is not reserved. */
bool weft_pins_valid(uint pin);

/** True if the given mode is a digital input mode. */
bool weft_pins_mode_is_input(WeftPinMode mode);

/** Configure a pin; releases any previous configuration first. */
WeftError weft_pins_set_mode(uint pin, WeftPinMode mode, WeftPinFlags flags, uint32_t param);

/** Return all pins to their unused (hi-Z) state. */
void weft_pins_reset_all(void);

/** Enable/disable transmission of digital edge events (the ISR keeps tracking levels). */
void weft_pins_set_reporting(bool enabled);

/** Queue a level snapshot for every input with WEFT_PINF_REPORT_INITIAL. Reporting must be enabled. */
void weft_pins_emit_initial_snapshots(void);

/** Pop the oldest captured edge event; false if none is pending. */
bool weft_pins_pop_event(WeftMsgDigitalEvent *ev);

/** Return and reset the number of events lost due to ring overflow. */
uint32_t weft_pins_take_overflow(void);

/** Fill a snapshot event with the current level of an input/output pin. */
WeftError weft_pins_snapshot(uint pin, WeftMsgDigitalEvent *ev);

#endif /* WEFT_PINS_H */
