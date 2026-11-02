/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#ifndef WEFT_OUTPUTS_H
#define WEFT_OUTPUTS_H

#include <stdbool.h>
#include <stdint.h>

#include "pico/types.h"

#include "weft-protocol.h"

#define WEFT_PWM_DEFAULT_FREQ_HZ 1000

void weft_outputs_init(void);

/** Set up a pin as PWM output at the given frequency (0 = default). */
WeftError weft_outputs_configure_pwm(uint pin, uint32_t freq_hz);

/** Cancel pending pulses / scheduled actions on a pin and detach it from PWM. */
void weft_outputs_release_pin(uint pin);

WeftError weft_outputs_write_digital(uint pin, uint8_t level, uint64_t exec_at_us);
WeftError weft_outputs_write_pwm(uint pin, uint16_t duty, uint32_t freq_hz, uint64_t exec_at_us);
WeftError weft_outputs_pulse_digital(uint pin, uint8_t level, uint32_t duration_us, uint64_t exec_at_us);
WeftError weft_outputs_pulse_pwm(uint pin, uint16_t duty, uint32_t duration_us, uint64_t exec_at_us);

/** Cancel everything pending and drop all PWM configuration. */
void weft_outputs_reset_all(void);

#endif /* WEFT_OUTPUTS_H */
