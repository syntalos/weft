/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_OUTPUTS_H
#define WEFT_OUTPUTS_H

#include <stdbool.h>
#include <stdint.h>

#include "pico/types.h"

#include "weft-protocol.h"

void weft_outputs_init(void);

/** PWM frequencies the board can generate, as reported in IDENT. */
uint32_t weft_outputs_pwm_min_freq_hz(void);
uint32_t weft_outputs_pwm_max_freq_hz(void);

/** Fill @p config with the PWM_CONFIG reply for a slice running at @p freq_hz (0 = default). */
void weft_outputs_pwm_config(uint32_t freq_hz, WeftMsgPwmConfig *config);

/** Check whether @p pin can become a PWM output at @p freq_hz (0 = default). */
WeftError weft_outputs_check_pwm(uint pin, uint32_t freq_hz);

/** Set up @p pin as PWM output at 0 % duty. weft_outputs_check_pwm() must have passed. */
void weft_outputs_configure_pwm(uint pin, uint32_t freq_hz);

/**
 * Cancel pulses and scheduled actions of @p pin, and stop its PWM slice if no other PWM pin uses it.
 * Call it while @p pin still has its old mode, as the PWM cleanup checks weft_pins_get_mode().
 */
void weft_outputs_release_pin(uint pin);

WeftError weft_outputs_write_digital(uint pin, uint8_t level, uint64_t exec_at_us);
WeftError weft_outputs_write_pwm(uint pin, uint16_t duty, uint32_t freq_hz, uint64_t exec_at_us);
WeftError weft_outputs_pulse_digital(uint pin, uint8_t level, uint32_t duration_us, uint64_t exec_at_us);
WeftError weft_outputs_pulse_pwm(uint pin, uint16_t duty, uint32_t duration_us, uint64_t exec_at_us);

#endif /* WEFT_OUTPUTS_H */
