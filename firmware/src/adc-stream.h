/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_ADC_STREAM_H
#define WEFT_ADC_STREAM_H

#include <stdbool.h>
#include <stdint.h>

#include "pico/types.h"

#include "weft-protocol.h"

void weft_adc_stream_init(void);

/** Mask of the ADC channels on host-configurable pins, the others are internal (temperature sensor, VSYS). */
uint16_t weft_adc_ext_channel_mask(void);

/**
 * Configure the continuous acquisition: channel set, per-channel period and block size.
 * Rejected while running. block_samples == 0 selects a block of about 10 ms of data.
 * The pins of the channels are not touched, see weft_pins_claim_adc().
 */
WeftError weft_adc_stream_configure(uint16_t channel_mask, uint32_t period_ns, uint16_t block_samples);

bool weft_adc_stream_configured(void);

WeftError weft_adc_stream_start(void);
void weft_adc_stream_stop(void);

/** True while the running acquisition samples GPIO @p pin. */
bool weft_adc_stream_uses_pin(uint pin);

/**
 * Copy the next completed block as ADC_BLOCK payload (header and samples) into @p payload,
 * which must hold WEFT_MAX_PAYLOAD bytes.
 * @return the payload length, or 0 if no block is ready.
 */
uint16_t weft_adc_stream_take_block(uint8_t *payload);

/**
 * Convert @p channel once and store the value and its device time in @p value and @p t_us.
 * While streaming, return the most recent streamed value instead, or WEFT_ERROR_BUSY if
 * @p channel is not streamed or no block was taken yet.
 */
WeftError weft_adc_read_once(uint8_t channel, uint16_t *value, uint64_t *t_us);

/** Stop acquisition and forget the configuration. */
void weft_adc_stream_reset(void);

#endif /* WEFT_ADC_STREAM_H */
