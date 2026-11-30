/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_ADC_STREAM_H
#define WEFT_ADC_STREAM_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/adc.h"
#include "pico/types.h"

#include "weft-protocol.h"

/**
 * Samples per second over all streamed channels that USB full speed carries without loss
 * (a Pico 2 streamed up to 357 kS/s losslessly). The ADC itself does 500 kS/s.
 * Assumes the default block size. Every block carries a header, so streams with very small
 * blocks can lose blocks close to this rate.
 */
#define WEFT_ADC_STREAM_USB_MAX_RATE 350000u

void weft_adc_stream_init(void);

/** True if GPIO @p pin is wired to an ADC channel (all but the temperature sensor are). */
static inline bool weft_adc_stream_pin_has_channel(uint pin)
{
    return pin >= ADC_BASE_PIN && pin < ADC_BASE_PIN + ADC_TEMPERATURE_CHANNEL_NUM;
}

/** Mask of the ADC channels on host-configurable pins, the others are internal (temperature sensor, VSYS). */
uint16_t weft_adc_stream_ext_channel_mask(void);

/** Highest ADC stream rate in samples per second over all channels, as reported in IDENT. */
uint32_t weft_adc_stream_max_rate(void);

/**
 * Configure the continuous acquisition and switch the channels' pins to analog input.
 * Fails with WEFT_ERROR_BUSY while running. See WeftMsgSetAdc for how @p block_samples is used.
 * On success, @p config holds the timing for the ADC_CONFIG reply.
 */
WeftError weft_adc_stream_configure(
    uint16_t channel_mask,
    uint32_t period_ns,
    uint16_t block_samples,
    WeftMsgAdcConfig *config);

/**
 * Start the configured acquisition. Fails with WEFT_ERROR_NOT_SUPPORTED if nothing is configured,
 * with WEFT_ERROR_PIN_NOT_ADC if one of the configured pins is no longer an analog input, and
 * with WEFT_ERROR_NO_ALARM_SLOT if timer mode gets no alarm.
 */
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
WeftError weft_adc_stream_read_once(uint8_t channel, uint16_t *value, uint64_t *t_us);

/** Stop acquisition and forget the configuration. */
void weft_adc_stream_reset(void);

#endif /* WEFT_ADC_STREAM_H */
