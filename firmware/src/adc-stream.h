/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#ifndef WEFT_ADC_STREAM_H
#define WEFT_ADC_STREAM_H

#include <stdbool.h>
#include <stdint.h>

#include "weft-protocol.h"

void weft_adc_stream_init(void);

/** Mask of ADC channels that are connected to external pins. */
uint16_t weft_adc_ext_channel_mask(void);

/**
 * Configure the continuous acquisition: channel set, per-channel period and block size.
 * Rejected while running. block_samples == 0 selects a block of about 10 ms of data.
 */
WeftError weft_adc_stream_configure(uint16_t channel_mask, uint32_t period_ns, uint16_t block_samples);

bool weft_adc_stream_configured(void);
bool weft_adc_stream_running(void);

WeftError weft_adc_stream_start(void);
void weft_adc_stream_stop(void);

/**
 * Get the oldest completed block. Returns false if none is ready. After transmitting,
 * call weft_adc_stream_release_block() to hand the buffer back to the acquisition.
 */
bool weft_adc_stream_take_block(WeftMsgAdcBlockHdr *hdr, const uint16_t **samples);
void weft_adc_stream_release_block(void);

/**
 * Convert @p channel once and store the value and its device time in @p value and @p t_us.
 * While streaming, return the most recent streamed value instead, or WEFT_ERROR_BUSY if
 * @p channel is not streamed or no block was taken yet.
 */
WeftError weft_adc_read_once(uint8_t channel, uint16_t *value, uint64_t *t_us);

/** Stop acquisition and forget the configuration. */
void weft_adc_stream_reset(void);

#endif /* WEFT_ADC_STREAM_H */
