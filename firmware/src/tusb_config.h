/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#ifndef WEFT_TUSB_CONFIG_H
#define WEFT_TUSB_CONFIG_H

/* CFG_TUSB_MCU and CFG_TUSB_OS are provided by the Pico SDK's tinyusb_device target. */

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)

#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC    1
#define CFG_TUD_MSC    0
#define CFG_TUD_HID    0
#define CFG_TUD_MIDI   0
#define CFG_TUD_VENDOR 0

/*
 * Large TX FIFO so that a full ADC block (up to ~1 KiB) never stalls the main loop
 * waiting for the host; the endpoint buffer stays at the full-speed bulk packet size.
 */
#define CFG_TUD_CDC_RX_BUFSIZE 1024
#define CFG_TUD_CDC_TX_BUFSIZE 4096
#define CFG_TUD_CDC_EP_BUFSIZE 64

#endif /* WEFT_TUSB_CONFIG_H */
