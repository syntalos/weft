/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef WEFT_TUSB_CONFIG_H
#define WEFT_TUSB_CONFIG_H

/* CFG_TUSB_MCU and CFG_TUSB_OS are provided by the Pico SDK's tinyusb_device target. */

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)

#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC 1

/*
 * The TX FIFO holds several complete frames (ADC blocks are up to ~1 KiB).
 * With a 1 KiB endpoint buffer, one flush hands up to 1 KiB to the USB IRQ, which splits it into
 * packets. With 64 bytes, every packet would need a main loop pass (~250 KiB/s at most).
 * OUT transfers use the same buffer size and only end early on a short packet, so a host write
 * that ends on a full 64-byte packet is not seen until the host writes again, unless it fills
 * the 1 KiB. libweft avoids such writes by appending a flush byte.
 */
#define CFG_TUD_CDC_RX_BUFSIZE 2048
#define CFG_TUD_CDC_TX_BUFSIZE 4096
#define CFG_TUD_CDC_EP_BUFSIZE 1024

#endif /* WEFT_TUSB_CONFIG_H */
