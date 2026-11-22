/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 * Copyright (c) 2020 Raspberry Pi (Trading) Ltd.
 * Copyright (c) 2019 Damien P. George
 *
 * SPDX-License-Identifier: MIT
 *
 * USB descriptors for the Weft CDC-ACM device (CDC interface pair plus the
 * picotool-compatible reset interface). Based on the Pico SDK's
 * pico_stdio_usb/stdio_usb_descriptors.c, which in turn is based on a file
 * from the MicroPython project.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include <string.h>

#include "pico/unique_id.h"
#include "pico/usb_reset_interface.h"
#include "tusb.h"

#include "weft-protocol.h"

#define WEFT_USBD_MANUFACTURER "Syntalos"

#define WEFT_RPI_RESET_DESC_LEN 9
#define WEFT_USBD_DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + WEFT_RPI_RESET_DESC_LEN)
#define WEFT_USBD_MAX_POWER_MA 250

#define WEFT_USBD_ITF_CDC 0 /* needs 2 interfaces */
#define WEFT_USBD_ITF_RPI_RESET 2
#define WEFT_USBD_ITF_MAX 3

#define WEFT_USBD_CDC_EP_CMD 0x81
#define WEFT_USBD_CDC_EP_OUT 0x02
#define WEFT_USBD_CDC_EP_IN 0x82
#define WEFT_USBD_CDC_CMD_MAX_SIZE 8
#define WEFT_USBD_CDC_IN_OUT_MAX_SIZE 64

enum {
    WEFT_USBD_STR_0 = 0,
    WEFT_USBD_STR_MANUF,
    WEFT_USBD_STR_PRODUCT,
    WEFT_USBD_STR_SERIAL,
    WEFT_USBD_STR_CDC,
    WEFT_USBD_STR_RPI_RESET,
    WEFT_USBD_STR_COUNT
};

/* picotool-compatible vendor reset interface (see usb-reset-iface.c) */
#define WEFT_RPI_RESET_DESCRIPTOR(_itfnum, _stridx)                                                                    \
    9, TUSB_DESC_INTERFACE, _itfnum, 0, 0, TUSB_CLASS_VENDOR_SPECIFIC, RESET_INTERFACE_SUBCLASS,                       \
        RESET_INTERFACE_PROTOCOL, _stridx,

static const tusb_desc_device_t usbd_desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = WEFT_USB_VID,
    .idProduct = WEFT_USB_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = WEFT_USBD_STR_MANUF,
    .iProduct = WEFT_USBD_STR_PRODUCT,
    .iSerialNumber = WEFT_USBD_STR_SERIAL,
    .bNumConfigurations = 1,
};

static const uint8_t usbd_desc_cfg[WEFT_USBD_DESC_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, WEFT_USBD_ITF_MAX, WEFT_USBD_STR_0, WEFT_USBD_DESC_LEN, 0, WEFT_USBD_MAX_POWER_MA),
    TUD_CDC_DESCRIPTOR(
        WEFT_USBD_ITF_CDC,
        WEFT_USBD_STR_CDC,
        WEFT_USBD_CDC_EP_CMD,
        WEFT_USBD_CDC_CMD_MAX_SIZE,
        WEFT_USBD_CDC_EP_OUT,
        WEFT_USBD_CDC_EP_IN,
        WEFT_USBD_CDC_IN_OUT_MAX_SIZE),
    WEFT_RPI_RESET_DESCRIPTOR(WEFT_USBD_ITF_RPI_RESET, WEFT_USBD_STR_RPI_RESET)};

static char usbd_serial_str[PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1];

static const char *const usbd_desc_str[] = {
    [WEFT_USBD_STR_MANUF] = WEFT_USBD_MANUFACTURER,
    [WEFT_USBD_STR_PRODUCT] = WEFT_USB_PRODUCT,
    [WEFT_USBD_STR_SERIAL] = usbd_serial_str,
    [WEFT_USBD_STR_CDC] = "Weft Protocol",
    [WEFT_USBD_STR_RPI_RESET] = "Reset",
};

const uint8_t *
tud_descriptor_device_cb(void)
{
    return (const uint8_t *)&usbd_desc_device;
}

const uint8_t *
tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return usbd_desc_cfg;
}

const uint16_t *
tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
#define WEFT_DESC_STR_MAX 32
    static uint16_t desc_str[WEFT_DESC_STR_MAX];

    /* Assign the SN using the unique flash id */
    if (!usbd_serial_str[0])
        pico_get_unique_board_id_string(usbd_serial_str, sizeof(usbd_serial_str));

    uint8_t len;
    if (index == WEFT_USBD_STR_0) {
        desc_str[1] = 0x0409; /* supported language is English */
        len = 1;
    } else {
        if (index >= WEFT_USBD_STR_COUNT)
            return NULL;
        const char *str = usbd_desc_str[index];
        for (len = 0; len < WEFT_DESC_STR_MAX - 1 && str[len]; ++len)
            desc_str[1 + len] = str[len];
    }

    /* first byte is length (including header), second byte is string type */
    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return desc_str;
}
