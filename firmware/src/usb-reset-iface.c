/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 * Copyright (C) 2021 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Vendor "reset" interface compatible with picotool (same as the Pico SDK's
 * stdio_usb reset interface), so `picotool load -f` / `picotool reboot -f` can
 * put the board into BOOTSEL mode without touching the button. Based on the
 * Pico SDK's pico_usb_reset/usb_reset.c.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "device/usbd_pvt.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/usb_reset_interface.h"
#include "tusb.h"

static uint8_t g_itf_num;

static void
wf_resetd_init(void)
{
}

static bool
wf_resetd_deinit(void)
{
    return true;
}

static void
wf_resetd_reset(uint8_t rhport)
{
    (void)rhport;
    g_itf_num = 0;
}

static uint16_t
wf_resetd_open(uint8_t rhport, tusb_desc_interface_t const *itf_desc, uint16_t max_len)
{
    (void)rhport;
    TU_VERIFY(
        TUSB_CLASS_VENDOR_SPECIFIC == itf_desc->bInterfaceClass
            && RESET_INTERFACE_SUBCLASS == itf_desc->bInterfaceSubClass
            && RESET_INTERFACE_PROTOCOL == itf_desc->bInterfaceProtocol,
        0);
    const uint16_t drv_len = sizeof(tusb_desc_interface_t);
    TU_VERIFY(max_len >= drv_len, 0);
    g_itf_num = itf_desc->bInterfaceNumber;
    return drv_len;
}

static bool
wf_resetd_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    (void)rhport;
    if (stage != CONTROL_STAGE_SETUP)
        return true;
    if (request->wIndex != g_itf_num)
        return false;

    if (request->bRequest == RESET_REQUEST_BOOTSEL) {
        /* wValue (as sent by picotool): bits 0-1 are the bootrom's interface disable mask,
         * bit 8 says an activity LED is given, bits 9-15 are its GPIO and bit 7 is set if
         * it is active-low */
        int gpio = -1;
        bool active_low = false;
        if (request->wValue & (1u << 8)) {
            gpio = request->wValue >> 9u;
            active_low = (request->wValue & (1u << 7)) != 0;
        }
        rom_reset_usb_boot_extra(gpio, request->wValue & 0x3u, active_low);
    }
    if (request->bRequest == RESET_REQUEST_FLASH) {
        watchdog_reboot(0, 0, 100);
        return true;
    }
    return false;
}

static bool
wf_resetd_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
    (void)rhport;
    (void)ep_addr;
    (void)result;
    (void)xferred_bytes;
    return true;
}

static const usbd_class_driver_t g_resetd_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "RESET",
#endif
    .init = wf_resetd_init,
    .deinit = wf_resetd_deinit,
    .reset = wf_resetd_reset,
    .open = wf_resetd_open,
    .control_xfer_cb = wf_resetd_control_xfer_cb,
    .xfer_cb = wf_resetd_xfer_cb,
    .sof = NULL,
};

const usbd_class_driver_t *
usbd_app_driver_get_cb(uint8_t *driver_count)
{
    *driver_count = 1;
    return &g_resetd_driver;
}
