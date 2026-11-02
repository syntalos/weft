/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#include "pins.h"

#include <string.h>

#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/platform.h"

#include "outputs.h"

/* Edge event ring: written by the GPIO ISR, read by the main loop (both on core
 * 0). */
#define WEFT_EDGE_RING_SIZE 512u /* power of two */
#define WEFT_EDGE_RING_MASK (WEFT_EDGE_RING_SIZE - 1)

typedef struct {
    uint64_t t_us;
    uint8_t pin;
    uint8_t level;
    uint8_t flags;
} WeftEdgeEvent;

static WeftEdgeEvent g_ring[WEFT_EDGE_RING_SIZE];
static volatile uint32_t g_ring_head = 0; /* written by producer */
static volatile uint32_t g_ring_tail = 0; /* written by consumer */
static volatile uint32_t g_overflow = 0;
static volatile bool g_reporting = false;

WeftPinState g_pins[NUM_BANK0_GPIOS];

/* GPIO IRQ priority: above the USB controller's (default 0x80) so USB bursts
 * don't delay edge stamps */
#define WEFT_GPIO_IRQ_PRIORITY 0x40

static const uint64_t g_reserved_mask =
#if defined(CYW43_WL_GPIO_LED_PIN)
    /* Pico W / Pico 2 W: GPIO 23, 24, 25 and 29 belong to the wireless chip */
    (1ull << 23) | (1ull << 24) | (1ull << 25) | (1ull << 29) |
#else
#if defined(PICO_SMPS_MODE_PIN)
    (1ull << PICO_SMPS_MODE_PIN) |
#endif
#if defined(PICO_VBUS_PIN)
    (1ull << PICO_VBUS_PIN) |
#endif
#if defined(PICO_VSYS_PIN)
    (1ull << PICO_VSYS_PIN) |
#endif
#endif
    0ull;

static inline bool
wf_ring_push(uint8_t pin, uint8_t level, WeftEventFlags flags, uint64_t t_us)
{
    const uint32_t head = g_ring_head;
    const uint32_t next = (head + 1) & WEFT_EDGE_RING_MASK;
    if (next == g_ring_tail) {
        g_overflow++;
        return false;
    }
    WeftEdgeEvent *e = &g_ring[head];
    e->t_us = t_us;
    e->pin = pin;
    e->level = level;
    e->flags = flags;
    __dmb();
    g_ring_head = next;
    return true;
}

static void
__not_in_flash_func(wf_gpio_irq_handler)(uint gpio, uint32_t events)
{
    (void)events;
    const uint64_t now = time_us_64();
    if (gpio >= NUM_BANK0_GPIOS)
        return;

    WeftPinState *p = &g_pins[gpio];
    if (!weft_pins_mode_is_input(p->mode))
        return;

    /* debounce: ignore anything inside the dead time after the last accepted
     * edge */
    if (p->param != 0 && (now - p->last_edge_us) < p->param)
        return;

    /* use the actual level rather than the event mask: a fast glitch may report
     * both edges */
    const uint8_t level = gpio_get(gpio) ? 1 : 0;
    if (level == p->last_level)
        return;

    p->last_level = level;
    p->last_edge_us = now;

    if (!g_reporting)
        return;
    if ((level && (p->flags & WEFT_PINF_REPORT_RISING))
        || (!level && (p->flags & WEFT_PINF_REPORT_FALLING)))
        wf_ring_push((uint8_t)gpio, level, 0, now);
}

void
weft_pins_init(void)
{
    memset(g_pins, 0, sizeof(g_pins));
    g_ring_head = g_ring_tail = 0;
    g_overflow = 0;
    g_reporting = false;

    gpio_set_irq_callback(wf_gpio_irq_handler);
    irq_set_priority(IO_IRQ_BANK0, WEFT_GPIO_IRQ_PRIORITY);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

uint64_t
weft_pins_reserved_mask(void)
{
    return g_reserved_mask;
}

bool
weft_pins_valid(uint pin)
{
    if (pin >= NUM_BANK0_GPIOS)
        return false;
    return (g_reserved_mask & (1ull << pin)) == 0;
}

bool
weft_pins_mode_is_input(WeftPinMode mode)
{
    return mode == WEFT_PIN_DIN || mode == WEFT_PIN_DIN_PULLUP
           || mode == WEFT_PIN_DIN_PULLDOWN;
}

static void
wf_pin_release(uint pin)
{
    WeftPinState *p = &g_pins[pin];
    gpio_set_irq_enabled(pin, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    weft_outputs_release_pin(pin);
    if (p->mode != WEFT_PIN_UNUSED) {
        gpio_init(pin);
        gpio_disable_pulls(pin);
    }
    p->mode = WEFT_PIN_UNUSED;
    p->flags = 0;
    p->param = 0;
}

WeftError
weft_pins_set_mode(uint pin, WeftPinMode mode, WeftPinFlags flags, uint32_t param)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (mode > WEFT_PIN_MODE_LAST)
        return WEFT_ERROR_BAD_MODE;

#if defined(PICO_DEFAULT_LED_PIN)
    /* the on-board LED may only be driven, never read */
    if (pin == PICO_DEFAULT_LED_PIN && mode != WEFT_PIN_UNUSED
        && mode != WEFT_PIN_DOUT && mode != WEFT_PIN_PWM)
        return WEFT_ERROR_BAD_MODE;
#endif
    if (mode == WEFT_PIN_AIN
        && (pin < ADC_BASE_PIN || pin >= ADC_BASE_PIN + NUM_ADC_CHANNELS - 1))
        return WEFT_ERROR_PIN_NOT_ADC;

    wf_pin_release(pin);
    WeftPinState *p = &g_pins[pin];

    switch (mode) {
    case WEFT_PIN_UNUSED:
        return WEFT_ERROR_NONE;

    case WEFT_PIN_DIN:
    case WEFT_PIN_DIN_PULLUP:
    case WEFT_PIN_DIN_PULLDOWN: {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_set_pulls(
            pin,
            mode == WEFT_PIN_DIN_PULLUP,
            mode == WEFT_PIN_DIN_PULLDOWN);
        /* let the pull settle before taking the reference level */
        busy_wait_us(20);

        const uint32_t irq_state = save_and_disable_interrupts();
        p->mode = mode;
        p->flags = flags;
        p->param = param;
        p->last_level = gpio_get(pin) ? 1 : 0;
        p->last_edge_us = 0;
        restore_interrupts(irq_state);

        if (flags & (WEFT_PINF_REPORT_RISING | WEFT_PINF_REPORT_FALLING))
            gpio_set_irq_enabled(
                pin,
                GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                true);
        /* when not streaming yet, the snapshot is emitted once streaming starts
         */
        if ((flags & WEFT_PINF_REPORT_INITIAL) && g_reporting)
            wf_ring_push(
                (uint8_t)pin,
                p->last_level,
                WEFT_EVF_SNAPSHOT,
                time_us_64());
        return WEFT_ERROR_NONE;
    }

    case WEFT_PIN_DOUT:
        gpio_init(pin);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
        p->mode = mode;
        p->last_level = 0;
        return WEFT_ERROR_NONE;

    case WEFT_PIN_AIN:
        adc_gpio_init(pin);
        p->mode = mode;
        return WEFT_ERROR_NONE;

    case WEFT_PIN_PWM: {
        const WeftError err = weft_outputs_configure_pwm(pin, param);
        if (err != WEFT_ERROR_NONE)
            return err;
        p->mode = mode;
        p->param = param;
        return WEFT_ERROR_NONE;
    }

    default:
        return WEFT_ERROR_BAD_MODE;
    }
}

void
weft_pins_reset_all(void)
{
    g_reporting = false;
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (!weft_pins_valid(pin))
            continue;
        wf_pin_release(pin);
    }
    const uint32_t irq_state = save_and_disable_interrupts();
    g_ring_head = g_ring_tail = 0;
    g_overflow = 0;
    restore_interrupts(irq_state);
}

void
weft_pins_set_reporting(bool enabled)
{
    g_reporting = enabled;
}

void
weft_pins_emit_initial_snapshots(void)
{
    const uint64_t now = time_us_64();
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        const WeftPinState *p = &g_pins[pin];
        if (weft_pins_mode_is_input(p->mode)
            && (p->flags & WEFT_PINF_REPORT_INITIAL))
            wf_ring_push(
                (uint8_t)pin,
                gpio_get(pin) ? 1 : 0,
                WEFT_EVF_SNAPSHOT,
                now);
    }
}

bool
weft_pins_pop_event(WeftMsgDigitalEvent *ev)
{
    const uint32_t tail = g_ring_tail;
    if (tail == g_ring_head)
        return false;
    __dmb();
    const WeftEdgeEvent *e = &g_ring[tail];
    ev->pin = e->pin;
    ev->level = e->level;
    ev->flags = e->flags;
    ev->_pad = 0;
    ev->t_us = e->t_us;
    __dmb();
    g_ring_tail = (tail + 1) & WEFT_EDGE_RING_MASK;
    return true;
}

uint32_t
weft_pins_take_overflow(void)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    const uint32_t n = g_overflow;
    g_overflow = 0;
    restore_interrupts(irq_state);
    return n;
}

WeftError
weft_pins_snapshot(uint pin, WeftMsgDigitalEvent *ev)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    const WeftPinState *p = &g_pins[pin];
    if (!weft_pins_mode_is_input(p->mode) && p->mode != WEFT_PIN_DOUT)
        return WEFT_ERROR_BAD_MODE;

    ev->pin = (uint8_t)pin;
    ev->level = gpio_get(pin) ? 1 : 0;
    ev->flags = WEFT_EVF_SNAPSHOT;
    ev->_pad = 0;
    ev->t_us = time_us_64();
    return WEFT_ERROR_NONE;
}
