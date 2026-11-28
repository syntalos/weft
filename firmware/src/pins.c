/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "pins.h"

#include <string.h>

#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/platform.h"
#include "pico/time.h"

#include "adc-stream.h"
#include "outputs.h"

/**
 * Pin configuration and digital inputs.
 *
 * This unit owns the mode of every GPIO: outputs, PWM and the ADC only drive pins
 * that were configured here. Input edges are timestamped in the GPIO interrupt and
 * queued in a ring buffer that the main loop drains.
 */

/* GPIO IRQ priority, above the USB controller's (default 0x80) so USB bursts don't delay edge timestamps */
#define WEFT_GPIO_IRQ_PRIORITY 0x40

/* the on-board LED pin can only be unused or an output (DOUT, PWM) */
#if defined(PICO_DEFAULT_LED_PIN)
#define WEFT_PIN_IS_LED(pin) ((pin) == PICO_DEFAULT_LED_PIN)
#else
#define WEFT_PIN_IS_LED(pin) false
#endif

typedef struct {
    WeftPinMode mode;
    WeftPinFlags flags;

    /* inputs only */
    uint8_t level;            /* debounced level, tracked by the edge IRQ */
    bool recheck_pending;     /* edges were ignored during the lockout */
    uint32_t debounce_us;     /* 0 = no debouncing */
    uint64_t lockout_end_us;  /* edges before this time are treated as bounces */
    uint64_t ignored_edge_us; /* time of the most recent ignored edge */
    alarm_id_t recheck_alarm;
} WeftPinState;

static WeftPinState g_pins[NUM_BANK0_GPIOS];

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
wf_mode_is_input(WeftPinMode mode)
{
    return mode == WEFT_PIN_DIN || mode == WEFT_PIN_DIN_PULLUP || mode == WEFT_PIN_DIN_PULLDOWN;
}

static inline uint8_t
wf_read_level(uint pin)
{
    return (uint8_t)gpio_get(pin);
}

/*
 * Edge event ring.
 *
 * Producers: GPIO IRQ, debounce alarms and main loop (snapshots). Consumer: main loop.
 * All of it runs on core 0, so disabling interrupts while pushing is enough.
 */
#define WEFT_EDGE_RING_SIZE 512u /* power of two */
#define WEFT_EDGE_RING_MASK (WEFT_EDGE_RING_SIZE - 1)

/* aligned copy of WeftMsgDigitalEvent, for fast stores in the IRQ */
typedef struct {
    uint64_t t_us;
    uint8_t pin;
    uint8_t level;
    uint8_t flags;
} WeftEdgeEvent;

static WeftEdgeEvent g_ring[WEFT_EDGE_RING_SIZE];
static volatile uint32_t g_ring_head; /* written by producers */
static volatile uint32_t g_ring_tail; /* written by the consumer */
static volatile uint32_t g_overflow;
static volatile bool g_overflow_pending; /* set WEFT_EVF_OVERFLOW_BEFORE on the next queued event */
static volatile bool g_reporting;

static inline void
wf_ring_push(uint pin, uint8_t level, WeftEventFlags flags, uint64_t t_us)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    const uint32_t head = g_ring_head;
    const uint32_t next = (head + 1) & WEFT_EDGE_RING_MASK;
    if (next == g_ring_tail) {
        g_overflow++;
        g_overflow_pending = true;
    } else {
        WeftEdgeEvent *e = &g_ring[head];
        e->t_us = t_us;
        e->pin = (uint8_t)pin;
        e->level = level;
        e->flags = flags;
        if (g_overflow_pending) {
            e->flags |= WEFT_EVF_OVERFLOW_BEFORE;
            g_overflow_pending = false;
        }
        __dmb();
        g_ring_head = next;
    }
    restore_interrupts(irq_state);
}

/*
 * Input edge tracking and debouncing.
 *
 * An edge is reported right away, then edges are ignored for debounce_us (lockout). If any
 * edge was ignored, the level is checked again once the lockout has passed, and a change is
 * reported with the time of the last ignored edge, which is when the input settled.
 */

/* store a new input level, and queue it if reporting is on and the pin reports this edge direction */
static inline void
wf_input_report(uint pin, WeftPinState *p, uint8_t level, uint64_t t_us)
{
    p->level = level;
    if (!g_reporting)
        return;
    if (p->flags & (level ? WEFT_PINF_REPORT_RISING : WEFT_PINF_REPORT_FALLING))
        wf_ring_push(pin, level, 0, t_us);
}

/* the lockout has passed and the input settled at @level with the last ignored edge */
static inline void
wf_input_settle(uint pin, WeftPinState *p, uint8_t level)
{
    p->recheck_pending = false;
    if (level != p->level)
        wf_input_report(pin, p, level, p->ignored_edge_us);
}

static inline void
wf_recheck_cancel(WeftPinState *p)
{
    /* cancel_alarm() does not validate ids, so never pass it the error value of a failed add_alarm_at() */
    if (p->recheck_pending && p->recheck_alarm > 0)
        cancel_alarm(p->recheck_alarm);
    p->recheck_pending = false;
}

static int64_t
wf_debounce_recheck_cb(alarm_id_t id, void *user_data)
{
    const uint pin = (uint)(uintptr_t)user_data;
    WeftPinState *p = &g_pins[pin];

    /* the GPIO interrupt has a higher priority and touches the same state */
    const uint32_t irq_state = save_and_disable_interrupts();
    if (p->recheck_pending && p->recheck_alarm == id)
        wf_input_settle(pin, p, wf_read_level(pin));
    restore_interrupts(irq_state);
    return 0;
}

static void
__not_in_flash_func(wf_gpio_irq_handler)(uint gpio, uint32_t events)
{
    (void)events;
    const uint64_t now = time_us_64();
    if (gpio >= NUM_BANK0_GPIOS)
        return;
    WeftPinState *p = &g_pins[gpio];
    if (!wf_mode_is_input(p->mode))
        return;

    if (now < p->lockout_end_us) {
        /* a bounce, read the input again once the lockout has passed */
        p->ignored_edge_us = now;
        if (!p->recheck_pending) {
            p->recheck_pending = true;
            p->recheck_alarm = add_alarm_at(
                from_us_since_boot(p->lockout_end_us),
                wf_debounce_recheck_cb,
                (void *)(uintptr_t)gpio,
                true);
        }
        return;
    }

    /* read the pad level, as @events can have both edges set after a fast glitch */
    const uint8_t level = wf_read_level(gpio);
    if (p->recheck_pending) {
        /* the lockout is over but wf_debounce_recheck_cb() has not run yet, so the input sat at
         * !level from the last ignored edge until now */
        wf_recheck_cancel(p);
        wf_input_settle(gpio, p, !level);
    }
    if (level == p->level)
        return;

    wf_input_report(gpio, p, level, now);
    p->lockout_end_us = now + p->debounce_us;
}

void
weft_pins_init(void)
{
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

WeftPinMode
weft_pins_get_mode(uint pin)
{
    if (pin >= NUM_BANK0_GPIOS)
        return WEFT_PIN_UNUSED;
    return g_pins[pin].mode;
}

static bool
wf_pin_has_adc(uint pin)
{
    return pin >= ADC_BASE_PIN && pin < ADC_BASE_PIN + NUM_ADC_CHANNELS - 1;
}

static void
wf_pin_release(uint pin)
{
    WeftPinState *p = &g_pins[pin];
    gpio_set_irq_enabled(pin, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    weft_outputs_release_pin(pin);

    const uint32_t irq_state = save_and_disable_interrupts();
    wf_recheck_cancel(p);
    const WeftPinMode old_mode = p->mode;
    memset(p, 0, sizeof(*p));
    restore_interrupts(irq_state);

    /* back to the power-up state, pins that were never configured are still in it */
    if (old_mode != WEFT_PIN_UNUSED) {
        gpio_init(pin);
        gpio_pull_down(pin);
#if PICO_RP2350
        /* RP2350 pads power up with the input buffer off, and with the buffer on, a pin that was
         * driven high can stay latched at ~2 V despite the pull-down (erratum RP2350-E9) */
        gpio_set_input_enabled(pin, false);
#endif
    }
}

/* all failure checks of weft_pins_set_mode(), run before the pin is touched */
static WeftError
wf_check_mode(uint pin, WeftPinMode mode, uint32_t param)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (mode > WEFT_PIN_MODE_LAST)
        return WEFT_ERROR_BAD_MODE;
    if (WEFT_PIN_IS_LED(pin) && mode != WEFT_PIN_UNUSED && mode != WEFT_PIN_DOUT && mode != WEFT_PIN_PWM)
        return WEFT_ERROR_BAD_MODE;
    if (mode == WEFT_PIN_AIN && !wf_pin_has_adc(pin))
        return WEFT_ERROR_PIN_NOT_ADC;
    if (weft_adc_stream_uses_pin(pin))
        return WEFT_ERROR_BUSY;
    if (mode == WEFT_PIN_PWM)
        return weft_outputs_check_pwm(pin, param);
    return WEFT_ERROR_NONE;
}

WeftError
weft_pins_set_mode(uint pin, WeftPinMode mode, WeftPinFlags flags, uint32_t param)
{
    const WeftError err = wf_check_mode(pin, mode, param);
    if (err != WEFT_ERROR_NONE)
        return err;

    wf_pin_release(pin);
    WeftPinState *p = &g_pins[pin];

    switch (mode) {
    case WEFT_PIN_DIN:
    case WEFT_PIN_DIN_PULLUP:
    case WEFT_PIN_DIN_PULLDOWN: {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_set_pulls(pin, mode == WEFT_PIN_DIN_PULLUP, mode == WEFT_PIN_DIN_PULLDOWN);
        /* let the pull settle before taking the reference level */
        busy_wait_us(20);

        /* enable the edge IRQ before taking the reference level, so no edge falls in between */
        const uint32_t irq_state = save_and_disable_interrupts();
        p->mode = mode;
        p->flags = flags;
        p->debounce_us = param;
        if (flags & (WEFT_PINF_REPORT_RISING | WEFT_PINF_REPORT_FALLING))
            gpio_set_irq_enabled(pin, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
        p->level = wf_read_level(pin);
        restore_interrupts(irq_state);

        /* without reporting, weft_pins_emit_initial_snapshots() queues the snapshot once the digital stream starts */
        if ((flags & WEFT_PINF_REPORT_INITIAL) && g_reporting)
            wf_ring_push(pin, p->level, WEFT_EVF_SNAPSHOT, time_us_64());
        break;
    }

    case WEFT_PIN_DOUT:
        gpio_init(pin);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
        p->mode = mode;
        break;

    case WEFT_PIN_AIN:
        adc_gpio_init(pin);
        p->mode = mode;
        break;

    case WEFT_PIN_PWM:
        weft_outputs_configure_pwm(pin, param);
        p->mode = mode;
        break;

    default:
        /* WEFT_PIN_UNUSED: released above */
        break;
    }
    return WEFT_ERROR_NONE;
}

WeftError
weft_pins_claim_adc(uint16_t channel_mask)
{
    for (uint ch = 0; ch < NUM_ADC_CHANNELS - 1; ch++) {
        if ((channel_mask & (1u << ch)) == 0)
            continue;
        const WeftError err = wf_check_mode(ADC_BASE_PIN + ch, WEFT_PIN_AIN, 0);
        if (err != WEFT_ERROR_NONE)
            return err;
    }

    for (uint ch = 0; ch < NUM_ADC_CHANNELS - 1; ch++) {
        const uint pin = ADC_BASE_PIN + ch;
        if ((channel_mask & (1u << ch)) != 0 && g_pins[pin].mode != WEFT_PIN_AIN)
            weft_pins_set_mode(pin, WEFT_PIN_AIN, 0, 0);
    }
    return WEFT_ERROR_NONE;
}

void
weft_pins_reset_all(void)
{
    weft_pins_set_reporting(false);
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (weft_pins_valid(pin))
            wf_pin_release(pin);
    }
}

void
weft_pins_set_reporting(bool enabled)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    g_reporting = enabled;
    if (!enabled) {
        g_ring_head = g_ring_tail = 0;
        g_overflow = 0;
        g_overflow_pending = false;
    }
    restore_interrupts(irq_state);
}

void
weft_pins_emit_initial_snapshots(void)
{
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        const WeftPinState *p = &g_pins[pin];
        if (!wf_mode_is_input(p->mode) || !(p->flags & WEFT_PINF_REPORT_INITIAL))
            continue;

        /* reporting is on already, so keep the edge IRQ from queueing an edge of this pin before its snapshot */
        const uint32_t irq_state = save_and_disable_interrupts();
        /* p->level is only current while the edge IRQ is enabled, otherwise read the pad */
        const bool tracked = (p->flags & (WEFT_PINF_REPORT_RISING | WEFT_PINF_REPORT_FALLING)) != 0;
        wf_ring_push(pin, tracked ? p->level : wf_read_level(pin), WEFT_EVF_SNAPSHOT, time_us_64());
        restore_interrupts(irq_state);
    }
}

bool
weft_pins_peek_event(WeftMsgDigitalEvent *ev)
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
    return true;
}

void
weft_pins_consume_event(void)
{
    const uint32_t tail = g_ring_tail;
    if (tail == g_ring_head)
        return;
    __dmb();
    g_ring_tail = (tail + 1) & WEFT_EDGE_RING_MASK;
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
weft_pins_read_digital(uint pin, uint8_t *level, uint64_t *t_us)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    const WeftPinMode mode = g_pins[pin].mode;
    if (!wf_mode_is_input(mode) && mode != WEFT_PIN_DOUT)
        return WEFT_ERROR_BAD_MODE;

    *level = wf_read_level(pin);
    *t_us = time_us_64();
    return WEFT_ERROR_NONE;
}
