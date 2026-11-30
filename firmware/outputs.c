/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "outputs.h"

#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/platform_defs.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "pins.h"
#include "weft-pwm.h"

/**
 * Digital and PWM outputs: immediate writes, hardware-timed pulses and actions
 * scheduled for a device time.
 *
 * Both kinds of outputs are handled alike. A pin has an output "value", its level (0/1) for
 * digital outputs and its duty (0..65535) for PWM outputs. Every command becomes an action
 * (a write or a pulse of a value) that is executed right away, or from an alarm at the
 * requested device time.
 */

/* max. number of pending scheduled actions */
#define WEFT_SCHED_SLOTS 32
/* alarms for one running pulse per pin plus all scheduled actions */
#define WEFT_OUTPUT_ALARM_SLOTS (NUM_BANK0_GPIOS + WEFT_SCHED_SLOTS)

/* PWM counter setup for one frequency */
typedef struct {
    uint32_t freq_hz;
    uint16_t wrap;  /* counter period - 1, at most 65534 */
    uint16_t div16; /* clock divider in 1/16 steps */
} WeftSliceTiming;

typedef struct {
    uint16_t value;   /* current level or duty */
    uint16_t restore; /* value to restore when the running pulse ends */
    bool pulse_active;
    alarm_id_t pulse_alarm;
} WeftOutputState;

typedef struct {
    bool used; /* scheduled and waiting for its alarm */
    uint8_t pin;
    uint16_t value;
    uint32_t pulse_us;      /* pulse duration, 0 for a plain write */
    WeftSliceTiming timing; /* new slice timing if timing.freq_hz != 0 */
    alarm_id_t alarm;
} WeftOutputAction;

/* own pool, so debounce re-checks and the ADC timer can not use up the output alarms */
static alarm_pool_t *g_pool;
static WeftOutputState g_out[NUM_BANK0_GPIOS];
static WeftSliceTiming g_slice_timing[NUM_PWM_SLICES];
static WeftOutputAction g_sched[WEFT_SCHED_SLOTS];

void
weft_outputs_init(void)
{
    g_pool = alarm_pool_create_with_unused_hardware_alarm(WEFT_OUTPUT_ALARM_SLOTS);
}

/*
 * PWM helpers
 */

static inline uint32_t
wf_slice_freq_or_default(uint32_t freq_hz)
{
    return freq_hz != 0 ? freq_hz : WEFT_PWM_DEFAULT_FREQ_HZ;
}

static WeftError
wf_slice_timing_for(uint32_t freq_hz, WeftSliceTiming *t)
{
    WeftPwmTiming pt;
    if (!weft_pwm_timing_for(clock_get_hz(clk_sys), freq_hz, &pt))
        return WEFT_ERROR_BAD_VALUE;

    t->freq_hz = freq_hz;
    t->wrap = pt.wrap;
    t->div16 = pt.div16;
    return WEFT_ERROR_NONE;
}

/* the modulo lets GCC see that g_slice_timing[] indices are in range */
static inline uint
wf_slice_of(uint pin)
{
    return pwm_gpio_to_slice_num(pin) % NUM_PWM_SLICES;
}

/* true if a PWM pin other than @pin uses the slice of @pin */
static bool
wf_slice_has_other_pwm(uint pin)
{
    const uint slice = wf_slice_of(pin);
    for (uint p = 0; p < NUM_BANK0_GPIOS; p++) {
        if (p != pin && weft_pins_get_mode(p) == WEFT_PIN_PWM && wf_slice_of(p) == slice)
            return true;
    }
    return false;
}

static inline uint16_t
wf_duty_to_level(uint16_t duty, uint16_t wrap)
{
    /* duty 65535 is wrap + 1 (always high), which fits since wrap <= 65534 */
    return (uint16_t)(((uint32_t)duty * ((uint32_t)wrap + 1u)) / 65535u);
}

static void
wf_slice_apply_timing(uint slice, const WeftSliceTiming *t)
{
    g_slice_timing[slice] = *t;
    pwm_set_clkdiv_int_frac4(slice, (uint8_t)(t->div16 >> 4), (uint8_t)(t->div16 & 0xF));
    pwm_set_wrap(slice, t->wrap);

    /* recompute the levels of all PWM pins on @slice for the new wrap */
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (weft_pins_get_mode(pin) == WEFT_PIN_PWM && wf_slice_of(pin) == slice)
            pwm_set_gpio_level(pin, wf_duty_to_level(g_out[pin].value, t->wrap));
    }
}

/* true if another pin on the slice of @pin has a scheduled change to a new frequency */
static bool
wf_slice_change_pending(uint pin)
{
    const uint slice = wf_slice_of(pin);
    bool pending = false;
    const uint32_t irq_state = save_and_disable_interrupts();
    for (uint i = 0; i < WEFT_SCHED_SLOTS && !pending; i++) {
        const WeftOutputAction *a = &g_sched[i];
        pending = a->used && a->pin != pin && wf_slice_of(a->pin) == slice && a->timing.freq_hz != 0
                  && a->timing.freq_hz != g_slice_timing[slice].freq_hz;
    }
    restore_interrupts(irq_state);
    return pending;
}

/* compute the timing for @pin at @freq_hz, unless other PWM pins on its slice run at a different frequency */
static WeftError
wf_slice_prepare(uint pin, uint32_t freq_hz, WeftSliceTiming *t)
{
    const WeftError err = wf_slice_timing_for(freq_hz, t);
    if (err != WEFT_ERROR_NONE)
        return err;
    /* the slice is about to change its frequency, the PWM_CONFIG reply would not hold. Checked
     * first, as without a pending change no alarm can change the frequency behind our back */
    if (wf_slice_change_pending(pin))
        return WEFT_ERROR_PWM_SLICE_CONFLICT;
    if (wf_slice_has_other_pwm(pin) && g_slice_timing[wf_slice_of(pin)].freq_hz != freq_hz)
        return WEFT_ERROR_PWM_SLICE_CONFLICT;
    return WEFT_ERROR_NONE;
}

uint32_t
weft_outputs_pwm_min_freq_hz(void)
{
    return weft_pwm_min_freq_hz(clock_get_hz(clk_sys));
}

uint32_t
weft_outputs_pwm_max_freq_hz(void)
{
    return weft_pwm_max_freq_hz(clock_get_hz(clk_sys));
}

void
weft_outputs_pwm_config(uint32_t freq_hz, WeftMsgPwmConfig *config)
{
    const uint32_t sys_clock_hz = clock_get_hz(clk_sys);
    /* only called for an accepted @freq_hz, so valid is just a safeguard */
    WeftPwmTiming t = {0, 0};
    const bool valid = weft_pwm_timing_for(sys_clock_hz, wf_slice_freq_or_default(freq_hz), &t);
    /* ticks of 1/16 system clock cycle (the divider resolution), so period_ticks is exact */
    config->ticks_per_s = (uint64_t)sys_clock_hz * 16u;
    config->period_ticks = valid ? (uint32_t)t.div16 * ((uint32_t)t.wrap + 1u) : 0;
    config->duty_steps = valid ? (uint32_t)t.wrap + 1u : 0;
}

WeftError
weft_outputs_check_pwm(uint pin, uint32_t freq_hz)
{
    WeftSliceTiming t;
    return wf_slice_prepare(pin, wf_slice_freq_or_default(freq_hz), &t);
}

void
weft_outputs_configure_pwm(uint pin, uint32_t freq_hz)
{
    g_out[pin].value = 0;
    const uint slice = wf_slice_of(pin);
    if (!wf_slice_has_other_pwm(pin)) {
        WeftSliceTiming t;
        wf_slice_timing_for(wf_slice_freq_or_default(freq_hz), &t); /* checked by weft_outputs_check_pwm() */
        wf_slice_apply_timing(slice, &t);
    }

    pwm_set_gpio_level(pin, 0);
    gpio_set_function(pin, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

/*
 * Executing actions
 */

static void
wf_apply_value(uint pin, uint16_t value)
{
    g_out[pin].value = value;
    if (weft_pins_get_mode(pin) == WEFT_PIN_PWM)
        pwm_set_gpio_level(pin, wf_duty_to_level(value, g_slice_timing[wf_slice_of(pin)].wrap));
    else
        gpio_put(pin, value != 0);
}

static void
wf_cancel_pulse(WeftOutputState *o)
{
    if (o->pulse_active) {
        alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
        o->pulse_active = false;
    }
}

static int64_t
wf_pulse_end_cb(alarm_id_t id, void *user_data)
{
    const uint pin = (uint)(uintptr_t)user_data;
    WeftOutputState *o = &g_out[pin];
    /* a cancelled alarm that was already due still fires once */
    if (o->pulse_active && o->pulse_alarm == id) {
        o->pulse_active = false;
        wf_apply_value(pin, o->restore);
    }
    return 0;
}

/* run @a now, from the main loop or from an alarm callback */
static WeftError
wf_execute(const WeftOutputAction *a)
{
    const uint pin = a->pin;
    WeftOutputState *o = &g_out[pin];
    WeftError err = WEFT_ERROR_NONE;

    const uint32_t irq_state = save_and_disable_interrupts();
    if (a->timing.freq_hz != 0) {
        /* safeguard, wf_slice_prepare() keeps other pins off a slice with a pending frequency change */
        const uint slice = wf_slice_of(pin);
        if (g_slice_timing[slice].freq_hz != a->timing.freq_hz && !wf_slice_has_other_pwm(pin))
            wf_slice_apply_timing(slice, &a->timing);
    }

    if (a->pulse_us == 0) {
        /* a plain write ends a running pulse */
        wf_cancel_pulse(o);
        wf_apply_value(pin, a->value);
    } else {
        /* a retrigger restarts the pulse, but keeps the value from before the first one */
        const bool retrigger = o->pulse_active;
        if (!retrigger)
            o->restore = o->value;
        wf_apply_value(pin, a->value);

        /* take start_us before wf_cancel_pulse(), so the cancel does not lengthen the new pulse */
        const uint64_t start_us = time_us_64();
        if (retrigger)
            wf_cancel_pulse(o);
        const alarm_id_t id = alarm_pool_add_alarm_at(
            g_pool,
            from_us_since_boot(start_us + a->pulse_us),
            wf_pulse_end_cb,
            (void *)(uintptr_t)pin,
            true);
        if (id > 0) {
            o->pulse_alarm = id;
            o->pulse_active = true;
        } else {
            wf_apply_value(pin, o->restore);
            err = WEFT_ERROR_NO_ALARM_SLOT;
        }
    }
    restore_interrupts(irq_state);
    return err;
}

static int64_t
wf_sched_fire_cb(alarm_id_t id, void *user_data)
{
    WeftOutputAction *slot = (WeftOutputAction *)user_data;
    if (slot->used && slot->alarm == id) {
        const WeftOutputAction a = *slot;
        slot->used = false;
        wf_execute(&a);
    }
    return 0;
}

static WeftError
wf_submit(const WeftOutputAction *a, uint64_t exec_at_us)
{
    if (exec_at_us == 0)
        return wf_execute(a);

    WeftError err = WEFT_ERROR_NO_ALARM_SLOT;
    const uint32_t irq_state = save_and_disable_interrupts();
    for (uint i = 0; i < WEFT_SCHED_SLOTS; i++) {
        WeftOutputAction *slot = &g_sched[i];
        if (slot->used)
            continue;

        *slot = *a;
        slot->alarm = alarm_pool_add_alarm_at(g_pool, from_us_since_boot(exec_at_us), wf_sched_fire_cb, slot, true);
        if (slot->alarm > 0) {
            slot->used = true;
            err = WEFT_ERROR_NONE;
        }
        break;
    }
    restore_interrupts(irq_state);
    return err;
}

void
weft_outputs_release_pin(uint pin)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    wf_cancel_pulse(&g_out[pin]);
    for (uint i = 0; i < WEFT_SCHED_SLOTS; i++) {
        if (g_sched[i].used && g_sched[i].pin == pin) {
            alarm_pool_cancel_alarm(g_pool, g_sched[i].alarm);
            g_sched[i].used = false;
        }
    }
    restore_interrupts(irq_state);

    if (weft_pins_get_mode(pin) == WEFT_PIN_PWM) {
        const uint slice = wf_slice_of(pin);
        pwm_set_gpio_level(pin, 0);
        if (!wf_slice_has_other_pwm(pin)) {
            pwm_set_enabled(slice, false);
            memset(&g_slice_timing[slice], 0, sizeof(g_slice_timing[slice]));
        }
    }
    g_out[pin].value = 0;
}

/*
 * Commands
 */

static WeftError
wf_check_output(uint pin, WeftPinMode mode)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (weft_pins_get_mode(pin) != mode)
        return mode == WEFT_PIN_PWM ? WEFT_ERROR_PIN_NOT_PWM : WEFT_ERROR_PIN_NOT_OUTPUT;
    return WEFT_ERROR_NONE;
}

static WeftError
wf_pulse(WeftPinMode mode, uint pin, uint16_t value, uint32_t duration_us, uint64_t exec_at_us)
{
    const WeftError err = wf_check_output(pin, mode);
    if (err != WEFT_ERROR_NONE)
        return err;
    if (duration_us == 0)
        return WEFT_ERROR_BAD_VALUE;

    const WeftOutputAction a = {.pin = (uint8_t)pin, .value = value, .pulse_us = duration_us};
    return wf_submit(&a, exec_at_us);
}

WeftError
weft_outputs_write_digital(uint pin, uint8_t level, uint64_t exec_at_us)
{
    const WeftError err = wf_check_output(pin, WEFT_PIN_DOUT);
    if (err != WEFT_ERROR_NONE)
        return err;

    const WeftOutputAction a = {.pin = (uint8_t)pin, .value = level ? 1 : 0};
    return wf_submit(&a, exec_at_us);
}

WeftError
weft_outputs_write_pwm(uint pin, uint16_t duty, uint32_t freq_hz, uint64_t exec_at_us)
{
    WeftError err = wf_check_output(pin, WEFT_PIN_PWM);
    if (err != WEFT_ERROR_NONE)
        return err;

    WeftOutputAction a = {.pin = (uint8_t)pin, .value = duty};
    if (freq_hz != 0) {
        err = wf_slice_prepare(pin, freq_hz, &a.timing);
        if (err != WEFT_ERROR_NONE)
            return err;
    }
    return wf_submit(&a, exec_at_us);
}

WeftError
weft_outputs_pulse_digital(uint pin, uint8_t level, uint32_t duration_us, uint64_t exec_at_us)
{
    return wf_pulse(WEFT_PIN_DOUT, pin, level ? 1 : 0, duration_us, exec_at_us);
}

WeftError
weft_outputs_pulse_pwm(uint pin, uint16_t duty, uint32_t duration_us, uint64_t exec_at_us)
{
    return wf_pulse(WEFT_PIN_PWM, pin, duty, duration_us, exec_at_us);
}
