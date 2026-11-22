/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * Digital outputs and PWM outputs are handled alike: a pin has an output "value", which is
 * its level (0/1) for digital outputs and its duty (0..65535) for PWM outputs. Every command
 * becomes an action (a write or a pulse of a value) that is executed right away, or from an
 * alarm at the requested device time.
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

/**
 * Digital and PWM outputs: immediate writes, hardware-timed pulses and actions
 * scheduled for a device time.
 */

/* scheduled actions that may be pending at the same time */
#define WEFT_SCHED_SLOTS 32
/* alarms for one running pulse per pin plus all scheduled actions */
#define WEFT_OUTPUT_ALARM_SLOTS (NUM_BANK0_GPIOS + WEFT_SCHED_SLOTS)

/* PWM counter setup for one frequency */
typedef struct {
    uint32_t freq_hz;
    uint16_t wrap;  /* counter period - 1 */
    uint16_t div16; /* clock divider in 1/16 steps */
} WeftSliceTiming;

typedef struct {
    WeftSliceTiming timing;
    uint8_t users;
} WeftSliceState;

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
    uint32_t pulse_us;    /* pulse duration, 0 for a plain write */
    WeftSliceTiming freq; /* if freq.freq_hz != 0: switch the PWM slice to this frequency first */
    alarm_id_t alarm;
} WeftOutputAction;

/* separate from the SDK default pool, so outputs never run out of alarms because of other users */
static alarm_pool_t *g_pool = NULL;
static WeftOutputState g_out[NUM_BANK0_GPIOS];
static WeftSliceState g_slices[NUM_PWM_SLICES];
static WeftOutputAction g_sched[WEFT_SCHED_SLOTS];

void
weft_outputs_init(void)
{
    memset(g_out, 0, sizeof(g_out));
    memset(g_slices, 0, sizeof(g_slices));
    memset(g_sched, 0, sizeof(g_sched));
    if (g_pool == NULL)
        g_pool = alarm_pool_create_with_unused_hardware_alarm(WEFT_OUTPUT_ALARM_SLOTS);
}

/*
 * PWM helpers
 */

static WeftError
wf_pwm_timing_for(uint32_t freq_hz, WeftSliceTiming *t)
{
    if (freq_hz == 0)
        return WEFT_ERROR_BAD_VALUE;
    const uint64_t clk = clock_get_hz(clk_sys);

    /* system clock cycles per PWM period, i.e. divider × (wrap + 1) */
    const uint64_t cycles = (clk + freq_hz / 2) / freq_hz;
    if (cycles < 2)
        return WEFT_ERROR_BAD_VALUE; /* frequency too high */

    if (cycles <= 65536) {
        /* fast PWM: reduce the resolution instead of dividing the clock */
        t->wrap = (uint16_t)(cycles - 1);
        t->div16 = 16;
    } else {
        /* full 16-bit resolution, divider rounded to the nearest 1/16 */
        const uint64_t div16 = (clk * 16 + (uint64_t)freq_hz * 32768u) / ((uint64_t)freq_hz * 65536u);
        if (div16 > 0xFFF)
            return WEFT_ERROR_BAD_VALUE; /* frequency too low, the divider ends at 255 + 15/16 */
        t->wrap = 65535;
        t->div16 = (uint16_t)div16;
    }
    t->freq_hz = freq_hz;
    return WEFT_ERROR_NONE;
}

/* slice index for a pin, bounded so the compiler can prove array accesses are in range */
static inline uint
wf_slice_of(uint pin)
{
    return pwm_gpio_to_slice_num(pin) % NUM_PWM_SLICES;
}

static inline uint16_t
wf_duty_to_level(uint16_t duty, uint16_t wrap)
{
    /* level == wrap + 1 would be 100 %; keep to the representable range */
    uint32_t level = ((uint32_t)duty * ((uint32_t)wrap + 1u)) / 65535u;
    if (level > 65535u)
        level = 65535u;
    return (uint16_t)level;
}

static void
wf_slice_apply_timing(uint slice, const WeftSliceTiming *t)
{
    g_slices[slice].timing = *t;
    pwm_set_clkdiv_int_frac4(slice, (uint8_t)(t->div16 >> 4), (uint8_t)(t->div16 & 0xF));
    pwm_set_wrap(slice, t->wrap);

    /* the wrap may have changed, so the duties of all pins on this slice need new levels */
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (weft_pins_get_mode(pin) == WEFT_PIN_PWM && wf_slice_of(pin) == slice)
            pwm_set_gpio_level(pin, wf_duty_to_level(g_out[pin].value, t->wrap));
    }
}

/* number of pins other than @pin that use the PWM slice of @pin */
static uint
wf_slice_other_users(uint pin)
{
    const uint users = g_slices[wf_slice_of(pin)].users;
    if (weft_pins_get_mode(pin) == WEFT_PIN_PWM && users > 0)
        return users - 1;
    return users;
}

/* compute the timing for @pin at @freq_hz, unless other PWM pins on its slice run at a different frequency */
static WeftError
wf_pwm_prepare(uint pin, uint32_t freq_hz, WeftSliceTiming *t)
{
    const WeftError err = wf_pwm_timing_for(freq_hz, t);
    if (err != WEFT_ERROR_NONE)
        return err;
    if (wf_slice_other_users(pin) > 0 && g_slices[wf_slice_of(pin)].timing.freq_hz != freq_hz)
        return WEFT_ERROR_PWM_SLICE_CONFLICT;
    return WEFT_ERROR_NONE;
}

WeftError
weft_outputs_check_pwm(uint pin, uint32_t freq_hz)
{
    WeftSliceTiming t;
    return wf_pwm_prepare(pin, freq_hz != 0 ? freq_hz : WEFT_PWM_DEFAULT_FREQ_HZ, &t);
}

void
weft_outputs_configure_pwm(uint pin, uint32_t freq_hz)
{
    if (pin >= NUM_BANK0_GPIOS)
        return;
    if (freq_hz == 0)
        freq_hz = WEFT_PWM_DEFAULT_FREQ_HZ;

    const uint slice = wf_slice_of(pin);
    WeftSliceState *s = &g_slices[slice];
    if (s->users == 0) {
        WeftSliceTiming t;
        if (wf_pwm_timing_for(freq_hz, &t) != WEFT_ERROR_NONE)
            return;
        wf_slice_apply_timing(slice, &t);
    }

    g_out[pin].value = 0;
    pwm_set_gpio_level(pin, 0);
    gpio_set_function(pin, GPIO_FUNC_PWM);
    s->users++;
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
        pwm_set_gpio_level(pin, wf_duty_to_level(value, g_slices[wf_slice_of(pin)].timing.wrap));
    else
        gpio_put(pin, value != 0);
}

static void
wf_cancel_alarm_id(alarm_id_t id)
{
    /* the SDK does not validate ids, never pass it the error value of a failed add */
    if (id > 0)
        alarm_pool_cancel_alarm(g_pool, id);
}

static void
wf_cancel_pulse(WeftOutputState *o)
{
    if (o->pulse_active) {
        wf_cancel_alarm_id(o->pulse_alarm);
        o->pulse_active = false;
    }
}

static int64_t
wf_pulse_end_cb(alarm_id_t id, void *user_data)
{
    (void)id;
    const uint pin = (uint)(uintptr_t)user_data;
    WeftOutputState *o = &g_out[pin];
    if (o->pulse_active) {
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
    if (a->freq.freq_hz != 0) {
        /* another pin may have joined the slice since the action was scheduled; leave the
         * frequency alone then rather than disturbing that pin */
        const uint slice = wf_slice_of(pin);
        if (g_slices[slice].timing.freq_hz != a->freq.freq_hz && wf_slice_other_users(pin) == 0)
            wf_slice_apply_timing(slice, &a->freq);
    }

    if (a->pulse_us == 0) {
        /* a plain write ends a running pulse */
        wf_cancel_pulse(o);
        wf_apply_value(pin, a->value);
    } else {
        if (o->pulse_active) {
            /* retrigger: extend the running pulse, keep the original restore value */
            wf_cancel_pulse(o);
        } else {
            o->restore = weft_pins_get_mode(pin) == WEFT_PIN_PWM ? o->value : !a->value;
        }
        wf_apply_value(pin, a->value);

        const alarm_id_t id =
            alarm_pool_add_alarm_in_us(g_pool, a->pulse_us, wf_pulse_end_cb, (void *)(uintptr_t)pin, true);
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
    (void)id;
    WeftOutputAction *slot = (WeftOutputAction *)user_data;
    if (slot->used) {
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
    if (pin >= NUM_BANK0_GPIOS)
        return;

    const uint32_t irq_state = save_and_disable_interrupts();
    wf_cancel_pulse(&g_out[pin]);
    for (uint i = 0; i < WEFT_SCHED_SLOTS; i++) {
        if (g_sched[i].used && g_sched[i].pin == pin) {
            wf_cancel_alarm_id(g_sched[i].alarm);
            g_sched[i].used = false;
        }
    }
    restore_interrupts(irq_state);

    if (weft_pins_get_mode(pin) == WEFT_PIN_PWM) {
        const uint slice = wf_slice_of(pin);
        pwm_set_gpio_level(pin, 0);
        if (g_slices[slice].users > 0)
            g_slices[slice].users--;
        if (g_slices[slice].users == 0) {
            pwm_set_enabled(slice, false);
            memset(&g_slices[slice], 0, sizeof(g_slices[slice]));
        }
    }
    g_out[pin].value = 0;
}

/*
 * Public command entry points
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
        err = wf_pwm_prepare(pin, freq_hz, &a.freq);
        if (err != WEFT_ERROR_NONE)
            return err;
    }
    return wf_submit(&a, exec_at_us);
}

WeftError
weft_outputs_pulse_digital(uint pin, uint8_t level, uint32_t duration_us, uint64_t exec_at_us)
{
    const WeftError err = wf_check_output(pin, WEFT_PIN_DOUT);
    if (err != WEFT_ERROR_NONE)
        return err;
    if (duration_us == 0)
        return WEFT_ERROR_BAD_VALUE;

    const WeftOutputAction a = {.pin = (uint8_t)pin, .value = level ? 1 : 0, .pulse_us = duration_us};
    return wf_submit(&a, exec_at_us);
}

WeftError
weft_outputs_pulse_pwm(uint pin, uint16_t duty, uint32_t duration_us, uint64_t exec_at_us)
{
    const WeftError err = wf_check_output(pin, WEFT_PIN_PWM);
    if (err != WEFT_ERROR_NONE)
        return err;
    if (duration_us == 0)
        return WEFT_ERROR_BAD_VALUE;

    const WeftOutputAction a = {.pin = (uint8_t)pin, .value = duty, .pulse_us = duration_us};
    return wf_submit(&a, exec_at_us);
}
