/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: LGPL-3.0-or-later
 */

#include "outputs.h"

#include <math.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/platform_defs.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "pins.h"

/* Alarm pool used for pulse ends and scheduled actions (separate from the SDK
 * default pool). */
#define WEFT_OUTPUT_ALARM_SLOTS 32
#define WEFT_SCHED_SLOTS 32

typedef struct {
    alarm_id_t pulse_alarm;
    bool pulse_active;
    uint8_t pulse_restore_level;
    uint16_t pulse_restore_duty;
    uint16_t duty; /* current PWM duty (16-bit) */
} WeftOutputState;

typedef struct {
    uint32_t freq_hz;
    uint16_t wrap;
    uint8_t users;
} WeftSliceState;

typedef enum {
    WEFT_SCHED_NONE = 0,
    WEFT_SCHED_WRITE_DIGITAL,
    WEFT_SCHED_WRITE_PWM,
    WEFT_SCHED_PULSE_DIGITAL,
    WEFT_SCHED_PULSE_PWM
} WeftSchedKind;

typedef struct {
    WeftSchedKind kind;
    uint8_t pin;
    uint8_t level;
    uint16_t duty;
    uint32_t duration_us;
    alarm_id_t alarm;
} WeftSchedAction;

static alarm_pool_t *g_pool = NULL;
static WeftOutputState g_out[NUM_BANK0_GPIOS];
static WeftSliceState g_slices[NUM_PWM_SLICES];
static WeftSchedAction g_sched[WEFT_SCHED_SLOTS];

static WeftError wf_execute_action(const WeftSchedAction *a);

void
weft_outputs_init(void)
{
    memset(g_out, 0, sizeof(g_out));
    memset(g_slices, 0, sizeof(g_slices));
    memset(g_sched, 0, sizeof(g_sched));
    if (g_pool == NULL)
        g_pool =
            alarm_pool_create_with_unused_hardware_alarm(WEFT_OUTPUT_ALARM_SLOTS);
}

/*
 * PWM helpers
 */

static WeftError
wf_pwm_calc_params(
    uint32_t freq_hz,
    uint16_t *wrap_out,
    uint8_t *div_int_out,
    uint8_t *div_frac4_out)
{
    if (freq_hz == 0)
        return WEFT_ERROR_BAD_VALUE;
    const double clk = (double)clock_get_hz(clk_sys);
    const double ratio = clk / (double)freq_hz; /* = divider * (wrap + 1) */
    if (ratio < 2.0)
        return WEFT_ERROR_BAD_VALUE; /* frequency too high */

    double div = ratio / 65536.0;
    uint32_t wrap;
    if (div < 1.0) {
        /* fast PWM: reduce resolution instead of the divider */
        div = 1.0;
        wrap = (uint32_t)lround(ratio) - 1;
        if (wrap > 65535)
            wrap = 65535;
    } else {
        if (div > 255.9375)
            return WEFT_ERROR_BAD_VALUE; /* frequency too low */
        wrap = 65535;
    }

    uint32_t div_int = (uint32_t)div;
    uint32_t frac4 = (uint32_t)lround((div - (double)div_int) * 16.0);
    if (frac4 >= 16) {
        div_int++;
        frac4 = 0;
    }
    if (div_int < 1)
        div_int = 1;
    if (div_int > 255)
        return WEFT_ERROR_BAD_VALUE;

    *wrap_out = (uint16_t)wrap;
    *div_int_out = (uint8_t)div_int;
    *div_frac4_out = (uint8_t)frac4;
    return WEFT_ERROR_NONE;
}

/* slice index for a pin, bounded so the compiler can prove array accesses are
 * in range */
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

static WeftError
wf_slice_apply_freq(uint slice, uint32_t freq_hz)
{
    uint16_t wrap;
    uint8_t div_int, div_frac;
    const WeftError err =
        wf_pwm_calc_params(freq_hz, &wrap, &div_int, &div_frac);
    if (err != WEFT_ERROR_NONE)
        return err;

    pwm_set_clkdiv_int_frac4(slice, div_int, div_frac);
    pwm_set_wrap(slice, wrap);
    g_slices[slice].freq_hz = freq_hz;
    g_slices[slice].wrap = wrap;

    /* re-apply duties of all pins on this slice, as the wrap may have changed
     */
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (g_pins[pin].mode == WEFT_PIN_PWM && wf_slice_of(pin) == slice)
            pwm_set_gpio_level(pin, wf_duty_to_level(g_out[pin].duty, wrap));
    }
    return WEFT_ERROR_NONE;
}

WeftError
weft_outputs_configure_pwm(uint pin, uint32_t freq_hz)
{
    if (pin >= NUM_BANK0_GPIOS)
        return WEFT_ERROR_BAD_PIN;
    if (freq_hz == 0)
        freq_hz = WEFT_PWM_DEFAULT_FREQ_HZ;

    const uint slice = wf_slice_of(pin);
    WeftSliceState *s = &g_slices[slice];
    if (s->users > 0 && s->freq_hz != freq_hz)
        return WEFT_ERROR_PWM_SLICE_CONFLICT;

    if (s->users == 0) {
        const WeftError err = wf_slice_apply_freq(slice, freq_hz);
        if (err != WEFT_ERROR_NONE)
            return err;
    }

    g_out[pin].duty = 0;
    pwm_set_gpio_level(pin, 0);
    gpio_set_function(pin, GPIO_FUNC_PWM);
    s->users++;
    pwm_set_enabled(slice, true);
    return WEFT_ERROR_NONE;
}

static void
wf_cancel_pin_alarms(uint pin)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    WeftOutputState *o = &g_out[pin];
    if (o->pulse_active) {
        alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
        o->pulse_active = false;
    }
    for (int i = 0; i < WEFT_SCHED_SLOTS; i++) {
        if (g_sched[i].kind != WEFT_SCHED_NONE && g_sched[i].pin == pin) {
            alarm_pool_cancel_alarm(g_pool, g_sched[i].alarm);
            g_sched[i].kind = WEFT_SCHED_NONE;
        }
    }
    restore_interrupts(irq_state);
}

void
weft_outputs_release_pin(uint pin)
{
    if (pin >= NUM_BANK0_GPIOS)
        return;
    wf_cancel_pin_alarms(pin);

    if (g_pins[pin].mode == WEFT_PIN_PWM) {
        const uint slice = wf_slice_of(pin);
        pwm_set_gpio_level(pin, 0);
        if (g_slices[slice].users > 0)
            g_slices[slice].users--;
        if (g_slices[slice].users == 0) {
            pwm_set_enabled(slice, false);
            g_slices[slice].freq_hz = 0;
        }
    }
    g_out[pin].duty = 0;
}

/*
 * Pulses
 */

static int64_t
wf_pulse_end_cb(alarm_id_t id, void *user_data)
{
    (void)id;
    const uint pin = (uint)(uintptr_t)user_data;
    WeftOutputState *o = &g_out[pin];
    if (!o->pulse_active)
        return 0;

    if (g_pins[pin].mode == WEFT_PIN_PWM) {
        o->duty = o->pulse_restore_duty;
        pwm_set_gpio_level(
            pin,
            wf_duty_to_level(o->duty, g_slices[wf_slice_of(pin)].wrap));
    } else {
        gpio_put(pin, o->pulse_restore_level);
        g_pins[pin].last_level = o->pulse_restore_level;
    }
    o->pulse_active = false;
    return 0;
}

static WeftError
wf_start_pulse_digital(uint pin, uint8_t level, uint32_t duration_us)
{
    WeftOutputState *o = &g_out[pin];
    const uint32_t irq_state = save_and_disable_interrupts();
    if (o->pulse_active) {
        /* retrigger: extend the running pulse, keep the original restore level
         */
        alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
        o->pulse_active = false;
    } else {
        o->pulse_restore_level = level ? 0 : 1;
    }
    gpio_put(pin, level);
    g_pins[pin].last_level = level;
    const alarm_id_t id = alarm_pool_add_alarm_in_us(
        g_pool,
        duration_us,
        wf_pulse_end_cb,
        (void *)(uintptr_t)pin,
        true);
    if (id < 0) {
        restore_interrupts(irq_state);
        gpio_put(pin, o->pulse_restore_level);
        return WEFT_ERROR_NO_ALARM_SLOT;
    }
    o->pulse_alarm = id;
    o->pulse_active = true;
    restore_interrupts(irq_state);
    return WEFT_ERROR_NONE;
}

static WeftError
wf_start_pulse_pwm(uint pin, uint16_t duty, uint32_t duration_us)
{
    WeftOutputState *o = &g_out[pin];
    const uint16_t wrap = g_slices[wf_slice_of(pin)].wrap;
    const uint32_t irq_state = save_and_disable_interrupts();
    if (o->pulse_active) {
        alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
        o->pulse_active = false;
    } else {
        o->pulse_restore_duty = o->duty;
    }
    o->duty = duty;
    pwm_set_gpio_level(pin, wf_duty_to_level(duty, wrap));
    const alarm_id_t id = alarm_pool_add_alarm_in_us(
        g_pool,
        duration_us,
        wf_pulse_end_cb,
        (void *)(uintptr_t)pin,
        true);
    if (id < 0) {
        o->duty = o->pulse_restore_duty;
        pwm_set_gpio_level(pin, wf_duty_to_level(o->duty, wrap));
        restore_interrupts(irq_state);
        return WEFT_ERROR_NO_ALARM_SLOT;
    }
    o->pulse_alarm = id;
    o->pulse_active = true;
    restore_interrupts(irq_state);
    return WEFT_ERROR_NONE;
}

/*
 * Immediate execution
 */

static WeftError
wf_execute_action(const WeftSchedAction *a)
{
    const uint pin = a->pin;
    switch (a->kind) {
    case WEFT_SCHED_WRITE_DIGITAL: {
        WeftOutputState *o = &g_out[pin];
        const uint32_t irq_state = save_and_disable_interrupts();
        if (o->pulse_active) {
            /* an explicit write ends a running pulse */
            alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
            o->pulse_active = false;
        }
        gpio_put(pin, a->level ? 1 : 0);
        g_pins[pin].last_level = a->level ? 1 : 0;
        restore_interrupts(irq_state);
        return WEFT_ERROR_NONE;
    }
    case WEFT_SCHED_WRITE_PWM: {
        WeftOutputState *o = &g_out[pin];
        const uint32_t irq_state = save_and_disable_interrupts();
        if (o->pulse_active) {
            alarm_pool_cancel_alarm(g_pool, o->pulse_alarm);
            o->pulse_active = false;
        }
        o->duty = a->duty;
        pwm_set_gpio_level(
            pin,
            wf_duty_to_level(a->duty, g_slices[wf_slice_of(pin)].wrap));
        restore_interrupts(irq_state);
        return WEFT_ERROR_NONE;
    }
    case WEFT_SCHED_PULSE_DIGITAL:
        return wf_start_pulse_digital(pin, a->level ? 1 : 0, a->duration_us);
    case WEFT_SCHED_PULSE_PWM:
        return wf_start_pulse_pwm(pin, a->duty, a->duration_us);
    default:
        return WEFT_ERROR_BAD_VALUE;
    }
}

/*
 * Scheduled execution
 */

static int64_t
wf_sched_fire_cb(alarm_id_t id, void *user_data)
{
    (void)id;
    WeftSchedAction *slot = (WeftSchedAction *)user_data;
    const WeftSchedAction a = *slot;
    slot->kind = WEFT_SCHED_NONE;
    if (a.kind != WEFT_SCHED_NONE)
        wf_execute_action(&a);
    return 0;
}

static WeftError
wf_submit_action(const WeftSchedAction *a, uint64_t exec_at_us)
{
    if (exec_at_us == 0)
        return wf_execute_action(a);

    const uint32_t irq_state = save_and_disable_interrupts();
    WeftSchedAction *slot = NULL;
    for (int i = 0; i < WEFT_SCHED_SLOTS; i++) {
        if (g_sched[i].kind == WEFT_SCHED_NONE) {
            slot = &g_sched[i];
            break;
        }
    }
    if (slot == NULL) {
        restore_interrupts(irq_state);
        return WEFT_ERROR_NO_ALARM_SLOT;
    }
    *slot = *a;
    const alarm_id_t id = alarm_pool_add_alarm_at(
        g_pool,
        from_us_since_boot(exec_at_us),
        wf_sched_fire_cb,
        slot,
        true);
    if (id < 0) {
        slot->kind = WEFT_SCHED_NONE;
        restore_interrupts(irq_state);
        return WEFT_ERROR_NO_ALARM_SLOT;
    }
    slot->alarm = id;
    restore_interrupts(irq_state);
    return WEFT_ERROR_NONE;
}

/*
 * Public command entry points
 */

WeftError
weft_outputs_write_digital(uint pin, uint8_t level, uint64_t exec_at_us)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (g_pins[pin].mode != WEFT_PIN_DOUT)
        return WEFT_ERROR_PIN_NOT_OUTPUT;
    const WeftSchedAction a = {
        .kind = WEFT_SCHED_WRITE_DIGITAL,
        .pin = (uint8_t)pin,
        .level = level};
    return wf_submit_action(&a, exec_at_us);
}

WeftError
weft_outputs_write_pwm(
    uint pin,
    uint16_t duty,
    uint32_t freq_hz,
    uint64_t exec_at_us)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (g_pins[pin].mode != WEFT_PIN_PWM)
        return WEFT_ERROR_PIN_NOT_PWM;

    if (freq_hz != 0) {
        const uint slice = wf_slice_of(pin);
        if (g_slices[slice].freq_hz != freq_hz) {
            if (g_slices[slice].users > 1)
                return WEFT_ERROR_PWM_SLICE_CONFLICT;
            const WeftError err = wf_slice_apply_freq(slice, freq_hz);
            if (err != WEFT_ERROR_NONE)
                return err;
            g_pins[pin].param = freq_hz;
        }
    }
    const WeftSchedAction a = {
        .kind = WEFT_SCHED_WRITE_PWM,
        .pin = (uint8_t)pin,
        .duty = duty};
    return wf_submit_action(&a, exec_at_us);
}

WeftError
weft_outputs_pulse_digital(
    uint pin,
    uint8_t level,
    uint32_t duration_us,
    uint64_t exec_at_us)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (g_pins[pin].mode != WEFT_PIN_DOUT)
        return WEFT_ERROR_PIN_NOT_OUTPUT;
    if (duration_us == 0)
        return WEFT_ERROR_BAD_VALUE;
    const WeftSchedAction a = {
        .kind = WEFT_SCHED_PULSE_DIGITAL,
        .pin = (uint8_t)pin,
        .level = level,
        .duration_us = duration_us};
    return wf_submit_action(&a, exec_at_us);
}

WeftError
weft_outputs_pulse_pwm(
    uint pin,
    uint16_t duty,
    uint32_t duration_us,
    uint64_t exec_at_us)
{
    if (!weft_pins_valid(pin))
        return WEFT_ERROR_BAD_PIN;
    if (g_pins[pin].mode != WEFT_PIN_PWM)
        return WEFT_ERROR_PIN_NOT_PWM;
    if (duration_us == 0)
        return WEFT_ERROR_BAD_VALUE;
    const WeftSchedAction a = {
        .kind = WEFT_SCHED_PULSE_PWM,
        .pin = (uint8_t)pin,
        .duty = duty,
        .duration_us = duration_us};
    return wf_submit_action(&a, exec_at_us);
}

void
weft_outputs_reset_all(void)
{
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++)
        wf_cancel_pin_alarms(pin);
    for (uint slice = 0; slice < NUM_PWM_SLICES; slice++)
        pwm_set_enabled(slice, false);
    memset(g_out, 0, sizeof(g_out));
    memset(g_slices, 0, sizeof(g_slices));
    memset(g_sched, 0, sizeof(g_sched));
}
