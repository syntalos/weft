/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

/**
 * Weft wire protocol, shared by the firmware and libweft.
 *
 * Framing (all integers little-endian):
 *
 *   0x00  [ TYPE u8 | SEQ u8 | PAYLOAD[len] | CRC8 ]  --COBS-->  ...bytes...  0x00
 *
 * The frame body is COBS-encoded and enclosed in zero bytes, so a receiver resyncs at the next
 * zero byte after garbage. A lone 0x00 is a no-op flush byte. CRC-8/SMBUS (poly 0x07, init 0x00)
 * covers TYPE, SEQ and PAYLOAD. The transport (USB CDC-ACM) is reliable, the CRC only guards
 * against stale bytes and programming errors.
 *
 * The board only sees received data once a USB transfer ends with a short packet. A host write
 * must therefore not end on a full 64-byte packet unless more data follows. libweft appends a
 * 0x00 flush byte to such writes.
 *
 * Every request from the host is answered with exactly one reply, ACK or NACK unless noted
 * otherwise in WeftMsgType. SEQ is chosen by the host for requests and echoed in the
 * reply. Unsolicited device messages (stream data, logs) carry a rolling device counter as SEQ,
 * which only advances for messages that were sent, so a gap means a message got lost on the way.
 * Replies and unsolicited messages never share a message type.
 *
 * Versioning: IDENT_REQ, IDENT_REPLY and the leading proto_major/proto_minor bytes of the
 * IDENT_REPLY payload stay the same across protocol major versions, so a host can always check
 * compatibility before it sends anything else.
 *
 * Sessions: STREAM_START opens a session, RESET or stopping all streams closes it. If the host
 * closes the port (DTR drop) while a session is active, the board resets all pins and streams
 * like RESET does. Outside a session, opening or closing the port has no effect (e.g. when other
 * programs probe it).
 *
 * Unused pins are in their power-up state (input with the chip's default pull-down), and DOUT
 * and PWM pins start low, so output lines idle low. RESET and the reset on DTR drop return all
 * pins to the unused state.
 *
 * Device timestamps (t_*_us, exec_at_us) are microseconds since boot, from the 1 MHz hardware
 * timer (crystal-derived).
 */

#ifndef WEFT_PROTOCOL_H
#define WEFT_PROTOCOL_H

#include <assert.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WEFT_PROTO_VERSION_MAJOR 1
#define WEFT_PROTO_VERSION_MINOR 0

#define WEFT_MAX_PAYLOAD 1024

/* unencoded frame body: TYPE + SEQ + payload + CRC */
#define WEFT_RAW_LEN(payload_len) ((payload_len) + 3)
#define WEFT_MAX_RAW              WEFT_RAW_LEN(WEFT_MAX_PAYLOAD)

/* COBS overhead (one code byte, plus one per 254 bytes) and the two delimiter zeros */
#define WEFT_ENCODED_MAX(payload_len) (WEFT_RAW_LEN(payload_len) + 1 + WEFT_RAW_LEN(payload_len) / 254 + 2)
#define WEFT_MAX_FRAME                WEFT_ENCODED_MAX(WEFT_MAX_PAYLOAD)

#define WEFT_USB_VID     0x2E8A
#define WEFT_USB_PID     0x000A
#define WEFT_USB_PRODUCT "Syntalos Weft"

#if defined(_MSC_VER) && !defined(__clang__)
#error "The Weft protocol code needs GCC or Clang (on Windows: clang-cl or MinGW)"
#endif
#define WEFT_PACKED __attribute__((packed))

/* Message types, with their payload struct */
typedef enum {
    WEFT_MSG_NONE = 0x00,

    /* host -> device requests, answered with ACK or NACK unless noted otherwise */
    WEFT_MSG_IDENT_REQ = 0x01,         /* no payload, reply: IDENT_REPLY */
    WEFT_MSG_RESET = 0x02,             /* WeftMsgReset */
    WEFT_MSG_SET_PIN_MODE = 0x03,      /* WeftMsgSetPinMode, reply for PWM: PWM_CONFIG or NACK */
    WEFT_MSG_SET_ADC = 0x04,           /* WeftMsgSetAdc, reply: ADC_CONFIG or NACK */
    WEFT_MSG_WRITE_DIGITAL = 0x05,     /* WeftMsgWriteDigital */
    WEFT_MSG_WRITE_PWM = 0x06,         /* WeftMsgWritePwm, reply with freq_hz: PWM_CONFIG or NACK */
    WEFT_MSG_PULSE_DIGITAL = 0x07,     /* WeftMsgPulseDigital */
    WEFT_MSG_PULSE_PWM = 0x08,         /* WeftMsgPulsePwm */
    WEFT_MSG_READ_ANALOG_ONCE = 0x09,  /* WeftMsgReadAnalogOnce, reply: ADC_ONCE or NACK */
    WEFT_MSG_PING = 0x0A,              /* WeftMsgPing, reply: PONG or NACK */
    WEFT_MSG_STREAM_START = 0x0B,      /* WeftMsgStream */
    WEFT_MSG_STREAM_STOP = 0x0C,       /* WeftMsgStream */
    WEFT_MSG_READ_DIGITAL_ONCE = 0x0D, /* WeftMsgReadDigitalOnce, reply: DIGITAL_ONCE or NACK */
    WEFT_MSG_REBOOT_BOOTSEL = 0x0E,    /* WeftMsgReset, reboots into the USB bootloader after the ACK */

    /* device -> host replies (SEQ echoes the request) */
    WEFT_MSG_IDENT_REPLY = 0x80,  /* WeftMsgIdentReply */
    WEFT_MSG_ACK = 0x81,          /* WeftMsgAck */
    WEFT_MSG_NACK = 0x82,         /* WeftMsgNack */
    WEFT_MSG_ADC_ONCE = 0x85,     /* WeftMsgAdcOnce */
    WEFT_MSG_PONG = 0x86,         /* WeftMsgPong */
    WEFT_MSG_DIGITAL_ONCE = 0x89, /* WeftMsgDigitalOnce */
    WEFT_MSG_ADC_CONFIG = 0x8A,   /* WeftMsgAdcConfig */
    WEFT_MSG_PWM_CONFIG = 0x8B,   /* WeftMsgPwmConfig */

    /* device -> host unsolicited messages (SEQ is a rolling device counter) */
    WEFT_MSG_DIGITAL_EVENT = 0x83,  /* WeftMsgDigitalEvent */
    WEFT_MSG_ADC_BLOCK = 0x84,      /* WeftMsgAdcBlockHdr, followed by the samples */
    WEFT_MSG_LOG = 0x87,            /* WeftMsgLogHdr, followed by the text */
    WEFT_MSG_EVENT_OVERFLOW = 0x88, /* WeftMsgEventOverflow */
} WeftMsgType;

typedef enum {
    WEFT_ERROR_NONE = 0,
    WEFT_ERROR_BAD_PIN = 1,            /* pin does not exist or is reserved */
    WEFT_ERROR_BAD_MODE = 2,           /* mode unknown or not supported on this pin, or pin is no digital I/O */
    WEFT_ERROR_PIN_NOT_OUTPUT = 3,     /* pin is not configured as digital output */
    WEFT_ERROR_PIN_NOT_PWM = 4,        /* pin is not configured as PWM output */
    WEFT_ERROR_PIN_NOT_ADC = 5,        /* no ADC channel for this pin or channel number, or pin is not in AIN mode */
    WEFT_ERROR_BAD_RATE = 6,           /* ADC sampling rate out of range */
    WEFT_ERROR_PWM_SLICE_CONFLICT = 7, /* another pin on the slice runs at, or switches to, another frequency */
    WEFT_ERROR_NO_ALARM_SLOT = 8,      /* no free alarm, e.g. too many pending pulses or scheduled actions */
    WEFT_ERROR_BAD_LENGTH = 9,         /* payload length does not match the message type */
    WEFT_ERROR_UNKNOWN_TYPE = 10,      /* unknown message type */
    WEFT_ERROR_NOT_SUPPORTED = 11,     /* e.g. starting the ADC stream before SET_ADC */
    WEFT_ERROR_BUSY = 12,              /* pin or ADC is in use by the running ADC stream */
    WEFT_ERROR_BAD_VALUE = 13,         /* a payload field is out of range */
    WEFT_ERROR_LAST = WEFT_ERROR_BAD_VALUE
} WeftError;

typedef enum {
    WEFT_PIN_UNUSED = 0,       /* power-up state, input with the default pull-down */
    WEFT_PIN_DIN = 1,          /* digital input, no pull */
    WEFT_PIN_DIN_PULLUP = 2,   /* digital input with pull-up */
    WEFT_PIN_DIN_PULLDOWN = 3, /* digital input with pull-down */
    WEFT_PIN_DOUT = 4,         /* digital output */
    WEFT_PIN_AIN = 5,          /* analog input (ADC-capable pins only) */
    WEFT_PIN_PWM = 6,          /* PWM output */
    WEFT_PIN_MODE_LAST = WEFT_PIN_PWM
} WeftPinMode;

/* "no pin", e.g. for WeftMsgIdentReply.led_pin */
#define WEFT_PIN_NONE 0xFF

/* flags for WEFT_MSG_SET_PIN_MODE (inputs only) */
typedef enum {
    WEFT_PINF_REPORT_RISING = 1u << 0,
    WEFT_PINF_REPORT_FALLING = 1u << 1,
    /* emit a level snapshot when the digital stream starts, or right away if it already runs */
    WEFT_PINF_REPORT_INITIAL = 1u << 2,
} WeftPinFlags;

/*
 * Flags in WeftMsgDigitalEvent.flags.
 *
 * Inputs with more edges than the board can take are paused: their edges are not reported
 * for a while, then the input resumes on its own. An event with PAUSED marks the start of a
 * pause and carries the input's level at that time. The input resumes with an event that has
 * SNAPSHOT and RESUMED set and carries its level then. A pause that began before the digital
 * stream started is only seen by its RESUMED event.
 */
typedef enum {
    WEFT_EVF_SNAPSHOT = 1u << 0,        /* level snapshot (no edge) */
    WEFT_EVF_OVERFLOW_BEFORE = 1u << 1, /* events were lost right before this one */
    WEFT_EVF_PAUSED = 1u << 2,          /* input had too many edges and is paused from now on (no edge) */
    WEFT_EVF_RESUMED = 1u << 3,         /* set with SNAPSHOT, the paused input reports edges again */
} WeftEventFlags;

/* stream selection mask for STREAM_START / STREAM_STOP */
typedef enum {
    WEFT_STREAM_DIGITAL = 1u << 0,
    WEFT_STREAM_ADC = 1u << 1,
    WEFT_STREAM_ALL = WEFT_STREAM_DIGITAL | WEFT_STREAM_ADC
} WeftStreamMask;

typedef enum {
    WEFT_CHIP_UNKNOWN = 0,
    WEFT_CHIP_RP2040 = 1,
    WEFT_CHIP_RP2350A = 2,
    WEFT_CHIP_RP2350B = 3,
    WEFT_CHIP_LAST = WEFT_CHIP_RP2350B
} WeftChip;

typedef enum {
    WEFT_LOG_DEBUG = 0,
    WEFT_LOG_INFO = 1,
    WEFT_LOG_WARNING = 2,
    WEFT_LOG_ERROR = 3,
    WEFT_LOG_LAST = WEFT_LOG_ERROR
} WeftLogLevel;

/*
 * Host -> device payloads
 */

/*
 * Configures a pin, releasing its previous configuration (pending pulses and scheduled
 * actions are cancelled). If the request is rejected, the pin keeps its previous mode.
 * Pins sampled by the running ADC stream can not be reconfigured (BUSY).
 */
typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t mode;  /* WeftPinMode */
    uint8_t flags; /* WeftPinFlags (inputs) */
    uint8_t _pad;
    /*
     * Inputs: debounce time in µs (0 = none). Edges within this time after a reported edge
     * are ignored. If the level changed during that time, the change is reported once the
     * time has passed, stamped with the time of the last ignored edge.
     * PWM: frequency in Hz (0 = WEFT_PWM_DEFAULT_FREQ_HZ), from pwm_min_freq_hz to
     * pwm_max_freq_hz, otherwise BAD_VALUE. Answered with PWM_CONFIG.
     */
    uint32_t param;
} WeftMsgSetPinMode;

#define WEFT_PWM_DEFAULT_FREQ_HZ 1000

/*
 * Configures the ADC stream. The pins of all selected channels are switched to analog
 * input. Rejected with BUSY while the ADC stream runs. If one of the pins is reconfigured
 * afterwards, STREAM_START with the ADC stream fails with PIN_NOT_ADC.
 *
 * The board picks the period closest to period_ns that it can sample at, and answers with
 * ADC_CONFIG. Periods shorter than channels × 10⁹ / adc_max_rate ns (rounded down) are
 * rejected with BAD_RATE, as are periods the ADC can not do at all.
 */
typedef struct WEFT_PACKED {
    uint16_t channel_mask; /* channels to sample, a subset of adc_ext_channel_mask */
    /*
     * Requested samples per block over all channels (0 = about 10 ms of data). The board
     * rounds this down to whole rows and clamps it to at most WEFT_ADC_MAX_BLOCK_SAMPLES, and
     * for DMA-paced rates to at least 250 µs of data. The actual size is in each block header.
     */
    uint16_t block_samples;
    uint32_t period_ns; /* sampling period per channel in ns */
} WeftMsgSetAdc;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t level;
    uint16_t _pad;
    uint64_t exec_at_us; /* device time to execute at (0 = immediately) */
} WeftMsgWriteDigital;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t _pad;
    uint16_t duty; /* 0..65535 */
    /*
     * New slice frequency in Hz, applied together with the duty (0 = keep the current one).
     * A non-zero freq_hz is checked like in SET_PIN_MODE, and the request is then answered with
     * PWM_CONFIG. While a scheduled frequency change is pending, no other pin can become a PWM
     * output on that slice (PWM_SLICE_CONFLICT).
     */
    uint32_t freq_hz;
    uint64_t exec_at_us;
} WeftMsgWritePwm;

/*
 * When a PULSE_DIGITAL or PULSE_PWM ends, the pin returns to its value from before the pulse.
 * A pulse on a pin with a running pulse restarts the duration and keeps the value from before
 * the first pulse. WRITE_DIGITAL and WRITE_PWM end a running pulse.
 */
typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t level; /* level during the pulse */
    uint16_t _pad;
    uint32_t duration_us; /* > 0 */
    uint64_t exec_at_us;
} WeftMsgPulseDigital;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t _pad;
    uint16_t duty;        /* duty during the pulse */
    uint32_t duration_us; /* > 0 */
    uint64_t exec_at_us;
} WeftMsgPulsePwm;

/*
 * Channels in adc_ext_channel_mask can only be read if their pin is configured as analog
 * input. Of the remaining ones, the temperature sensor and VSYS can always be read, others
 * are PIN_NOT_ADC (e.g. the VSYS pin on boards whose wireless chip uses it). While the ADC
 * stream runs, a streamed channel returns its most recent streamed value (BUSY until the first
 * block is complete), and other channels are BUSY.
 */
typedef struct WEFT_PACKED {
    uint8_t channel;
} WeftMsgReadAnalogOnce;

/* pin must be a digital input or output (BAD_MODE otherwise), DIGITAL_ONCE has its current pad level */
typedef struct WEFT_PACKED {
    uint8_t pin;
} WeftMsgReadDigitalOnce;

typedef struct WEFT_PACKED {
    uint64_t t1_host_us; /* opaque host timestamp, echoed in PONG */
} WeftMsgPing;

typedef struct WEFT_PACKED {
    uint8_t mask; /* WeftStreamMask, non-zero and without unknown bits */
} WeftMsgStream;

/* RESET and REBOOT_BOOTSEL need this magic value, so a stray frame does not trigger them */
#define WEFT_RESET_MAGIC 0x54464557u /* "WEFT" */

typedef struct WEFT_PACKED {
    uint32_t magic; /* WEFT_RESET_MAGIC */
} WeftMsgReset;

/*
 * Device -> host payloads
 */

typedef struct WEFT_PACKED {
    uint8_t proto_major;
    uint8_t proto_minor;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint8_t chip; /* WeftChip */
    uint8_t gpio_count;
    uint8_t adc_channel_count; /* all channels, including the internal temperature sensor */
    /* channels on host-configurable pins, usable as analog input and for streaming */
    uint16_t adc_ext_channel_mask;
    uint16_t pwm_slices;
    uint16_t max_payload;
    uint8_t adc_base_pin; /* GPIO of ADC channel 0 */
    /* GPIO of the on-board LED or WEFT_PIN_NONE, the LED pin only accepts UNUSED, DOUT and PWM */
    uint8_t led_pin;
    uint8_t unique_id[8];
    char board[16];             /* NUL-padded board name, e.g. "pico2" */
    uint32_t sys_clock_hz;      /* for information only, the board reports its timings itself */
    uint64_t reserved_pin_mask; /* pins the board refuses to configure (BAD_PIN) */
    /*
     * Highest rate in samples per second, summed over all streamed channels, that the board
     * can stream without loss. It is limited by the ADC or by the USB link. SET_ADC rejects
     * faster streams with BAD_RATE.
     */
    uint32_t adc_max_rate;
    /* PWM frequencies the board can generate in Hz, SET_PIN_MODE and WRITE_PWM reject others with BAD_VALUE */
    uint32_t pwm_min_freq_hz;
    uint32_t pwm_max_freq_hz;
} WeftMsgIdentReply;

/*
 * Reply to SET_ADC: the sampling timing the board uses. Times are in ticks of
 * 1 / ticks_per_us µs, which the board chooses so that its periods are whole numbers of
 * ticks. In an ADC block, the sample in column c of row r is taken
 * period_ticks × r + column_ticks × c ticks after t_first_us.
 */
typedef struct WEFT_PACKED {
    uint64_t period_ticks; /* exact per-channel sampling period */
    uint32_t ticks_per_us;
    uint32_t column_ticks; /* time between the samples of two neighbouring columns of a row */
    uint32_t period_ns;    /* period_ticks rounded to whole ns, as in WeftMsgAdcBlockHdr */
} WeftMsgAdcConfig;

/*
 * Reply to SET_PIN_MODE (PWM) and WRITE_PWM with a frequency: the PWM timing the board uses
 * for the requested frequency. The period is period_ticks / ticks_per_s seconds, which the
 * board chooses so that the period is a whole number of ticks. The output is high for
 * duty × duty_steps / 65535 (rounded down) of the duty_steps steps of a period.
 */
typedef struct WEFT_PACKED {
    uint64_t ticks_per_s;
    uint32_t period_ticks; /* exact PWM period */
    uint32_t duty_steps;
} WeftMsgPwmConfig;

typedef struct WEFT_PACKED {
    uint8_t req_type;
} WeftMsgAck;

typedef struct WEFT_PACKED {
    uint8_t req_type;
    uint8_t error; /* WeftError */
} WeftMsgNack;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t level;
    uint8_t flags; /* WeftEventFlags */
    uint8_t _pad;
    uint64_t t_us;
} WeftMsgDigitalEvent;

/* followed by sample_count × uint16_t, channel-interleaved in ascending channel order */
typedef struct WEFT_PACKED {
    uint16_t channel_mask;
    uint16_t sample_count;
    uint32_t period_ns;      /* actual per-channel sampling period, rounded to whole ns */
    uint64_t t_first_us;     /* device time of the first sample row */
    uint16_t dropped_blocks; /* blocks lost since the previous transmitted block, saturates at 65535 */
    uint16_t _pad;
} WeftMsgAdcBlockHdr;

#define WEFT_ADC_MAX_BLOCK_SAMPLES ((WEFT_MAX_PAYLOAD - sizeof(WeftMsgAdcBlockHdr)) / 2)

typedef struct WEFT_PACKED {
    uint8_t channel;
    uint8_t _pad;
    uint16_t value;
    uint64_t t_us;
} WeftMsgAdcOnce;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t level;
    uint16_t _pad;
    uint64_t t_us;
} WeftMsgDigitalOnce;

typedef struct WEFT_PACKED {
    uint64_t t1_host_us;
    uint64_t t_rx_us; /* device time when the PING was fully received */
    uint64_t t_tx_us; /* device time right before the PONG was sent */
} WeftMsgPong;

/* followed by the message text (not NUL-terminated) */
typedef struct WEFT_PACKED {
    uint8_t level; /* WeftLogLevel */
} WeftMsgLogHdr;

/* digital events lost since the last EVENT_OVERFLOW (the event ring was full) */
typedef struct WEFT_PACKED {
    uint32_t lost_count;
} WeftMsgEventOverflow;

/* compile-time layout checks */
static_assert(sizeof(WeftMsgSetPinMode) == 8, "set_pin_mode size");
static_assert(sizeof(WeftMsgSetAdc) == 8, "set_adc size");
static_assert(sizeof(WeftMsgWriteDigital) == 12, "write_digital size");
static_assert(sizeof(WeftMsgWritePwm) == 16, "write_pwm size");
static_assert(sizeof(WeftMsgPulseDigital) == 16, "pulse_digital size");
static_assert(sizeof(WeftMsgPulsePwm) == 16, "pulse_pwm size");
static_assert(sizeof(WeftMsgPing) == 8, "ping size");
static_assert(sizeof(WeftMsgReset) == 4, "reset size");
static_assert(sizeof(WeftMsgIdentReply) == 64, "ident_reply size");
static_assert(sizeof(WeftMsgAdcConfig) == 20, "adc_config size");
static_assert(sizeof(WeftMsgPwmConfig) == 16, "pwm_config size");
static_assert(sizeof(WeftMsgAck) == 1, "ack size");
static_assert(sizeof(WeftMsgNack) == 2, "nack size");
static_assert(sizeof(WeftMsgDigitalEvent) == 12, "digital_event size");
static_assert(sizeof(WeftMsgAdcBlockHdr) == 20, "adc_block_hdr size");
static_assert(sizeof(WeftMsgAdcOnce) == 12, "adc_once size");
static_assert(sizeof(WeftMsgDigitalOnce) == 12, "digital_once size");
static_assert(sizeof(WeftMsgPong) == 24, "pong size");
static_assert(sizeof(WeftMsgEventOverflow) == 4, "event_overflow size");

#ifdef __cplusplus
}
#endif

#endif /* WEFT_PROTOCOL_H */
