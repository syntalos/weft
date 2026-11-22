/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

/**
 * Weft wire protocol - shared between the Pico firmware and the Syntalos weft-io module.
 *
 * Framing (all integers little-endian):
 *
 *   0x00  [ TYPE u8 | SEQ u8 | PAYLOAD[len] | CRC8 ]  --COBS-->  ...bytes...  0x00
 *
 * The frame body is COBS-encoded (Consistent Overhead Byte Stuffing) and enclosed in zero
 * bytes, so a zero byte is always a frame boundary: a receiver resyncs at the next one after
 * any garbage, and garbage can never merge into the frame that follows it. A lone 0x00 is a
 * harmless "flush" byte. CRC-8 (poly 0x07, init 0x00) covers TYPE, SEQ and PAYLOAD. The
 * transport (USB CDC-ACM) is reliable, the CRC only guards against stale bytes and
 * programming errors.
 *
 * Every request from the host is answered with exactly one reply, ACK or NACK unless noted
 * otherwise in WeftMsgType. SEQ is chosen by the host for requests and echoed in the
 * reply. Unsolicited device messages (stream data, logs) carry a rolling device counter as
 * SEQ instead; replies and unsolicited messages never share a message type, so the type alone
 * tells them apart.
 *
 * Sessions: STREAM_START opens a session, RESET or stopping all streams closes it. If the host
 * closes the port (DTR drop) while a session is active, the board resets all pins to a safe
 * state. Outside a session, opening/closing the port does nothing, so other programs probing
 * the port cannot disturb a configured board.
 *
 * Device timestamps (t_*_us, exec_at_us) are microseconds since device boot, taken from the
 * 1 MHz hardware timer, which is derived from the crystal oscillator.
 */

#ifndef WEFT_PROTOCOL_H
#define WEFT_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WEFT_PROTO_VERSION_MAJOR 1
#define WEFT_PROTO_VERSION_MINOR 0

#define WEFT_MAX_PAYLOAD 1024
/* unencoded frame body: TYPE + SEQ + payload + CRC */
#define WEFT_MAX_RAW (WEFT_MAX_PAYLOAD + 3)
/* COBS adds one byte per 254, plus the two delimiter zeros */
#define WEFT_ENCODED_MAX(payload_len) ((payload_len) + 3 + 1 + ((payload_len) + 3) / 254 + 2)
#define WEFT_MAX_FRAME                WEFT_ENCODED_MAX(WEFT_MAX_PAYLOAD)

#define WEFT_USB_VID     0x2E8A
#define WEFT_USB_PID     0x000A
#define WEFT_USB_PRODUCT "Syntalos Weft"

/* MSVC lacks GNU attributes; on Windows, use clang-cl or MinGW */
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
    WEFT_MSG_SET_PIN_MODE = 0x03,      /* WeftMsgSetPinMode */
    WEFT_MSG_SET_ADC = 0x04,           /* WeftMsgSetAdc */
    WEFT_MSG_WRITE_DIGITAL = 0x05,     /* WeftMsgWriteDigital */
    WEFT_MSG_WRITE_PWM = 0x06,         /* WeftMsgWritePwm */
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
    WEFT_ERROR_PWM_SLICE_CONFLICT = 7, /* PWM frequency differs from another pin on the same slice */
    WEFT_ERROR_NO_ALARM_SLOT = 8,      /* no free alarm, e.g. too many pending pulses or scheduled actions */
    WEFT_ERROR_BAD_LENGTH = 9,         /* payload length does not match the message type */
    WEFT_ERROR_UNKNOWN_TYPE = 10,      /* unknown message type */
    WEFT_ERROR_NOT_SUPPORTED = 11,     /* e.g. starting the ADC stream before SET_ADC */
    WEFT_ERROR_BUSY = 12,              /* pin or ADC is in use by the running ADC stream */
    WEFT_ERROR_BAD_VALUE = 13,         /* a payload field is out of range */
} WeftError;

typedef enum {
    WEFT_PIN_UNUSED = 0,
    WEFT_PIN_DIN = 1,          /* digital input, no pull */
    WEFT_PIN_DIN_PULLUP = 2,   /* digital input with pull-up */
    WEFT_PIN_DIN_PULLDOWN = 3, /* digital input with pull-down */
    WEFT_PIN_DOUT = 4,         /* digital output */
    WEFT_PIN_AIN = 5,          /* analog input (ADC-capable pins only) */
    WEFT_PIN_PWM = 6,          /* PWM output */
    WEFT_PIN_MODE_LAST = WEFT_PIN_PWM
} WeftPinMode;

/* flags for WEFT_MSG_SET_PIN_MODE (inputs only) */
typedef enum {
    WEFT_PINF_REPORT_RISING = 1u << 0,
    WEFT_PINF_REPORT_FALLING = 1u << 1,
    WEFT_PINF_REPORT_INITIAL = 1u << 2, /* emit a snapshot event right after configuration */
} WeftPinFlags;

/* flags in WeftMsgDigitalEvent.flags */
typedef enum {
    WEFT_EVF_SNAPSHOT = 1u << 0,        /* level snapshot (no edge) */
    WEFT_EVF_OVERFLOW_BEFORE = 1u << 1, /* events were lost right before this one */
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
} WeftChip;

typedef enum {
    WEFT_LOG_DEBUG = 0,
    WEFT_LOG_INFO = 1,
    WEFT_LOG_WARNING = 2,
    WEFT_LOG_ERROR = 3,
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
     * PWM: frequency in Hz (0 = 1 kHz).
     */
    uint32_t param;
} WeftMsgSetPinMode;

/*
 * Configures the ADC stream. The pins of all selected channels are switched to analog
 * input. Rejected with BUSY while the ADC stream runs.
 */
typedef struct WEFT_PACKED {
    uint16_t channel_mask;  /* channels to sample, a subset of adc_ext_channel_mask */
    uint16_t block_samples; /* samples per block (all channels), multiple of channel count; 0 = auto */
    uint32_t period_ns;     /* sampling period per channel in ns */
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
    uint16_t duty;    /* 0..65535 */
    uint32_t freq_hz; /* new slice frequency, applied together with the duty; 0 = keep */
    uint64_t exec_at_us;
} WeftMsgWritePwm;

/* A pulse on a pin with a running pulse extends it; the original level is still restored. */
typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t level; /* level during the pulse; the inverse is restored afterwards */
    uint16_t _pad;
    uint32_t duration_us; /* > 0 */
    uint64_t exec_at_us;
} WeftMsgPulseDigital;

typedef struct WEFT_PACKED {
    uint8_t pin;
    uint8_t _pad;
    uint16_t duty;        /* duty during the pulse; the duty from before is restored afterwards */
    uint32_t duration_us; /* > 0 */
    uint64_t exec_at_us;
} WeftMsgPulsePwm;

/*
 * Channels in adc_ext_channel_mask can only be read if their pin is configured as analog
 * input. The remaining ones (temperature sensor, board-internal signals like VSYS) can always
 * be read. While the ADC stream runs, the reply carries the most recent streamed value of a
 * streamed channel, and other channels are BUSY.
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

/*
 * RESET and REBOOT_BOOTSEL have drastic effects, so they carry a magic value in
 * addition to the CRC: a stray frame that happens to decode can never trigger them.
 */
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
    uint8_t _pad;
    uint8_t unique_id[8];
    char board[16]; /* NUL-padded board name, e.g. "pico2" */
    uint32_t sys_clock_hz;
    uint64_t reserved_pin_mask; /* pins the board refuses to configure (BAD_PIN) */
} WeftMsgIdentReply;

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
    uint16_t dropped_blocks; /* blocks lost since the previous transmitted block */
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
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L || defined(__cplusplus)
#ifdef __cplusplus
#define WEFT_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define WEFT_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif
WEFT_STATIC_ASSERT(sizeof(WeftMsgSetPinMode) == 8, "set_pin_mode size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgSetAdc) == 8, "set_adc size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgWriteDigital) == 12, "write_digital size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgWritePwm) == 16, "write_pwm size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgPulseDigital) == 16, "pulse_digital size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgPulsePwm) == 16, "pulse_pwm size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgPing) == 8, "ping size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgReset) == 4, "reset size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgIdentReply) == 52, "ident_reply size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgAck) == 1, "ack size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgNack) == 2, "nack size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgDigitalEvent) == 12, "digital_event size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgAdcBlockHdr) == 20, "adc_block_hdr size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgAdcOnce) == 12, "adc_once size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgDigitalOnce) == 12, "digital_once size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgPong) == 24, "pong size");
WEFT_STATIC_ASSERT(sizeof(WeftMsgEventOverflow) == 4, "event_overflow size");
#endif

#ifdef __cplusplus
}
#endif

#endif /* WEFT_PROTOCOL_H */
