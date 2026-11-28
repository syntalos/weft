/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * Unit tests for the frame codec (COBS, CRC-8).
 */

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "weft-frame.h"
#include "weft-protocol.h"

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        g_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            g_failures++;                                                                                              \
            fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                                   \
        }                                                                                                              \
    } while (0)

#define CHECK_EQ(a, b) CHECK((a) == (b))

static void
test_crc8_known_vectors(void)
{
    CHECK_EQ(weft_crc8("123456789", 9), 0xF4); /* CRC-8/SMBUS check value */
    CHECK_EQ(weft_crc8("", 0), 0x00);
    const uint8_t zero = 0, one = 1;
    CHECK_EQ(weft_crc8(&zero, 1), 0x00);
    CHECK_EQ(weft_crc8(&one, 1), 0x07);
}

static void
test_cobs_primitives(void)
{
    uint8_t out[16], dec[16];
    size_t dec_len = 0;

    const uint8_t in1[] = {0x00};
    CHECK_EQ(weft_cobs_encode(out, sizeof(out), in1, 1), 2u);
    CHECK_EQ(out[0], 0x01);
    CHECK_EQ(out[1], 0x01);

    const uint8_t in2[] = {0x11, 0x22, 0x00, 0x33};
    const uint8_t expect2[] = {0x03, 0x11, 0x22, 0x02, 0x33};
    CHECK_EQ(weft_cobs_encode(out, sizeof(out), in2, 4), 5u);
    CHECK_EQ(memcmp(out, expect2, 5), 0);
    CHECK(weft_cobs_decode(out, 5, dec, sizeof(dec), &dec_len));
    CHECK_EQ(dec_len, 4u);
    CHECK_EQ(memcmp(dec, in2, 4), 0);

    /* 254 non-zero bytes: exactly one full block, no phantom zero, no extra code byte */
    static uint8_t run[254], enc[300], back[300];
    memset(run, 0xAA, sizeof(run));
    const size_t enc_len = weft_cobs_encode(enc, sizeof(enc), run, sizeof(run));
    CHECK_EQ(enc_len, 255u);
    CHECK_EQ(enc[0], 0xFF);
    CHECK(weft_cobs_decode(enc, enc_len, back, sizeof(back), &dec_len));
    CHECK_EQ(dec_len, 254u);
    CHECK_EQ(memcmp(back, run, 254), 0);

    /* 255 non-zero bytes: full block plus one more */
    static uint8_t run2[255];
    memset(run2, 0xBB, sizeof(run2));
    const size_t enc_len2 = weft_cobs_encode(enc, sizeof(enc), run2, sizeof(run2));
    CHECK_EQ(enc_len2, 257u);
    CHECK(weft_cobs_decode(enc, enc_len2, back, sizeof(back), &dec_len));
    CHECK_EQ(dec_len, 255u);
    CHECK_EQ(memcmp(back, run2, 255), 0);

    /* malformed: a code byte pointing past the end, and a zero inside a block */
    const uint8_t bad1[] = {0x05, 0x01};
    CHECK(!weft_cobs_decode(bad1, 2, dec, sizeof(dec), &dec_len));
    const uint8_t bad2[] = {0x03, 0x00, 0x01};
    CHECK(!weft_cobs_decode(bad2, 3, dec, sizeof(dec), &dec_len));
    /* too small output buffer */
    CHECK_EQ(weft_cobs_encode(out, 2, in2, 4), 0u);
}

static bool
push_all(WeftDecoder *d, const uint8_t *frame, size_t n)
{
    bool done = false;
    for (size_t i = 0; i < n; i++) {
        const bool r = weft_decoder_push(d, frame[i]);
        if (r && i != n - 1)
            return false; /* completed early */
        done = r;
    }
    return done;
}

static void
test_encode_decode_round_trip(void)
{
    static WeftDecoder dec;
    static uint8_t frame[WEFT_MAX_FRAME];
    weft_decoder_init(&dec);

    /* empty payload */
    size_t n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_IDENT_REQ, 7, NULL, 0);
    CHECK(n >= 5 && n <= WEFT_ENCODED_MAX(0));
    CHECK_EQ(frame[0], 0);     /* leading delimiter */
    CHECK_EQ(frame[n - 1], 0); /* trailing delimiter */
    for (size_t i = 1; i < n - 1; i++)
        CHECK(frame[i] != 0);
    CHECK(push_all(&dec, frame, n));
    CHECK_EQ(dec.type, WEFT_MSG_IDENT_REQ);
    CHECK_EQ(dec.seq, 7);
    CHECK_EQ(dec.len, 0);

    /* structured payload with plenty of zero bytes */
    const WeftMsgPong pong = {0x1122334455667788ull, 1000, 1003};
    n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_PONG, 200, &pong, sizeof(pong));
    CHECK(n > sizeof(pong) + 3 && n <= WEFT_ENCODED_MAX(sizeof(pong)));
    CHECK(push_all(&dec, frame, n));
    CHECK_EQ(dec.type, WEFT_MSG_PONG);
    CHECK_EQ(dec.seq, 200);
    CHECK_EQ(dec.len, sizeof(pong));
    WeftMsgPong back;
    memcpy(&back, dec.payload, sizeof(back));
    CHECK_EQ(back.t1_host_us, pong.t1_host_us);
    CHECK_EQ(back.t_rx_us, pong.t_rx_us);
    CHECK_EQ(back.t_tx_us, pong.t_tx_us);

    /* maximum payload, all zeros (most COBS blocks) */
    static uint8_t zeros[WEFT_MAX_PAYLOAD];
    memset(zeros, 0, sizeof(zeros));
    n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_ADC_BLOCK, 1, zeros, sizeof(zeros));
    CHECK(n > 0 && n <= WEFT_ENCODED_MAX(WEFT_MAX_PAYLOAD));
    CHECK(push_all(&dec, frame, n));
    CHECK_EQ(dec.len, WEFT_MAX_PAYLOAD);
    CHECK_EQ(memcmp(dec.payload, zeros, sizeof(zeros)), 0);

    /* maximum payload without zeros (worst case for COBS overhead) */
    static uint8_t big[WEFT_MAX_PAYLOAD];
    for (size_t i = 0; i < sizeof(big); i++)
        big[i] = (uint8_t)((i * 7 + 3) | 1);
    n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_ADC_BLOCK, 2, big, sizeof(big));
    CHECK(n > 0 && n <= WEFT_ENCODED_MAX(WEFT_MAX_PAYLOAD));
    CHECK(push_all(&dec, frame, n));
    CHECK_EQ(dec.len, WEFT_MAX_PAYLOAD);
    CHECK_EQ(memcmp(dec.payload, big, sizeof(big)), 0);

    CHECK_EQ(dec.crc_errors, 0u);
    CHECK_EQ(dec.framing_errors, 0u);
}

static void
test_oversize_rejected(void)
{
    static uint8_t frame[WEFT_MAX_FRAME + 16];
    static uint8_t too_big[WEFT_MAX_PAYLOAD + 1];
    CHECK_EQ(weft_frame_encode(frame, sizeof(frame), 1, 1, too_big, sizeof(too_big)), 0u);
    CHECK_EQ(weft_frame_encode(frame, 4, 1, 1, NULL, 0), 0u); /* output too small */

    /* an over-long run of non-zero bytes is dropped at the next delimiter */
    static WeftDecoder dec;
    weft_decoder_init(&dec);
    for (int i = 0; i < WEFT_MAX_FRAME + 100; i++)
        CHECK(!weft_decoder_push(&dec, 0x55));
    CHECK(!weft_decoder_push(&dec, 0x00));
    CHECK_EQ(dec.framing_errors, 1u);

    /* and the decoder is immediately usable again */
    const WeftMsgAck ack = {WEFT_MSG_RESET};
    const size_t n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_ACK, 1, &ack, sizeof(ack));
    CHECK(push_all(&dec, frame, n));
    CHECK_EQ(dec.type, WEFT_MSG_ACK);
}

static void
test_resync_after_garbage(void)
{
    static WeftDecoder dec;
    static uint8_t frame[WEFT_MAX_FRAME];
    static uint8_t stream[3 * WEFT_MAX_FRAME];
    weft_decoder_init(&dec);

    const WeftMsgAck ack = {WEFT_MSG_RESET};
    const size_t n = weft_frame_encode(frame, sizeof(frame), WEFT_MSG_ACK, 5, &ack, sizeof(ack));

    /* garbage (text without delimiter, stray zeros, a partial frame),
     * a copy with a corrupt CRC, then the good frame */
    const uint8_t garbage[] = {'A', 'T', '\r', '\n', 0x00, 0x42, 0x00, 0x03, 0x11, 'X', 'Y'};
    size_t len = 0;
    memcpy(&stream[len], garbage, sizeof(garbage));
    len += sizeof(garbage);
    memcpy(&stream[len], frame, n);
    stream[len + n - 2] ^= 0x55; /* corrupt the last body byte (CRC) of the first copy */
    if (stream[len + n - 2] == 0)
        stream[len + n - 2] = 0x01;
    len += n;
    memcpy(&stream[len], frame, n);
    len += n;

    int found = 0;
    for (size_t i = 0; i < len; i++) {
        if (weft_decoder_push(&dec, stream[i])) {
            found++;
            CHECK_EQ(dec.type, WEFT_MSG_ACK);
            CHECK_EQ(dec.seq, 5);
        }
    }
    CHECK_EQ(found, 1);
    CHECK(dec.crc_errors + dec.framing_errors >= 2);
}

static void
test_randomized_stream(void)
{
    static WeftDecoder dec;
    static uint8_t frame[WEFT_MAX_FRAME];
    static uint8_t payload[WEFT_MAX_PAYLOAD];
    weft_decoder_init(&dec);
    srand(42);

    for (int iter = 0; iter < 5000; iter++) {
        const uint16_t len = (rand() % 10 == 0) ? (uint16_t)(rand() % (WEFT_MAX_PAYLOAD + 1)) : (uint16_t)(rand() % 48);
        const uint8_t type = (uint8_t)rand();
        const uint8_t seq = (uint8_t)rand();
        for (uint16_t i = 0; i < len; i++)
            payload[i] = (rand() % 3 == 0) ? 0 : (uint8_t)rand();

        /* garbage before the frame, sometimes without a delimiter of its own */
        if (rand() % 4 == 0) {
            const int g = rand() % 40;
            for (int i = 0; i < g; i++)
                weft_decoder_push(&dec, (uint8_t)rand());
        }

        const size_t n = weft_frame_encode(frame, sizeof(frame), type, seq, payload, len);
        CHECK(n > 0 && n <= (size_t)WEFT_ENCODED_MAX(len));
        const bool got = push_all(&dec, frame, n) && dec.type == type && dec.seq == seq && dec.len == len
                         && memcmp(dec.payload, payload, len) == 0;
        if (!got) {
            g_failures++;
            fprintf(stderr, "frame lost in iteration %d (len %u)\n", iter, len);
            return;
        }
    }
    g_checks++;
}

int
main(void)
{
    test_crc8_known_vectors();
    test_cobs_primitives();
    test_encode_decode_round_trip();
    test_oversize_rejected();
    test_resync_after_garbage();
    test_randomized_stream();

    if (g_failures) {
        fprintf(stderr, "FAILED: %d of %d checks\n", g_failures, g_checks);
        return 1;
    }
    printf("ok: %d checks passed\n", g_checks);
    return 0;
}
