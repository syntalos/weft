/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "fakeboard.h"

#include <algorithm>
#include <bit>
#include <cstring>

#include "weft-adc.h"

FakeBoard::FakeBoard(FakeClock &clock, int64_t deviceOffsetUs)
    : m_clock(clock),
      m_offset(deviceOffsetUs)
{
    weft_decoder_init(&m_dec);

    // a Pico 2, as the firmware describes it
    ident.proto_major = WEFT_PROTO_VERSION_MAJOR;
    ident.proto_minor = WEFT_PROTO_VERSION_MINOR;
    ident.fw_major = 0;
    ident.fw_minor = 1;
    ident.fw_patch = 0;
    ident.chip = WEFT_CHIP_RP2350A;
    ident.gpio_count = 30;
    ident.adc_channel_count = 5;
    ident.adc_ext_channel_mask = 0x7;
    ident.pwm_slices = 12;
    ident.max_payload = WEFT_MAX_PAYLOAD;
    ident.adc_base_pin = 26;
    const uint8_t uid[8] = {0xE6, 0x61, 0x38, 0x52, 0x83, 0x2A, 0x9C, 0x2B};
    std::memcpy(ident.unique_id, uid, sizeof(uid));
    std::strncpy(ident.board, "pico2", sizeof(ident.board));
    ident.sys_clock_hz = 150000000;
    ident.reserved_pin_mask = (1ull << 23) | (1ull << 24) | (1ull << 29);
}

void FakeBoard::receive(std::span<const std::byte> data)
{
    for (const auto b : data) {
        if (weft_decoder_push(&m_dec, static_cast<uint8_t>(b))) {
            requests.push_back(
                Request{m_dec.type, m_dec.seq, std::vector<uint8_t>(m_dec.payload, m_dec.payload + m_dec.len)});
            if (!silent)
                handle(m_dec.type, m_dec.seq, m_dec.payload, m_dec.len);
        }
    }
}

bool FakeBoard::hasOutput() const
{
    return !m_out.empty();
}

std::vector<std::byte> FakeBoard::takeOutput()
{
    std::vector<std::byte> result(m_out.begin(), m_out.end());
    m_out.clear();
    return result;
}

size_t FakeBoard::readOutput(std::span<std::byte> buffer)
{
    const size_t n = std::min(buffer.size(), m_out.size());
    std::copy_n(m_out.begin(), n, buffer.begin());
    m_out.erase(m_out.begin(), m_out.begin() + static_cast<std::ptrdiff_t>(n));
    return n;
}

uint64_t FakeBoard::deviceNowUs() const
{
    return static_cast<uint64_t>(m_clock.now + m_offset);
}

void FakeBoard::emit(uint8_t type, uint8_t seq, const void *payload, uint16_t len)
{
    std::vector<uint8_t> frame(WEFT_ENCODED_MAX(len));
    const size_t n = weft_frame_encode(frame.data(), frame.size(), type, seq, payload, len);
    for (size_t i = 0; i < n; i++)
        m_out.push_back(static_cast<std::byte>(frame[i]));
}

void FakeBoard::emitDigitalEvent(uint8_t pin, bool level, uint64_t tUs, uint8_t flags)
{
    WeftMsgDigitalEvent m{};
    m.pin = pin;
    m.level = level ? 1 : 0;
    m.flags = flags;
    m.t_us = tUs;
    emit(WEFT_MSG_DIGITAL_EVENT, m_txSeq++, &m, sizeof(m));
}

void FakeBoard::emitAdcBlock(
    uint16_t mask,
    uint32_t periodNs,
    uint64_t tFirstUs,
    const std::vector<uint16_t> &samples,
    uint16_t dropped)
{
    WeftMsgAdcBlockHdr h{};
    h.channel_mask = mask;
    h.sample_count = static_cast<uint16_t>(samples.size());
    h.period_ns = periodNs;
    h.t_first_us = tFirstUs;
    h.dropped_blocks = dropped;
    std::vector<uint8_t> payload(sizeof(h) + samples.size() * sizeof(uint16_t));
    std::memcpy(payload.data(), &h, sizeof(h));
    std::memcpy(payload.data() + sizeof(h), samples.data(), samples.size() * sizeof(uint16_t));
    emit(WEFT_MSG_ADC_BLOCK, m_txSeq++, payload.data(), static_cast<uint16_t>(payload.size()));
}

void FakeBoard::emitLog(uint8_t level, std::string_view text)
{
    std::vector<uint8_t> payload(1 + text.size());
    payload[0] = level;
    std::memcpy(payload.data() + 1, text.data(), text.size());
    emit(WEFT_MSG_LOG, m_txSeq++, payload.data(), static_cast<uint16_t>(payload.size()));
}

void FakeBoard::emitOverflow(uint32_t lost)
{
    const WeftMsgEventOverflow m{lost};
    emit(WEFT_MSG_EVENT_OVERFLOW, m_txSeq++, &m, sizeof(m));
}

std::vector<FakeBoard::Request> FakeBoard::requestsOfType(uint8_t type) const
{
    std::vector<Request> result;
    std::ranges::copy_if(requests, std::back_inserter(result), [type](const Request &r) {
        return r.type == type;
    });
    return result;
}

void FakeBoard::ack(uint8_t seq, uint8_t type)
{
    const WeftMsgAck m{type};
    emit(WEFT_MSG_ACK, seq, &m, sizeof(m));
}

void FakeBoard::nack(uint8_t seq, uint8_t type, uint8_t error)
{
    const WeftMsgNack m{type, error};
    emit(WEFT_MSG_NACK, seq, &m, sizeof(m));
}

void FakeBoard::handle(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len)
{
    switch (type) {
    case WEFT_MSG_IDENT_REQ:
        emit(WEFT_MSG_IDENT_REPLY, seq, &ident, sizeof(ident));
        return;

    case WEFT_MSG_RESET: {
        WeftMsgReset m{};
        std::memcpy(&m, payload, std::min<size_t>(len, sizeof(m)));
        if (len != sizeof(m) || m.magic != WEFT_RESET_MAGIC)
            nack(seq, type, WEFT_ERROR_BAD_VALUE);
        else
            ack(seq, type);
        return;
    }

    case WEFT_MSG_SET_PIN_MODE: {
        WeftMsgSetPinMode m{};
        std::memcpy(&m, payload, std::min<size_t>(len, sizeof(m)));
        if (rejectPins.contains(m.pin) || ((ident.reserved_pin_mask >> m.pin) & 1u))
            nack(seq, type, WEFT_ERROR_BAD_PIN);
        else
            ack(seq, type);
        return;
    }

    case WEFT_MSG_SET_ADC: {
        WeftMsgSetAdc m{};
        std::memcpy(&m, payload, std::min<size_t>(len, sizeof(m)));
        const auto t = weft_adc_timing_for(m.period_ns, static_cast<unsigned>(std::popcount(m.channel_mask)));
        if (!t.valid)
            nack(seq, type, WEFT_ERROR_BAD_RATE);
        else
            ack(seq, type);
        return;
    }

    case WEFT_MSG_READ_DIGITAL_ONCE: {
        WeftMsgDigitalOnce r{};
        r.pin = payload[0];
        r.level = levels[r.pin] ? 1 : 0;
        r.t_us = deviceNowUs();
        emit(WEFT_MSG_DIGITAL_ONCE, seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_READ_ANALOG_ONCE: {
        WeftMsgAdcOnce r{};
        r.channel = payload[0];
        r.value = 1234;
        r.t_us = deviceNowUs();
        emit(WEFT_MSG_ADC_ONCE, seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_PING: {
        WeftMsgPing ping{};
        std::memcpy(&ping, payload, std::min<size_t>(len, sizeof(ping)));
        WeftMsgPong pong{};
        pong.t1_host_us = ping.t1_host_us;
        pong.t_rx_us = deviceNowUs();
        pong.t_tx_us = deviceNowUs() + 2;
        emit(WEFT_MSG_PONG, seq, &pong, sizeof(pong));
        return;
    }

    case WEFT_MSG_WRITE_DIGITAL:
    case WEFT_MSG_WRITE_PWM:
    case WEFT_MSG_PULSE_DIGITAL:
    case WEFT_MSG_PULSE_PWM:
    case WEFT_MSG_STREAM_START:
    case WEFT_MSG_STREAM_STOP:
    case WEFT_MSG_REBOOT_BOOTSEL:
        ack(seq, type);
        return;

    default:
        nack(seq, type, WEFT_ERROR_UNKNOWN_TYPE);
        return;
    }
}

FakeTransport::FakeTransport(FakeBoard &board, FakeClock &clock, int64_t latencyUs)
    : m_board(board),
      m_clock(clock),
      m_latencyUs(latencyUs)
{
}

weft::Result<void> FakeTransport::write(std::span<const std::byte> data, std::chrono::milliseconds)
{
    if (disconnected)
        return std::unexpected(weft::Error{.kind = weft::ErrorKind::Disconnected, .message = "gone"});
    m_clock.advance(m_latencyUs / 2);
    m_board.receive(data);
    return {};
}

weft::Result<size_t> FakeTransport::read(std::span<std::byte> buffer, std::chrono::milliseconds timeout)
{
    if (disconnected)
        return std::unexpected(weft::Error{.kind = weft::ErrorKind::Disconnected, .message = "gone"});
    if (!m_board.hasOutput()) {
        m_clock.advance(std::chrono::duration_cast<std::chrono::microseconds>(timeout).count());
        return 0;
    }
    m_clock.advance(m_latencyUs / 2);
    return m_board.readOutput(buffer);
}

void RecordingHandler::onDigitalEvent(const weft::DigitalEvent &event)
{
    events.push_back(event);
}

void RecordingHandler::onAdcBlock(const weft::AdcBlock &block)
{
    Block b;
    b.info = block;
    b.info.samples = {};
    for (size_t r = 0; r < block.rowCount; r++) {
        std::vector<uint16_t> row;
        for (unsigned c = 0; c < block.channelCount; c++)
            row.push_back(block.sample(r, c));
        b.rows.push_back(std::move(row));
        b.rowTimes.push_back(block.rowTimeUs(r));
    }
    blocks.push_back(std::move(b));
}

void RecordingHandler::onEventOverflow(uint32_t lostCount)
{
    overflows.push_back(lostCount);
}

void RecordingHandler::onReply(const weft::Reply &reply)
{
    replies.push_back(reply);
}

void RecordingHandler::onClockSample(const weft::ClockSample &sample)
{
    clockSamples.push_back(sample);
}

void RecordingHandler::onPingExchange(int64_t rttUs, bool accepted)
{
    pingExchanges.emplace_back(rttUs, accepted);
}

void RecordingHandler::onDeviceLog(weft::LogLevel level, std::string_view text)
{
    logs.emplace_back(level, std::string(text));
}

void exchange(weft::Session &session, FakeBoard &board, weft::SessionHandler &handler)
{
    const auto out = session.pendingOutput();
    board.receive(out);
    session.consumeOutput(out.size());
    const auto answer = board.takeOutput();
    session.receive(answer, handler);
}
