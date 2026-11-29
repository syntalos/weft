/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "fakeboard.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <iterator>

#include "weft-private.h"
#include "weft-adc.h"
#include "weft-pwm.h"

namespace
{

/// fill @p config with the PWM_CONFIG reply for @p freqHz (0 for the default) like the firmware, false if out of range
bool pwmConfigFor(uint32_t sysClockHz, uint32_t freqHz, WeftMsgPwmConfig &config)
{
    WeftPwmTiming t;
    if (!weft_pwm_timing_for(sysClockHz, freqHz != 0 ? freqHz : WEFT_PWM_DEFAULT_FREQ_HZ, &t))
        return false;
    config.ticks_per_s = uint64_t{sysClockHz} * 16u;
    config.period_ticks = uint32_t{t.div16} * (t.wrap + 1u);
    config.duty_steps = t.wrap + 1u;
    return true;
}

} // namespace

FakeClock::FakeClock()
{
    weft::detail::setHostClock([this] {
        return now;
    });
}

FakeClock::~FakeClock()
{
    weft::detail::setHostClock({});
}

FakeBoard::FakeBoard(FakeClock &clock)
    : m_clock(clock)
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
    ident.led_pin = 25;
    const uint8_t uid[8] = {0xE6, 0x61, 0x38, 0x52, 0x83, 0x2A, 0x9C, 0x2B};
    std::memcpy(ident.unique_id, uid, sizeof(uid));
    std::strncpy(ident.board, "pico2", sizeof(ident.board));
    ident.sys_clock_hz = 150000000;
    ident.reserved_pin_mask = (1ull << 23) | (1ull << 24) | (1ull << 29);
    ident.adc_max_rate = 350000;
    ident.pwm_min_freq_hz = weft_pwm_min_freq_hz(ident.sys_clock_hz);
    ident.pwm_max_freq_hz = weft_pwm_max_freq_hz(ident.sys_clock_hz);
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

size_t FakeBoard::firstFrameSize() const
{
    const auto body = std::ranges::find_if(m_out, [](std::byte b) {
        return b != std::byte{0};
    });
    const auto end = std::ranges::find(body, m_out.end(), std::byte{0});
    if (end == m_out.end())
        return 0;
    return static_cast<size_t>(std::distance(m_out.begin(), end)) + 1;
}

uint64_t FakeBoard::deviceNowUs() const
{
    return static_cast<uint64_t>(m_clock.now + DEVICE_OFFSET_US);
}

bool FakeBoard::level(uint8_t pin)
{
    if (const auto it = m_pulses.find(pin); it != m_pulses.end() && deviceNowUs() >= it->second.endUs) {
        levels[pin] = it->second.restore;
        m_pulses.erase(it);
    }
    return levels[pin];
}

uint8_t FakeBoard::modeOf(uint8_t pin) const
{
    return pin < m_modes.size() ? m_modes[pin] : uint8_t{WEFT_PIN_UNUSED};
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

void FakeBoard::reply(uint8_t seq, uint8_t type, uint8_t error)
{
    if (error == WEFT_ERROR_NONE)
        ack(seq, type);
    else
        nack(seq, type, error);
}

void FakeBoard::resetAll()
{
    for (auto &[pin, level] : levels) {
        if (modeOf(pin) == WEFT_PIN_DOUT)
            level = false;
    }
    m_modes.fill(WEFT_PIN_UNUSED);
    m_pulses.clear();
    m_adcMask = 0;
}

template<typename T>
bool FakeBoard::take(uint8_t seq, uint8_t type, const uint8_t *payload, uint16_t len, T &out)
{
    if (len != sizeof(T)) {
        nack(seq, type, WEFT_ERROR_BAD_LENGTH);
        return false;
    }
    std::memcpy(&out, payload, sizeof(T));
    return true;
}

uint8_t FakeBoard::checkOutput(uint8_t pin, uint8_t mode) const
{
    if (pin >= ident.gpio_count)
        return WEFT_ERROR_BAD_PIN;
    if (modeOf(pin) != mode)
        return mode == WEFT_PIN_PWM ? WEFT_ERROR_PIN_NOT_PWM : WEFT_ERROR_PIN_NOT_OUTPUT;
    return WEFT_ERROR_NONE;
}

void FakeBoard::handle(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len)
{
    switch (type) {
    case WEFT_MSG_IDENT_REQ:
        emit(WEFT_MSG_IDENT_REPLY, seq, &ident, sizeof(ident));
        return;

    case WEFT_MSG_RESET:
    case WEFT_MSG_REBOOT_BOOTSEL: {
        WeftMsgReset m;
        if (!take(seq, type, payload, len, m))
            return;
        if (m.magic != WEFT_RESET_MAGIC) {
            nack(seq, type, WEFT_ERROR_BAD_VALUE);
            return;
        }
        resetAll();
        ack(seq, type);
        return;
    }

    case WEFT_MSG_SET_PIN_MODE: {
        WeftMsgSetPinMode m;
        if (!take(seq, type, payload, len, m))
            return;
        const bool hasAdc = m.pin >= ident.adc_base_pin
                            && ((ident.adc_ext_channel_mask >> (m.pin - ident.adc_base_pin)) & 1u);
        WeftMsgPwmConfig pwm{};
        if (m.pin >= ident.gpio_count || rejectPins.contains(m.pin) || ((ident.reserved_pin_mask >> m.pin) & 1u))
            nack(seq, type, WEFT_ERROR_BAD_PIN);
        else if (m.mode > WEFT_PIN_MODE_LAST)
            nack(seq, type, WEFT_ERROR_BAD_MODE);
        else if (m.mode == WEFT_PIN_AIN && !hasAdc)
            nack(seq, type, WEFT_ERROR_PIN_NOT_ADC);
        else if (m.mode == WEFT_PIN_PWM && !pwmConfigFor(ident.sys_clock_hz, m.param, pwm))
            nack(seq, type, WEFT_ERROR_BAD_VALUE);
        else {
            m_modes[m.pin] = m.mode;
            m_pulses.erase(m.pin);
            if (m.mode == WEFT_PIN_DOUT)
                levels[m.pin] = false; // outputs start low
            if (m.mode == WEFT_PIN_PWM)
                emit(WEFT_MSG_PWM_CONFIG, seq, &pwm, sizeof(pwm));
            else
                ack(seq, type);
        }
        return;
    }

    case WEFT_MSG_SET_ADC: {
        WeftMsgSetAdc m;
        if (!take(seq, type, payload, len, m))
            return;
        const auto nchan = static_cast<unsigned>(std::popcount(m.channel_mask));
        WeftAdcTiming t;
        const bool possible = weft_adc_timing_for(m.period_ns, nchan, &t);
        if (m.channel_mask == 0 || (m.channel_mask & ~ident.adc_ext_channel_mask) != 0) {
            nack(seq, type, WEFT_ERROR_PIN_NOT_ADC);
        } else if (m.period_ns < uint64_t{nchan} * 1'000'000'000u / ident.adc_max_rate || !possible) {
            nack(seq, type, WEFT_ERROR_BAD_RATE);
        } else {
            for (unsigned ch = 0; ch < 16; ch++) {
                if ((m.channel_mask >> ch) & 1u)
                    m_modes[ident.adc_base_pin + ch] = WEFT_PIN_AIN;
            }
            m_adcMask = m.channel_mask;
            WeftMsgAdcConfig r{};
            r.period_ticks = t.period_ticks;
            r.ticks_per_us = WEFT_ADC_TICKS_PER_US;
            r.column_ticks = t.column_ticks;
            r.period_ns = t.period_ns;
            emit(WEFT_MSG_ADC_CONFIG, seq, &r, sizeof(r));
        }
        return;
    }

    case WEFT_MSG_WRITE_DIGITAL: {
        WeftMsgWriteDigital m;
        if (!take(seq, type, payload, len, m))
            return;
        const uint8_t err = checkOutput(m.pin, WEFT_PIN_DOUT);
        if (err == WEFT_ERROR_NONE) {
            m_pulses.erase(m.pin);
            levels[m.pin] = m.level != 0;
        }
        reply(seq, type, err);
        return;
    }

    case WEFT_MSG_PULSE_DIGITAL: {
        WeftMsgPulseDigital m;
        if (!take(seq, type, payload, len, m))
            return;
        uint8_t err = checkOutput(m.pin, WEFT_PIN_DOUT);
        if (err == WEFT_ERROR_NONE && m.duration_us == 0)
            err = WEFT_ERROR_BAD_VALUE;
        if (err == WEFT_ERROR_NONE) {
            // a retrigger restarts the running pulse, but keeps the level from before the first one
            const bool current = level(m.pin);
            const bool restore = m_pulses.contains(m.pin) ? m_pulses[m.pin].restore : current;
            m_pulses[m.pin] = Pulse{.endUs = deviceNowUs() + m.duration_us, .restore = restore};
            levels[m.pin] = m.level != 0;
        }
        reply(seq, type, err);
        return;
    }

    case WEFT_MSG_WRITE_PWM: {
        WeftMsgWritePwm m;
        if (!take(seq, type, payload, len, m))
            return;
        uint8_t err = checkOutput(m.pin, WEFT_PIN_PWM);
        WeftMsgPwmConfig pwm{};
        if (err == WEFT_ERROR_NONE && m.freq_hz != 0 && !pwmConfigFor(ident.sys_clock_hz, m.freq_hz, pwm))
            err = WEFT_ERROR_BAD_VALUE;
        if (err == WEFT_ERROR_NONE && m.freq_hz != 0)
            emit(WEFT_MSG_PWM_CONFIG, seq, &pwm, sizeof(pwm));
        else
            reply(seq, type, err);
        return;
    }

    case WEFT_MSG_PULSE_PWM: {
        WeftMsgPulsePwm m;
        if (!take(seq, type, payload, len, m))
            return;
        uint8_t err = checkOutput(m.pin, WEFT_PIN_PWM);
        if (err == WEFT_ERROR_NONE && m.duration_us == 0)
            err = WEFT_ERROR_BAD_VALUE;
        reply(seq, type, err);
        return;
    }

    case WEFT_MSG_READ_DIGITAL_ONCE: {
        WeftMsgReadDigitalOnce m;
        if (!take(seq, type, payload, len, m))
            return;
        const uint8_t mode = modeOf(m.pin);
        if (m.pin >= ident.gpio_count) {
            nack(seq, type, WEFT_ERROR_BAD_PIN);
        } else if (
            mode != WEFT_PIN_DOUT && mode != WEFT_PIN_DIN && mode != WEFT_PIN_DIN_PULLUP
            && mode != WEFT_PIN_DIN_PULLDOWN) {
            nack(seq, type, WEFT_ERROR_BAD_MODE);
        } else {
            WeftMsgDigitalOnce r{};
            r.pin = m.pin;
            r.level = level(m.pin) ? 1 : 0;
            r.t_us = deviceNowUs();
            emit(WEFT_MSG_DIGITAL_ONCE, seq, &r, sizeof(r));
        }
        return;
    }

    case WEFT_MSG_READ_ANALOG_ONCE: {
        WeftMsgReadAnalogOnce m;
        if (!take(seq, type, payload, len, m))
            return;
        WeftMsgAdcOnce r{};
        r.channel = m.channel;
        r.value = 1234;
        r.t_us = deviceNowUs();
        emit(WEFT_MSG_ADC_ONCE, seq, &r, sizeof(r));
        return;
    }

    case WEFT_MSG_PING: {
        WeftMsgPing ping;
        if (!take(seq, type, payload, len, ping))
            return;
        WeftMsgPong pong{};
        pong.t1_host_us = ping.t1_host_us;
        pong.t_rx_us = deviceNowUs();
        m_clock.advance(PONG_TURNAROUND_US);
        pong.t_tx_us = deviceNowUs();
        emit(WEFT_MSG_PONG, seq, &pong, sizeof(pong));
        return;
    }

    case WEFT_MSG_STREAM_START:
    case WEFT_MSG_STREAM_STOP: {
        WeftMsgStream m;
        if (!take(seq, type, payload, len, m))
            return;
        uint8_t err = WEFT_ERROR_NONE;
        if (m.mask == 0 || (m.mask & ~WEFT_STREAM_ALL) != 0) {
            err = WEFT_ERROR_BAD_VALUE;
        } else if (type == WEFT_MSG_STREAM_START && (m.mask & WEFT_STREAM_ADC)) {
            if (m_adcMask == 0)
                err = WEFT_ERROR_NOT_SUPPORTED;
            for (unsigned ch = 0; ch < 16; ch++) {
                if (((m_adcMask >> ch) & 1u) && modeOf(ident.adc_base_pin + ch) != WEFT_PIN_AIN)
                    err = WEFT_ERROR_PIN_NOT_ADC;
            }
        }
        reply(seq, type, err);
        return;
    }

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

static std::unexpected<weft::Error> disconnectedError()
{
    return std::unexpected(weft::Error{.kind = weft::ErrorKind::Disconnected, .message = "gone"});
}

weft::Result<size_t> FakeTransport::write(std::span<const std::byte> data, std::chrono::milliseconds timeout)
{
    if (disconnected)
        return disconnectedError();
    const size_t n = std::min({data.size(), writeBudget, maxWriteSize});
    if (n == 0) {
        m_clock.advance(std::chrono::duration_cast<std::chrono::microseconds>(timeout).count());
        return 0;
    }
    if (writeBudget != std::numeric_limits<size_t>::max())
        writeBudget -= n;
    m_clock.advance(m_latencyUs / 2);
    m_board.receive(data.first(n));
    return n;
}

weft::Result<size_t> FakeTransport::read(std::span<std::byte> buffer, std::chrono::milliseconds timeout)
{
    if (disconnected)
        return disconnectedError();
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
    for (size_t r = 0; r < block.rowCount(); r++) {
        std::vector<uint16_t> row;
        for (unsigned c = 0; c < block.channelCount(); c++)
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

void RecordingHandler::onPingExchange(const weft::ClockSample &sample, bool accepted)
{
    pingExchanges.push_back({sample, accepted});
}

void RecordingHandler::onDeviceLog(weft::LogLevel level, std::string_view text)
{
    logs.emplace_back(level, std::string(text));
}

void transmit(weft::Session &session, FakeBoard &board)
{
    const auto out = session.pendingOutput();
    board.receive(out);
    session.consumeOutput(out.size());
}

void exchange(weft::Session &session, FakeBoard &board, weft::SessionHandler &handler)
{
    transmit(session, board);
    const auto answer = board.takeOutput();
    session.receive(answer, handler);
}
