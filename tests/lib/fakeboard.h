/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <deque>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include <weft/weft.h>

#include "weft-frame.h"
#include "weft-protocol.h"

/**
 * Host clock for tests; time only moves when a test (or FakeTransport) moves it.
 */
struct FakeClock {
    int64_t now{1'000'000};

    void advance(int64_t us)
    {
        now += us;
    }

    weft::HostClock hostClock()
    {
        return [this] {
            return now;
        };
    }
};

/**
 * Simulated Weft board: decodes requests with the C codec, like the firmware, and answers them.
 */
class FakeBoard
{
public:
    explicit FakeBoard(FakeClock &clock, int64_t deviceOffsetUs = 5'000'000);

    struct Request {
        uint8_t type;
        uint8_t seq;
        std::vector<uint8_t> payload;
    };

    WeftMsgIdentReply ident{};
    bool silent{false};           ///< ignore all requests
    std::set<uint8_t> rejectPins; ///< SET_PIN_MODE on these is rejected with BAD_PIN
    std::map<uint8_t, bool> levels;
    std::vector<Request> requests; ///< everything received, in order

    /** Decode bytes the host wrote, and answer each complete request unless silent is set. */
    void receive(std::span<const std::byte> data);

    bool hasOutput() const;
    std::vector<std::byte> takeOutput();
    size_t readOutput(std::span<std::byte> buffer);

    uint64_t deviceNowUs() const;

    void emit(uint8_t type, uint8_t seq, const void *payload, uint16_t len);
    void emitDigitalEvent(uint8_t pin, bool level, uint64_t tUs, uint8_t flags = 0);
    void emitAdcBlock(
        uint16_t mask,
        uint32_t periodNs,
        uint64_t tFirstUs,
        const std::vector<uint16_t> &samples,
        uint16_t dropped = 0);
    void emitLog(uint8_t level, std::string_view text);
    void emitOverflow(uint32_t lost);

    /** Received requests of @p type, in order. */
    std::vector<Request> requestsOfType(uint8_t type) const;

private:
    void handle(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len);
    void ack(uint8_t seq, uint8_t type);
    void nack(uint8_t seq, uint8_t type, uint8_t error);

    FakeClock &m_clock;
    int64_t m_offset;
    WeftDecoder m_dec;
    std::deque<std::byte> m_out;
    uint8_t m_txSeq{0};
};

/**
 * Transport to a FakeBoard. Every read takes the given latency on the fake clock, and a read
 * without data lets the whole timeout pass, so timeouts cost no real time.
 */
class FakeTransport : public weft::Transport
{
public:
    FakeTransport(FakeBoard &board, FakeClock &clock, int64_t latencyUs = 100);

    bool disconnected{false};

    weft::Result<void> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
    weft::Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override;

private:
    FakeBoard &m_board;
    FakeClock &m_clock;
    int64_t m_latencyUs;
};

/**
 * Records everything a session reports.
 */
class RecordingHandler : public weft::SessionHandler
{
public:
    struct Block {
        weft::AdcBlock info; ///< samples is not valid anymore, use the copy
        std::vector<std::vector<uint16_t>> rows;
        std::vector<uint64_t> rowTimes;
    };

    std::vector<weft::DigitalEvent> events;
    std::vector<Block> blocks;
    std::vector<uint32_t> overflows;
    std::vector<weft::Reply> replies;
    std::vector<weft::ClockSample> clockSamples;
    std::vector<std::pair<int64_t, bool>> pingExchanges;
    std::vector<std::pair<weft::LogLevel, std::string>> logs;

    void onDigitalEvent(const weft::DigitalEvent &event) override;
    void onAdcBlock(const weft::AdcBlock &block) override;
    void onEventOverflow(uint32_t lostCount) override;
    void onReply(const weft::Reply &reply) override;
    void onClockSample(const weft::ClockSample &sample) override;
    void onPingExchange(int64_t rttUs, bool accepted) override;
    void onDeviceLog(weft::LogLevel level, std::string_view text) override;
};

/**
 * Pass the session's output to the board, and the board's answer back to the session.
 */
void exchange(weft::Session &session, FakeBoard &board, weft::SessionHandler &handler);
