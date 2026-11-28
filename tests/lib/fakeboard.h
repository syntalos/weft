/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <string>
#include <vector>

#include <weft/weft.h>

#include "weft-frame.h"
#include "weft-protocol.h"

/**
 * Host clock for tests, which only moves on advance().
 * libweft reads it in place of its own host clock while the FakeClock exists.
 */
class FakeClock
{
public:
    FakeClock();
    ~FakeClock();
    FakeClock(const FakeClock &) = delete;
    FakeClock &operator=(const FakeClock &) = delete;

    int64_t now{1'000'000};

    void advance(int64_t us)
    {
        now += us;
    }
};

/**
 * Simulated Weft board that decodes requests with the C codec, like the firmware, and answers them.
 * exec_at_us is ignored, every request is executed right away.
 */
class FakeBoard
{
public:
    /// device clock minus host clock
    static constexpr int64_t DEVICE_OFFSET_US = 5'000'000;
    /// time the board takes to answer a ping
    static constexpr int64_t PONG_TURNAROUND_US = 2;

    explicit FakeBoard(FakeClock &clock);

    struct Request {
        uint8_t type;
        uint8_t seq;
        std::vector<uint8_t> payload;
    };

    WeftMsgIdentReply ident{};
    bool silent{false};             ///< record requests, but never answer them
    std::set<uint8_t> rejectPins;   ///< SET_PIN_MODE on these is rejected with BAD_PIN
    std::map<uint8_t, bool> levels; ///< pad levels, set by the test for inputs and by the FakeBoard for outputs
    std::vector<Request> requests;  ///< every decoded request, in order

    /** Decode bytes the host wrote, and answer each complete request unless silent is set. */
    void receive(std::span<const std::byte> data);

    bool hasOutput() const;
    std::vector<std::byte> takeOutput();
    size_t readOutput(std::span<std::byte> buffer);
    /** Bytes up to the end of the first complete frame in the output, 0 if there is none. */
    size_t firstFrameSize() const;

    uint64_t deviceNowUs() const;

    /** Level of @p pin right now. A pulse on @p pin that has ended restores the level from before it. */
    bool level(uint8_t pin);

    uint8_t modeOf(uint8_t pin) const;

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

    /** Skip sequence numbers of unsolicited messages, as if they got lost on the way. */
    void skipStreamSeq(uint8_t count)
    {
        m_txSeq = static_cast<uint8_t>(m_txSeq + count);
    }

    /** Received requests of @p type, in order. */
    std::vector<Request> requestsOfType(uint8_t type) const;

private:
    struct Pulse {
        uint64_t endUs;
        bool restore;
    };

    void handle(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len);
    void ack(uint8_t seq, uint8_t type);
    void nack(uint8_t seq, uint8_t type, uint8_t error);
    void reply(uint8_t seq, uint8_t type, uint8_t error);
    void resetAll();

    /// copy the request payload into @p out, NACK with BAD_LENGTH if @p len is not sizeof(T)
    template<typename T>
    bool take(uint8_t seq, uint8_t type, const uint8_t *payload, uint16_t len, T &out);

    uint8_t checkOutput(uint8_t pin, uint8_t mode) const;

    FakeClock &m_clock;
    WeftDecoder m_dec;
    std::deque<std::byte> m_out;
    uint8_t m_txSeq{0};

    std::array<uint8_t, 64> m_modes{};
    std::map<uint8_t, Pulse> m_pulses;
    uint16_t m_adcMask{0};
};

/**
 * Transport to a FakeBoard. Each write and read advances the FakeClock by half of latencyUs.
 * A read without data, or a write that takes no bytes (e.g. once writeBudget is used up), advances
 * the clock by the full timeout, so timeouts cost no real time.
 */
class FakeTransport : public weft::Transport
{
public:
    FakeTransport(FakeBoard &board, FakeClock &clock, int64_t latencyUs = 100);

    bool disconnected{false};
    /// bytes the port takes before it stalls
    size_t writeBudget{std::numeric_limits<size_t>::max()};
    /// bytes the port takes per write at most
    size_t maxWriteSize{std::numeric_limits<size_t>::max()};

    weft::Result<size_t> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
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
        weft::AdcBlock info; ///< samples is cleared, use rows
        std::vector<std::vector<uint16_t>> rows;
        std::vector<uint64_t> rowTimes;
    };

    struct Exchange {
        weft::ClockSample sample;
        bool accepted;
    };

    std::vector<weft::DigitalEvent> events;
    std::vector<Block> blocks;
    std::vector<uint32_t> overflows;
    std::vector<weft::Reply> replies;
    std::vector<Exchange> pingExchanges;
    std::vector<std::pair<weft::LogLevel, std::string>> logs;

    void onDigitalEvent(const weft::DigitalEvent &event) override;
    void onAdcBlock(const weft::AdcBlock &block) override;
    void onEventOverflow(uint32_t lostCount) override;
    void onReply(const weft::Reply &reply) override;
    void onPingExchange(const weft::ClockSample &sample, bool accepted) override;
    void onDeviceLog(weft::LogLevel level, std::string_view text) override;
};

/** Hand the session's pending output to the board. */
void transmit(weft::Session &session, FakeBoard &board);

/** Pass the session's output to the board, and all output of the board back to the session. */
void exchange(weft::Session &session, FakeBoard &board, weft::SessionHandler &handler);
