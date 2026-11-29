/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

#include "messages.h"
#include "types.h"

namespace weft
{

struct SessionOptions {
    /// how often service() sends a ping to keep the clock estimate up to date, 0 = never
    std::chrono::microseconds pingInterval{0};
    /// service() fails requests that have waited this long for their reply
    std::chrono::microseconds requestTimeout{std::chrono::seconds(1)};
    /// number of accepted ping exchanges the clock estimate is fitted to (at least 8)
    size_t clockWindow{256};
    /// output queue limit in bytes, send() fails for a request that would exceed it
    size_t maxPendingOutput{256 * 1024};
    /**
     * The host clock in microseconds, which all host times of the session use: ping
     * timestamps, request timeouts, ClockSample and the clock conversions. It must be
     * monotonic. Unset means std::chrono::steady_clock. Programs with a clock of their own
     * (e.g. the Syntalos master clock) set it, so converted times are on that clock.
     */
    std::function<int64_t()> hostClock{};
};

/**
 * Counters of everything a session has received. They are only reset by Session::reset().
 */
struct SessionStats {
    uint64_t framesReceived{0};
    uint64_t crcErrors{0};
    uint64_t framingErrors{0};
    uint64_t malformedMessages{0}; ///< valid frames of an unknown type or with an unexpected payload
    uint64_t unmatchedReplies{0};  ///< replies to requests that are not (or no longer) waiting
    /// unsolicited messages (digital events, ADC blocks, logs, overflow notices) that did not
    /// arrive intact, counted from gaps in their sequence numbers. A lost message usually is
    /// counted in crcErrors, framingErrors or malformedMessages as well, so don't sum them up.
    uint64_t lostFrames{0};

    uint64_t digitalEvents{0};
    uint64_t lostDigitalEvents{0}; ///< as reported by the board (EVENT_OVERFLOW)
    uint64_t adcBlocks{0};
    uint64_t droppedAdcBlocks{0}; ///< as reported by the board
};

/**
 * One ping exchange. Host times are Session::hostNowUs(), device times the board's clock.
 */
struct ClockSample {
    int64_t hostMidUs{0};           ///< midpoint of the host send and receive time
    int64_t devMidUs{0};            ///< midpoint of the device receive and transmit time
    std::optional<int64_t> rttUs{}; ///< round trip minus board turnaround, unset if either is negative
    int64_t offsetUs{0};            ///< devMidUs - hostMidUs
};

/**
 * What the session knows about the board's clock.
 */
struct ClockEstimate {
    int64_t offsetUs{0};              ///< device time minus host time, right now
    std::optional<double> driftPpm{}; ///< board clock rate vs. the host, unset until the exchanges span 2 s
    double jitterUs{0};               ///< scatter of the accepted exchanges around the fitted clock
};

struct ClockStatus {
    std::optional<ClockEstimate> estimate{}; ///< unset until enough exchanges were accepted
    std::optional<int64_t> bestRttUs{};      ///< best recent round trip, unset until the first accepted exchange
    size_t accepted{0};
    size_t rejected{0}; ///< exchanges with a congested or impossible round trip
};

/**
 * Receives what Session decodes. All methods do nothing by default.
 *
 * They are called from within Session::receive() and Session::service(), on the thread that
 * called them. Handlers may send new requests, but must not call receive(), service(), reset()
 * or any blocking Board method themselves.
 */
class SessionHandler
{
public:
    virtual ~SessionHandler() = default;

    virtual void onDigitalEvent(const DigitalEvent &event);
    virtual void onAdcBlock(const AdcBlock &block);

    /** The board lost @p lostCount digital events, as its event queue was full. */
    virtual void onEventOverflow(uint32_t lostCount);

    /** A request sent with Session::send() was answered, rejected or timed out. */
    virtual void onReply(const Reply &reply);

    /**
     * A ping was answered. @p accepted is false if its round trip was congested or impossible,
     * the clock estimate only uses accepted exchanges.
     */
    virtual void onPingExchange(const ClockSample &sample, bool accepted);

    virtual void onDeviceLog(LogLevel level, std::string_view text);
};

/**
 * The host side of the Weft protocol, without any I/O.
 *
 * Session encodes requests, decodes received bytes, matches replies to requests and keeps
 * the clock estimate up to date. Bytes to send collect in an output queue, which the
 * program writes to the port and then consumes.
 *
 * Once a board is set up (see Board), programs talk to it through the session alone: send()
 * requests, get the outcome in SessionHandler::onReply(), and call service() regularly for
 * pings and request timeouts. weft.h has an example of such an event loop.
 *
 * Host times are microseconds of SessionOptions::hostClock (std::chrono::steady_clock
 * unless set), see hostNowUs().
 */
class Session
{
public:
    explicit Session(SessionOptions options = {});
    ~Session();
    Session(const Session &) = delete;
    Session &operator=(const Session &) = delete;

    /**
     * Forget all state, as after connecting to a board anew.
     * Requests in flight are dropped without a call to SessionHandler::onReply().
     */
    void reset();

    /**
     * Queue a request.
     *
     * Once the session has seen the board's IDENT reply, the request is checked with
     * validate() against that BoardInfo first, and fails with ErrorKind::InvalidArgument
     * if the board can not do it. Before that, any request is queued.
     *
     * Its outcome ends up in SessionHandler::onReply(), together with the command and @p tag.
     * At most 256 requests, pings included, can be in flight. If all sequence numbers are taken
     * or the output queue is full, send() fails with ErrorKind::QueueFull.
     */
    Result<RequestId> send(const Command &command, uint64_t tag = 0);

    /**
     * Queue a ping, timestamped with the host clock. service() does this on its own if
     * SessionOptions::pingInterval is set. The answer is reported via onPingExchange(),
     * a NACK or timeout of a ping is not reported.
     *
     * Programs that send pings themselves should vary the period, as pings that always hit
     * the same phase of the 1 ms USB frame can all end up rejected as congested.
     */
    Result<RequestId> sendPing();

    /**
     * Run what is due: send a ping if one is due, and fail requests that have waited longer
     * than SessionOptions::requestTimeout.
     *
     * @return How long until service() needs to run again, at most the request timeout.
     *         Timers with whole-millisecond resolution spread pings less evenly over the USB frame.
     */
    std::chrono::microseconds service(SessionHandler &handler);

    /**
     * Change SessionOptions::pingInterval, e.g. to ping faster while a clock synchronizer calibrates.
     * The ping schedule restarts with the next service() call.
     */
    void setPingInterval(std::chrono::microseconds interval);

    /**
     * Stop waiting for the reply to request @p id, without a call to SessionHandler::onReply().
     * A request that was not written yet is still sent, and a reply that arrives later is counted
     * in SessionStats::unmatchedReplies. The sequence numbers of cancelled and timed-out requests
     * are not reused for SessionOptions::requestTimeout, so a late reply is not taken for the
     * reply to a newer request.
     */
    void cancel(RequestId id);

    /**
     * Bytes waiting to be written to the port, valid until the session is changed again.
     * Hand all of it to the port in one write, as a partial write can end on a full 64-byte
     * USB packet, which the board would not see before the next write.
     */
    std::span<const std::byte> pendingOutput() const;

    /** Remove @p count written bytes from the front of the output queue. */
    void consumeOutput(size_t count);

    bool hasPendingOutput() const;

    /**
     * Decode received bytes and pass the messages they complete to @p handler.
     *
     * @param rxHostUs Host time (from hostNowUs()) the bytes arrived at, used to date ping replies.
     *                 Taken from the host clock if not set.
     */
    void receive(std::span<const std::byte> data, SessionHandler &handler, std::optional<int64_t> rxHostUs = {});

    size_t requestsInFlight() const;

    /** Current host time in microseconds, from SessionOptions::hostClock. */
    int64_t hostNowUs() const;

    ClockStatus clockStatus() const;

    /** Convert a device timestamp to host time. Returns nullopt until clockStatus() has an estimate. */
    std::optional<int64_t> deviceToHostUs(uint64_t tDevUs) const;

    /**
     * Convert a host time to device time, e.g. to schedule an action with execAtUs.
     * Returns nullopt until clockStatus() has an estimate, and for times before the board booted.
     */
    std::optional<uint64_t> hostToDeviceUs(int64_t hostUs) const;

    /** What the board reported in the last IDENT reply this session received. */
    const std::optional<BoardInfo> &boardInfo() const;

    const SessionStats &stats() const;

private:
    class Private;
    std::unique_ptr<Private> d;
};

} // namespace weft
