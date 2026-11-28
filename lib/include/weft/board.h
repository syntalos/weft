/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <vector>

#include "messages.h"
#include "session.h"
#include "transport.h"
#include "types.h"

namespace weft
{

/**
 * Everything to set up on a board before streaming.
 */
struct BoardConfig {
    std::vector<CmdSetPinMode> pins{}; ///< applied in this order
    std::optional<CmdSetAdc> adc{};    ///< applied after the pins
};

/**
 * Check @p config against what @p board reports it can do, without sending anything.
 * Fails with ErrorKind::InvalidArgument at the first problem.
 */
Result<void> validate(const BoardConfig &config, const BoardInfo &board);

/**
 * Blocking convenience API on top of Session and a Transport.
 *
 * Good for setting a board up, for tests and for simple tools. Programs with an event loop
 * of their own usually set up the board with Board and then drive session() themselves
 * (see Session for an example):
 *
 * @code
 *   weft::SerialPort port;
 *   if (auto r = port.open(path); !r)
 *       return r;
 *   weft::Board board(port);
 *   board.setHandler(&handler);
 *   const auto info = board.connect();
 *   ...
 *   board.configure(config);
 *   board.calibrateClock();
 *   board.request(weft::CmdStartStreams{});
 *   // from here on: poll(port.fd()) and board.session()
 * @endcode
 *
 * Board is not thread-safe.
 */
class Board
{
public:
    explicit Board(Transport &transport, SessionOptions options = {});
    ~Board();
    Board(const Board &) = delete;
    Board &operator=(const Board &) = delete;

    Session &session();
    Transport &transport();

    /**
     * Where messages go that arrive while a blocking call waits for its reply: stream data,
     * logs, and replies to requests sent with session().send(). Dropped if no handler is set.
     */
    void setHandler(SessionHandler *handler);

    /**
     * Reset the board, identify it and check that it speaks our protocol.
     * Fails with ErrorKind::Timeout if the board does not answer, and with
     * ErrorKind::Incompatible if it speaks another protocol major version.
     */
    Result<BoardInfo> connect();

    /** Send a request and wait for its reply. A NACK fails with ErrorKind::Rejected. */
    Result<ReplyValue> request(
        const Command &command,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(500));

    /**
     * Validate @p config and send its requests in order, stopping at the first one that fails.
     * Use it only after connect().
     */
    Result<void> configure(const BoardConfig &config);

    /**
     * Exchange a burst of pings, so the clock offset is known before streaming starts.
     * @return The number of exchanges that passed the congestion filter.
     */
    unsigned calibrateClock(unsigned exchanges = 48);

    /**
     * Write pending output, then wait at most @p timeout for input and dispatch it to the
     * handler. Simple programs can call this in a loop instead of running their own.
     */
    Result<void> processEvents(std::chrono::milliseconds timeout);

    /** Stop all streams and reset the board, ignoring errors. */
    void shutdown();

private:
    class Private;
    std::unique_ptr<Private> d;
};

} // namespace weft
