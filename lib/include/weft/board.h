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
 * Blocking setup of a board over a Transport.
 *
 * Board connects to a board, configures it and calibrates the clock. From then on, programs
 * use session() directly, see Session. Simple tools can also send single requests with
 * request() or run processEvents() in a loop.
 *
 * @code
 *   weft::SerialPort port;
 *   if (auto r = port.open(path); !r)
 *       return r;
 *   weft::Board board(port, handler, {.pingInterval = 100ms});
 *   const auto info = board.connect();
 *   ...
 *   board.configure(config);
 *   board.calibrateClock();
 *   board.session().send(weft::CmdStartStreams{.streams = config.adc ? weft::Streams::All : weft::Streams::Digital});
 *   // from here on: an event loop on port.fd() with board.session()
 * @endcode
 *
 * Messages that arrive while a call waits for its reply go to the handler: stream data, logs,
 * ping exchanges and replies to requests sent with session().send().
 *
 * The transport and the handler must outlive the Board, which keeps references to them.
 * Board is not thread-safe.
 */
class Board
{
public:
    Board(Transport &transport, SessionHandler &handler, SessionOptions options = {});
    ~Board();
    Board(const Board &) = delete;
    Board &operator=(const Board &) = delete;

    Session &session();
    Transport &transport();

    /**
     * Identify the board and check that it speaks our protocol.
     * Fails with ErrorKind::Timeout if the board does not answer, and with
     * ErrorKind::Incompatible if it speaks another protocol major version.
     */
    Result<BoardInfo> identify();

    /** Start a new session: identify() the board, then reset it. */
    Result<BoardInfo> connect();

    /**
     * Send @p command with Session::send() and wait for its reply, by default for
     * SessionOptions::requestTimeout. A NACK fails with ErrorKind::Rejected, no reply in time
     * with ErrorKind::Timeout.
     */
    Result<ReplyValue> request(const Command &command);
    Result<ReplyValue> request(const Command &command, std::chrono::milliseconds timeout);

    /**
     * Validate @p config and send its requests in order, stopping at the first one that fails.
     * Use it only after connect(). Fails with ErrorKind::Incompatible if the board speaks another
     * protocol major version.
     */
    Result<void> configure(const BoardConfig &config);

    /**
     * Exchange @p exchanges pings one after another, so the clock estimate is ready before
     * streaming starts. Fails on transport errors, with ErrorKind::InvalidArgument while other
     * requests are in flight, and with ErrorKind::Timeout if the session has no clock estimate
     * afterwards. The handler must not send requests in the meantime.
     * @return The number of exchanges that were accepted for the clock estimate.
     */
    Result<unsigned> calibrateClock(unsigned exchanges = 48);

    /**
     * Run Session::service(), write pending output, then wait at most @p timeout for input
     * and dispatch it to the handler. Simple programs can call this in a loop.
     */
    Result<void> processEvents(std::chrono::milliseconds timeout);

    /** Reset the board, ignoring errors. */
    void shutdown();

private:
    class Private;
    std::unique_ptr<Private> d;
};

} // namespace weft
