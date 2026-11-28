/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include "board.h"
#include "clockfilter.h"
#include "messages.h"
#include "session.h"
#include "transport.h"
#include "types.h"

/**
 * Host library for Weft boards.
 *
 * The library has three layers:
 *
 *  - Session (session.h) encodes requests and decodes received bytes, without doing any
 *    I/O. It also matches replies to requests and tracks the clock of the board.
 *  - Transport (transport.h) is a blocking byte pipe. SerialPort implements it for POSIX
 *    systems, and programs with a serial port class of their own (like QSerialPort) implement
 *    it themselves.
 *  - Board (board.h) sets a board up over a Transport: connecting, configuring, calibrating
 *    the clock.
 *
 * After the setup, a program sends requests with Session::send() and gets their outcome in
 * SessionHandler::onReply(). A poll() loop on a SerialPort looks like this:
 *
 * @code
 *   weft::Board board(port, handler, {.pingInterval = 100ms});
 *   // connect(), configure(), calibrateClock(), then send CmdStartStreams with
 *   // Streams::All if the configuration has an ADC part, Streams::Digital otherwise
 *   auto &session = board.session();
 *   for (;;) {
 *       const auto wait = session.service(handler);
 *       // hand all pending output to one write, see Session::pendingOutput()
 *       if (session.hasPendingOutput()) {
 *           const auto n = port.writeSome(session.pendingOutput());
 *           if (!n)
 *               return std::unexpected(n.error());
 *           session.consumeOutput(*n);
 *       }
 *
 *       pollfd pfd{port.fd(), short(POLLIN | (session.hasPendingOutput() ? POLLOUT : 0)), 0};
 *       poll(&pfd, 1, std::chrono::ceil<std::chrono::milliseconds>(wait).count());
 *       // an unplugged board only shows up here, reading from it just returns nothing
 *       if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
 *           return std::unexpected(weft::Error{.kind = weft::ErrorKind::Disconnected});
 *       // take the time first, it dates ping replies
 *       const int64_t rxTime = session.hostNowUs();
 *       const auto n = port.readAvailable(buffer);
 *       if (!n)
 *           return std::unexpected(n.error());
 *       if (*n > 0)
 *           session.receive(std::span(buffer).first(*n), handler, rxTime);
 *       // send new requests with session.send()
 *   }
 * @endcode
 *
 * Nothing here is thread-safe, so use each object from one thread at a time.
 */
namespace weft
{
} // namespace weft
