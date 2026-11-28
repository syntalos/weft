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
 * The library has three layers, and programs pick the ones that fit:
 *
 *  - Session (session.h) speaks the protocol without doing any I/O: requests in, bytes
 *    out; bytes in, decoded messages out. It also matches replies to requests and keeps
 *    the clock offset to the board up to date.
 *  - Transport (transport.h) is a blocking byte pipe. SerialPort implements it for POSIX
 *    systems, and programs with a serial port class of their own (like QSerialPort) implement
 *    it themselves.
 *  - Board (board.h) runs blocking request/reply exchanges over a Transport: connecting,
 *    configuring, calibrating the clock.
 *
 * Nothing here is thread-safe, so use each object from one thread at a time.
 */
namespace weft
{
} // namespace weft
