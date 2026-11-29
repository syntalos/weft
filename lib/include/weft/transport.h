/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <span>
#include <string>

#include "types.h"

namespace weft
{

/**
 * A byte pipe to a board, for the blocking Board calls.
 *
 * Programs with a serial port class of their own (e.g. QSerialPort) can implement it.
 * Implementations must raise DTR when opening the port, as the board only talks to the
 * host while DTR is set and treats a DTR drop as a disconnect.
 */
class Transport
{
public:
    virtual ~Transport() = default;

    /**
     * Write as much of @p data as the port takes, waiting at most @p timeout for it to take
     * anything.
     * @return The number of bytes written, 0 if the port took nothing in time.
     */
    virtual Result<size_t> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) = 0;

    /**
     * Wait at most @p timeout for data, then read what is available.
     * @return The number of bytes read, 0 if nothing arrived in time.
     */
    virtual Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) = 0;
};

#ifndef _WIN32
/**
 * Serial port to a board on Linux and other POSIX systems.
 *
 * Opened with TIOCEXCL, so other unprivileged programs can not open it as well, and with
 * HUPCL, so closing the port drops DTR, which ends a streaming session on the board. For poll()
 * loops, watch fd() and use the non-blocking readAvailable() and writeSome(). readAvailable()
 * just returns 0 once the board was unplugged, so poll() loops have to check for POLLHUP and
 * POLLERR, see weft.h. read() fails with ErrorKind::Disconnected then.
 */
class SerialPort final : public Transport
{
public:
    SerialPort();
    ~SerialPort() override;
    SerialPort(const SerialPort &) = delete;
    SerialPort &operator=(const SerialPort &) = delete;

    /**
     * Open a port, e.g. "/dev/ttyACM0". A port that is still open is closed first.
     * Fails with ErrorKind::Busy if another program has the port open exclusively, e.g.
     * another Weft Workbench or weft-cli.
     */
    Result<void> open(const std::string &path);
    void close();
    bool isOpen() const;
    const std::string &path() const;

    /** The non-blocking file descriptor, -1 if the port is closed. */
    int fd() const;

    /** Read what is available right now, 0 if nothing is or the port hung up. */
    Result<size_t> readAvailable(std::span<std::byte> buffer);

    /** Write as much as the port takes right now. */
    Result<size_t> writeSome(std::span<const std::byte> data);

    Result<size_t> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
    Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override;

private:
    int m_fd{-1};
    std::string m_path;
};
#endif

} // namespace weft
