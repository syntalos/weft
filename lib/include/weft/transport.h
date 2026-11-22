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
 * A byte pipe to a board, for the blocking Board helper.
 *
 * Programs bring their own implementation when they have a serial port class already,
 * e.g. QSerialPort. Whatever it is, it must raise DTR when opening the port: the firmware
 * only talks to a host while DTR is set, and treats DTR dropping as the host going away.
 */
class Transport
{
public:
    virtual ~Transport() = default;

    /** Write all of @p data, waiting at most @p timeout for the port to take it. */
    virtual Result<void> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) = 0;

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
 * The port is opened exclusively, so programs like ModemManager can not probe it while we
 * use it, and with HUPCL set, so closing it drops DTR and returns the board to a safe state.
 *
 * Besides the blocking Transport API, the port can be driven from a poll() loop: watch fd(),
 * then use readAvailable() and writeSome(), which never block.
 */
class SerialPort final : public Transport
{
public:
    SerialPort();
    ~SerialPort() override;
    SerialPort(const SerialPort &) = delete;
    SerialPort &operator=(const SerialPort &) = delete;

    /** Open a port, e.g. "/dev/ttyACM0". A port that is still open is closed first. */
    Result<void> open(const std::string &path);
    void close();
    bool isOpen() const;
    const std::string &path() const;

    /** The non-blocking file descriptor, -1 if the port is closed. */
    int fd() const;

    /** Read what is available right now; 0 if nothing is. */
    Result<size_t> readAvailable(std::span<std::byte> buffer);

    /** Write as much as the port takes right now. */
    Result<size_t> writeSome(std::span<const std::byte> data);

    Result<void> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
    Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override;

private:
    int m_fd{-1};
    std::string m_path;
};
#endif

} // namespace weft
