/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/transport.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <format>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "weft-private.h"

namespace weft
{

using detail::makeError;

namespace
{

std::string errnoText(int err)
{
    return std::strerror(err);
}

/// errno values that mean the board is gone
bool isDisconnect(int err)
{
    return err == EIO || err == ENXIO || err == ENODEV;
}

Error ioError(const std::string &what, int err)
{
    return makeError(
        isDisconnect(err) ? ErrorKind::Disconnected : ErrorKind::Io,
        std::format("{}: {}", what, errnoText(err)));
}

/// poll() @p fd for @p events, restarting on EINTR, 0 on timeout and ErrorKind::Disconnected on a hangup
Result<short> pollOne(int fd, short events, std::chrono::milliseconds timeout)
{
    using clock = std::chrono::steady_clock;
    const auto deadline = clock::now() + timeout;
    for (;;) {
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - clock::now());
        pollfd pfd{fd, events, 0};
        const int r = ::poll(&pfd, 1, static_cast<int>(std::max<int64_t>(remaining.count(), 0)));
        if (r < 0) {
            if (errno == EINTR)
                continue;
            return std::unexpected(ioError("Unable to wait for the serial port", errno));
        }
        if (r == 0)
            return 0;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
            return std::unexpected(makeError(ErrorKind::Disconnected, "The board was disconnected"));
        return pfd.revents;
    }
}

} // namespace

SerialPort::SerialPort() = default;

SerialPort::~SerialPort()
{
    close();
}

Result<void> SerialPort::open(const std::string &path)
{
    close();

    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return std::unexpected(ioError(std::format("Unable to open {}", path), errno));

    const auto fail = [&](const std::string &what) -> Result<void> {
        const int err = errno;
        ::close(fd);
        return std::unexpected(ioError(std::format("{} {}", what, path), err));
    };

    // nobody else (e.g. ModemManager) may open the port while we use it
    if (::ioctl(fd, TIOCEXCL) != 0)
        return fail("Unable to get exclusive access to");

    termios tio{};
    if (::tcgetattr(fd, &tio) != 0)
        return fail("Unable to read the terminal settings of");
    ::cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD | HUPCL; // HUPCL: dropping DTR on close resets the board
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetspeed(&tio, B115200); // irrelevant for USB CDC, but keeps the settings sane
    if (::tcsetattr(fd, TCSANOW, &tio) != 0)
        return fail("Unable to configure");

    // opening the port raises DTR already, but be explicit: the board only talks while it is set
    int dtr = TIOCM_DTR;
    ::ioctl(fd, TIOCMBIS, &dtr);
    ::tcflush(fd, TCIOFLUSH);

    m_fd = fd;
    m_path = path;
    return {};
}

void SerialPort::close()
{
    if (m_fd < 0)
        return;
    ::close(m_fd);
    m_fd = -1;
    m_path.clear();
}

bool SerialPort::isOpen() const
{
    return m_fd >= 0;
}

const std::string &SerialPort::path() const
{
    return m_path;
}

int SerialPort::fd() const
{
    return m_fd;
}

Result<size_t> SerialPort::readAvailable(std::span<std::byte> buffer)
{
    if (m_fd < 0)
        return std::unexpected(makeError(ErrorKind::Io, "The serial port is not open"));
    for (;;) {
        // with VMIN = VTIME = 0, an empty port reads as 0 bytes (a hangup shows up in poll())
        const ssize_t n = ::read(m_fd, buffer.data(), buffer.size());
        if (n >= 0)
            return static_cast<size_t>(n);
        if (errno == EINTR)
            continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0;
        return std::unexpected(ioError("Unable to read from the board", errno));
    }
}

Result<size_t> SerialPort::writeSome(std::span<const std::byte> data)
{
    if (m_fd < 0)
        return std::unexpected(makeError(ErrorKind::Io, "The serial port is not open"));
    for (;;) {
        const ssize_t n = ::write(m_fd, data.data(), data.size());
        if (n >= 0)
            return static_cast<size_t>(n);
        if (errno == EINTR)
            continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0;
        return std::unexpected(ioError("Unable to write to the board", errno));
    }
}

Result<void> SerialPort::write(std::span<const std::byte> data, std::chrono::milliseconds timeout)
{
    using clock = std::chrono::steady_clock;
    const auto deadline = clock::now() + timeout;
    while (!data.empty()) {
        const auto n = writeSome(data);
        if (!n)
            return std::unexpected(n.error());
        data = data.subspan(*n);
        if (data.empty())
            break;

        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - clock::now());
        if (remaining.count() <= 0)
            return std::unexpected(makeError(ErrorKind::Timeout, "The board does not take any data"));
        const auto ready = pollOne(m_fd, POLLOUT, remaining);
        if (!ready)
            return std::unexpected(ready.error());
    }
    return {};
}

Result<size_t> SerialPort::read(std::span<std::byte> buffer, std::chrono::milliseconds timeout)
{
    if (m_fd < 0)
        return std::unexpected(makeError(ErrorKind::Io, "The serial port is not open"));
    const auto ready = pollOne(m_fd, POLLIN, timeout);
    if (!ready)
        return std::unexpected(ready.error());
    if (*ready == 0)
        return 0;
    return readAvailable(buffer);
}

} // namespace weft
