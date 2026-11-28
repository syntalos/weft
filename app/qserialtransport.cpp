/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "qserialtransport.h"

#include <QDeadlineTimer>
#include <QSerialPort>
#include <algorithm>

namespace
{

// QSerialPort buffers without limit, so we give it at most this much and leave the rest in the session queue
constexpr qint64 MAX_BUFFERED = 4096;
constexpr qint64 USB_PACKET_SIZE = 64;

} // namespace

QSerialTransport::QSerialTransport(QSerialPort *port)
    : m_port(port)
{
}

weft::Error QSerialTransport::portError() const
{
    const bool gone = m_port->error() == QSerialPort::ResourceError || !m_port->isOpen();
    return weft::Error{
        .kind = gone ? weft::ErrorKind::Disconnected : weft::ErrorKind::Io,
        .message = m_port->errorString().toStdString(),
    };
}

weft::Result<size_t> QSerialTransport::write(std::span<const std::byte> data, std::chrono::milliseconds timeout)
{
    if (!m_port->isOpen())
        return std::unexpected(portError());

    const QDeadlineTimer deadline(timeout);
    while (m_port->bytesToWrite() >= MAX_BUFFERED) {
        if (deadline.hasExpired())
            return 0;
        if (!m_port->waitForBytesWritten(static_cast<int>(deadline.remainingTime()))) {
            if (m_port->error() != QSerialPort::TimeoutError && m_port->error() != QSerialPort::NoError)
                return std::unexpected(portError());
            m_port->clearError();
        }
    }

    const qint64 size = std::min(static_cast<qint64>(data.size()), MAX_BUFFERED - m_port->bytesToWrite());
    const qint64 n = m_port->write(reinterpret_cast<const char *>(data.data()), size);
    if (n < 0)
        return std::unexpected(portError());

    // QSerialPort can send several writes as one USB transfer. If its write buffer then ends on a full
    // USB packet, the board only sees the data after the next write, so we append a flush byte like
    // Session does. We only add it after a zero byte (i.e. between frames), where it is a no-op.
    if (n > 0 && data[static_cast<size_t>(n) - 1] == std::byte{0} && m_port->bytesToWrite() % USB_PACKET_SIZE == 0)
        m_port->putChar(0);

    // hand the data to the OS right away, writes from the event loop would delay pings and skew their timestamps
    m_port->flush();
    return static_cast<size_t>(n);
}

weft::Result<size_t> QSerialTransport::read(std::span<std::byte> buffer, std::chrono::milliseconds timeout)
{
    if (!m_port->isOpen())
        return std::unexpected(portError());
    if (m_port->bytesAvailable() == 0 && !m_port->waitForReadyRead(static_cast<int>(timeout.count()))) {
        if (m_port->error() == QSerialPort::TimeoutError || m_port->error() == QSerialPort::NoError) {
            m_port->clearError();
            return 0;
        }
        return std::unexpected(portError());
    }
    const qint64 n = m_port->read(reinterpret_cast<char *>(buffer.data()), static_cast<qint64>(buffer.size()));
    if (n < 0)
        return std::unexpected(portError());
    return static_cast<size_t>(n);
}
