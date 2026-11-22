/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "qserialtransport.h"

#include <QDeadlineTimer>
#include <QSerialPort>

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

weft::Result<void> QSerialTransport::write(std::span<const std::byte> data, std::chrono::milliseconds timeout)
{
    if (!m_port->isOpen())
        return std::unexpected(portError());
    const auto size = static_cast<qint64>(data.size());
    if (m_port->write(reinterpret_cast<const char *>(data.data()), size) != size)
        return std::unexpected(portError());

    const QDeadlineTimer deadline(timeout);
    while (m_port->bytesToWrite() > 0) {
        if (!m_port->waitForBytesWritten(static_cast<int>(deadline.remainingTime()))) {
            if (m_port->error() == QSerialPort::TimeoutError) {
                m_port->clearError();
                return std::unexpected(
                    weft::Error{.kind = weft::ErrorKind::Timeout, .message = "The board does not take any data"});
            }
            return std::unexpected(portError());
        }
    }
    return {};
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
