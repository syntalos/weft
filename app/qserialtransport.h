/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <weft/transport.h>

class QSerialPort;

/**
 * weft::Transport on a QSerialPort that the caller has opened, with DTR set.
 *
 * Use it in the port's thread. With a zero timeout, write() does not wait, so it can be called
 * from the event loop too.
 */
class QSerialTransport : public weft::Transport
{
public:
    explicit QSerialTransport(QSerialPort *port);

    weft::Result<size_t> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
    weft::Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override;

private:
    weft::Error portError() const;

    QSerialPort *m_port;
};
