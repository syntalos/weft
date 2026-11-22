/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <weft/transport.h>

class QSerialPort;

/**
 * weft::Transport on a QSerialPort, for the blocking weft::Board calls.
 *
 * It must be used in the thread the port lives in. Whoever opens the port has to raise DTR
 * (QSerialPort does not do that on Windows), or the board will not answer.
 */
class QSerialTransport : public weft::Transport
{
public:
    explicit QSerialTransport(QSerialPort *port);

    weft::Result<void> write(std::span<const std::byte> data, std::chrono::milliseconds timeout) override;
    weft::Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override;

private:
    weft::Error portError() const;

    QSerialPort *m_port;
};
