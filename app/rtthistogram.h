/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QList>
#include <QWidget>

/**
 * Bar chart of ping round-trip times, split by whether the clock filter accepted them.
 */
class RttHistogram : public QWidget
{
    Q_OBJECT

public:
    explicit RttHistogram(QWidget *parent = nullptr);

    /** Ping counts per LinkStats::RTT_BIN_US wide bin, the last bin also counts all slower pings. */
    void setCounts(const QList<int> &accepted, const QList<int> &rejected);

    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QList<int> m_accepted;
    QList<int> m_rejected;
};
