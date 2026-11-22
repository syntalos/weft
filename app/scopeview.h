/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QPointF>
#include <QStringList>
#include <QTimer>
#include <QWidget>
#include <deque>
#include <vector>

struct AnalogChunk;

/**
 * Rolling plot of the streamed ADC channels.
 *
 * Samples are kept for the visible time window. With more than two samples per pixel column on
 * average, each column shows the minimum and maximum of its samples, so spikes stay visible.
 */
class ScopeView : public QWidget
{
    Q_OBJECT

public:
    explicit ScopeView(QWidget *parent = nullptr);

    void setChannels(const QStringList &names);
    void append(const AnalogChunk &chunk);
    void setWindow(double seconds);
    void clear();

    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QStringList m_names;
    std::vector<std::deque<QPointF>> m_samples;
    double m_windowS{2.0};
    double m_lastT{0};
    bool m_dirty{false};
    QTimer m_redrawTimer;
};
