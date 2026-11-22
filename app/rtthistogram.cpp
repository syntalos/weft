/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "rtthistogram.h"

#include <QPainter>
#include <algorithm>
#include <cmath>

#include "boardworker.h"
#include "plotutils.h"

RttHistogram::RttHistogram(QWidget *parent)
    : QWidget(parent)
{
    setAttribute(Qt::WA_OpaquePaintEvent);
}

QSize RttHistogram::minimumSizeHint() const
{
    return {320, 200};
}

void RttHistogram::setCounts(const QList<int> &accepted, const QList<int> &rejected)
{
    if (accepted == m_accepted && rejected == m_rejected)
        return;
    m_accepted = accepted;
    m_rejected = rejected;
    update();
}

void RttHistogram::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.fillRect(rect(), palette().color(QPalette::Base));

    const qsizetype bins = std::min(m_accepted.size(), m_rejected.size());
    int maxCount = 0;
    for (qsizetype i = 0; i < bins; i++)
        maxCount = std::max(maxCount, m_accepted[i] + m_rejected[i]);
    if (maxCount == 0) {
        Plot::drawPlaceholder(p, this, tr("The round trips of the clock synchronization pings show up here."));
        return;
    }

    const QFontMetrics fm = fontMetrics();
    const int lineHeight = fm.height();
    // round the axis up, so it does not jump with every new ping
    const auto ticks = Plot::niceTicks(0, maxCount, 5);
    const double step = ticks.size() > 1 ? ticks[1] - ticks[0] : 1;
    const double yMax = std::max(1.0, std::ceil(maxCount / step) * step);
    const QRect plot = rect().adjusted(
        fm.horizontalAdvance(QString::number(yMax, 'f', 0)) + lineHeight + 14,
        lineHeight + 12,
        -12,
        -(2 * lineHeight + 14));
    if (plot.width() < 20 || plot.height() < 20)
        return;
    const auto toY = [&](double count) {
        return plot.bottom() - count / yMax * plot.height();
    };

    const QColor grid = Plot::gridColor(this);
    const QColor label = palette().color(QPalette::Text);
    for (double v = 0; v <= yMax + step * 1e-9; v += step) {
        const int y = static_cast<int>(std::lround(toY(v)));
        p.setPen(grid);
        p.drawLine(plot.left(), y, plot.right(), y);
        p.setPen(label);
        p.drawText(
            QRect(0, y - lineHeight / 2, plot.left() - 6, lineHeight),
            Qt::AlignRight | Qt::AlignVCenter,
            QString::number(v, 'f', 0));
    }

    // stacked bars, labelled with the lower bound of their bin every few bins
    const QColor acceptedColor = Plot::seriesColor(0);
    const QColor rejectedColor = Plot::seriesColor(7);
    const double binWidth = static_cast<double>(plot.width()) / bins;
    const int labelEvery = std::max(
        1,
        static_cast<int>(std::ceil(fm.horizontalAdvance(QStringLiteral("0000 ")) / binWidth)));
    for (qsizetype i = 0; i < bins; i++) {
        const double x = plot.left() + i * binWidth;
        const QRectF bar(x + binWidth * 0.1, 0, binWidth * 0.8, 0);
        const double yAccepted = toY(m_accepted[i]);
        const double yTotal = toY(m_accepted[i] + m_rejected[i]);
        p.fillRect(QRectF(bar.left(), yAccepted, bar.width(), plot.bottom() - yAccepted), acceptedColor);
        p.fillRect(QRectF(bar.left(), yTotal, bar.width(), yAccepted - yTotal), rejectedColor);

        if (i % labelEvery == 0) {
            QString text = QString::number(i * LinkStats::RTT_BIN_US);
            if (i == bins - 1)
                text.prepend(QStringLiteral("≥"));
            p.setPen(label);
            p.drawText(QRectF(x - 40, plot.bottom() + 4, 80, lineHeight), Qt::AlignHCenter | Qt::AlignTop, text);
        }
    }
    p.setPen(grid);
    p.drawRect(plot);

    p.setPen(label);
    p.drawText(
        QRect(plot.left(), plot.bottom() + lineHeight + 8, plot.width(), lineHeight),
        Qt::AlignHCenter,
        tr("Round trip (µs, lower bound of each bin)"));
    p.save();
    p.translate(4, plot.center().y());
    p.rotate(-90);
    p.drawText(QRect(-plot.height() / 2, 0, plot.height(), lineHeight), Qt::AlignHCenter, tr("Pings"));
    p.restore();
    Plot::drawLegend(
        p,
        QRect(plot.left(), 6, plot.width(), lineHeight),
        {
            {tr("accepted by the clock filter"), acceptedColor},
            {tr("rejected"),                     rejectedColor}
    });
}
