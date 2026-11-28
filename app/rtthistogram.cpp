/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "rtthistogram.h"

#include <QPainter>
#include <algorithm>
#include <cmath>

#include "linkdata.h"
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
    // round the y axis up to the next tick
    const double step = std::max(1.0, Plot::niceStep(maxCount, 5));
    const double yMax = std::ceil(maxCount / step) * step;
    const QRect plot = Plot::plotArea(this, fm.horizontalAdvance(QString::number(yMax, 'f', 0)));
    if (plot.isEmpty())
        return;
    const auto toY = [&](double count) {
        return plot.bottom() - count / yMax * plot.height();
    };
    Plot::drawYGrid(p, this, plot, Plot::ticks(0, yMax, step), 0, yMax);

    // stacked bars, every labelEvery-th one is labelled with its bin's lower bound
    const QColor acceptedColor = Plot::seriesColor(0);
    const QColor rejectedColor = Plot::seriesColor(7); // gray
    const QColor label = palette().color(QPalette::Text);
    const double binWidth = static_cast<double>(plot.width()) / bins;
    const int labelEvery = std::max(
        1,
        static_cast<int>(std::ceil(fm.horizontalAdvance(QStringLiteral("0000 ")) / binWidth)));
    for (qsizetype i = 0; i < bins; i++) {
        const double x = plot.left() + i * binWidth;
        const double barLeft = x + binWidth * 0.1;
        const double barWidth = binWidth * 0.8;
        const double yAccepted = toY(m_accepted[i]);
        const double yTotal = toY(m_accepted[i] + m_rejected[i]);
        p.fillRect(QRectF(barLeft, yAccepted, barWidth, plot.bottom() - yAccepted), acceptedColor);
        p.fillRect(QRectF(barLeft, yTotal, barWidth, yAccepted - yTotal), rejectedColor);

        if (i % labelEvery == 0) {
            QString text = QString::number(i * LinkStats::RTT_BIN_US);
            if (i == bins - 1)
                text.prepend(QStringLiteral("≥"));
            p.setPen(label);
            p.drawText(QRectF(x - 40, plot.bottom() + 4, 80, lineHeight), Qt::AlignHCenter | Qt::AlignTop, text);
        }
    }
    p.setPen(Plot::gridColor(this));
    p.drawRect(plot);

    Plot::drawAxisTitles(p, this, plot, tr("Round trip (µs, lower bound of each bin)"), tr("Pings"));
    Plot::drawLegend(
        p,
        plot,
        {
            {tr("accepted by the clock filter"), acceptedColor},
            {tr("rejected"), rejectedColor},
        });
}
