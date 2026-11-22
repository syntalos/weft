/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "scopeview.h"

#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>
#include <utility>

#include "boardworker.h"
#include "plotutils.h"

namespace
{

constexpr int REDRAW_INTERVAL_MS = 33;
constexpr double ADC_FULL_SCALE = 4096;

} // namespace

ScopeView::ScopeView(QWidget *parent)
    : QWidget(parent)
{
    setAttribute(Qt::WA_OpaquePaintEvent);
    m_redrawTimer.setInterval(REDRAW_INTERVAL_MS);
    connect(&m_redrawTimer, &QTimer::timeout, this, [this] {
        if (std::exchange(m_dirty, false))
            update();
    });
    m_redrawTimer.start();
}

QSize ScopeView::minimumSizeHint() const
{
    return {320, 220};
}

void ScopeView::setChannels(const QStringList &names)
{
    m_names = names;
    m_samples.assign(static_cast<size_t>(names.size()), {});
    m_dirty = true;
}

void ScopeView::append(const AnalogChunk &chunk)
{
    if (chunk.times.isEmpty() || chunk.values.size() != static_cast<qsizetype>(m_samples.size()))
        return;
    const double oldest = chunk.times.back() - m_windowS;
    for (size_t c = 0; c < m_samples.size(); c++) {
        auto &samples = m_samples[c];
        const auto &values = chunk.values[static_cast<qsizetype>(c)];
        for (qsizetype r = 0; r < chunk.times.size(); r++)
            samples.emplace_back(chunk.times[r], values[r]);
        while (!samples.empty() && samples.front().x() < oldest)
            samples.pop_front();
    }
    m_lastT = chunk.times.back();
    m_dirty = true;
}

void ScopeView::setWindow(double seconds)
{
    m_windowS = seconds;
    m_dirty = true;
}

void ScopeView::clear()
{
    for (auto &samples : m_samples)
        samples.clear();
    m_lastT = 0;
    m_dirty = true;
}

void ScopeView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.fillRect(rect(), palette().color(QPalette::Base));
    if (m_names.isEmpty()) {
        Plot::drawPlaceholder(
            p,
            this,
            tr("Set pins to “analog input” on the Pins page and start streaming to see their signals here."));
        return;
    }

    const QFontMetrics fm = fontMetrics();
    const int lineHeight = fm.height();
    const QRect plot = rect().adjusted(
        fm.horizontalAdvance(QStringLiteral("4000")) + lineHeight + 14,
        lineHeight + 12,
        -12,
        -(2 * lineHeight + 14));
    if (plot.width() < 20 || plot.height() < 20)
        return;

    const double t1 = std::max(m_lastT, m_windowS);
    const double t0 = t1 - m_windowS;
    const auto toX = [&](double t) {
        return plot.left() + (t - t0) / m_windowS * plot.width();
    };
    const auto toY = [&](double v) {
        return plot.bottom() - v / ADC_FULL_SCALE * plot.height();
    };

    // grid and tick labels
    const QColor grid = Plot::gridColor(this);
    const QColor label = palette().color(QPalette::Text);
    p.setFont(font());
    const auto yTicks = Plot::niceTicks(0, ADC_FULL_SCALE, std::max(2, plot.height() / (3 * lineHeight)));
    for (const double v : yTicks) {
        const int y = static_cast<int>(std::lround(toY(v)));
        p.setPen(grid);
        p.drawLine(plot.left(), y, plot.right(), y);
        p.setPen(label);
        p.drawText(
            QRect(0, y - lineHeight / 2, plot.left() - 6, lineHeight),
            Qt::AlignRight | Qt::AlignVCenter,
            QString::number(v, 'f', 0));
    }
    const auto xTicks = Plot::niceTicks(t0, t1, std::max(2, plot.width() / 110));
    const int xDecimals = xTicks.size() > 1 ? Plot::decimalsFor(xTicks[1] - xTicks[0]) : 1;
    for (const double t : xTicks) {
        const int x = static_cast<int>(std::lround(toX(t)));
        p.setPen(grid);
        p.drawLine(x, plot.top(), x, plot.bottom());
        p.setPen(label);
        p.drawText(
            QRect(x - 60, plot.bottom() + 4, 120, lineHeight),
            Qt::AlignHCenter | Qt::AlignTop,
            Plot::formatNumber(t, xDecimals));
    }
    p.setPen(grid);
    p.drawRect(plot);

    // axis titles and legend
    p.setPen(label);
    p.drawText(
        QRect(plot.left(), plot.bottom() + lineHeight + 8, plot.width(), lineHeight),
        Qt::AlignHCenter,
        tr("Device time (s)"));
    p.save();
    p.translate(4, plot.center().y());
    p.rotate(-90);
    p.drawText(QRect(-plot.height() / 2, 0, plot.height(), lineHeight), Qt::AlignHCenter, tr("ADC counts"));
    p.restore();
    QList<std::pair<QString, QColor>> legend;
    for (int c = 0; c < m_names.size(); c++)
        legend.append({m_names[c], Plot::seriesColor(c)});
    Plot::drawLegend(p, QRect(plot.left(), 6, plot.width(), lineHeight), legend);

    // the signals; with more samples than pixels, draw the extremes of each pixel column
    p.setClipRect(plot);
    p.setRenderHint(QPainter::Antialiasing);
    const double secondsPerPixel = m_windowS / plot.width();
    for (size_t c = 0; c < m_samples.size(); c++) {
        const auto &samples = m_samples[c];
        if (samples.empty())
            continue;
        QPolygonF line;
        if (static_cast<double>(samples.size()) <= 2.0 * plot.width()) {
            line.reserve(static_cast<qsizetype>(samples.size()));
            for (const auto &s : samples)
                line.append(QPointF(toX(s.x()), toY(s.y())));
        } else {
            line.reserve(2 * plot.width());
            auto it = samples.begin();
            while (it != samples.end()) {
                const double columnEnd = (std::floor((it->x() - t0) / secondsPerPixel) + 1) * secondsPerPixel + t0;
                auto lo = it, hi = it;
                for (; it != samples.end() && it->x() < columnEnd; ++it) {
                    if (it->y() < lo->y())
                        lo = it;
                    if (it->y() > hi->y())
                        hi = it;
                }
                const auto &first = lo->x() <= hi->x() ? *lo : *hi;
                const auto &second = lo->x() <= hi->x() ? *hi : *lo;
                line.append(QPointF(toX(first.x()), toY(first.y())));
                if (lo != hi)
                    line.append(QPointF(toX(second.x()), toY(second.y())));
            }
        }
        p.setPen(QPen(Plot::seriesColor(static_cast<int>(c)), 1.5));
        p.drawPolyline(line);
    }
}
