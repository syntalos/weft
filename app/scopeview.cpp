/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "scopeview.h"

#include <QPainter>
#include <algorithm>
#include <cmath>
#include <utility>

#include "linkdata.h"
#include "plotutils.h"
#include "utils.h"

namespace
{

constexpr int REDRAW_INTERVAL_MS = 33;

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
            samples.push_back({chunk.times[r], static_cast<double>(values[r])});
        while (!samples.empty() && samples.front().t < oldest)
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

    const int lineHeight = fontMetrics().height();
    const QRect plot = Plot::plotArea(this, fontMetrics().horizontalAdvance(QStringLiteral("4000")));
    if (plot.isEmpty())
        return;

    const double fullScale = weft::ADC_FULL_SCALE;
    const double t1 = std::max(m_lastT, m_windowS);
    const double t0 = t1 - m_windowS;
    const auto toPoint = [&](const Sample &s) {
        return QPointF(
            plot.left() + (s.t - t0) / m_windowS * plot.width(),
            plot.bottom() - s.value / fullScale * plot.height());
    };

    // grid and tick labels
    const QColor grid = Plot::gridColor(this);
    const QColor label = palette().color(QPalette::Text);
    Plot::drawYGrid(
        p,
        this,
        plot,
        Plot::niceTicks(0, fullScale, std::max(2, plot.height() / (3 * lineHeight))),
        0,
        fullScale);
    const auto xTicks = Plot::niceTicks(t0, t1, std::max(2, plot.width() / 110));
    const int xDecimals = xTicks.size() > 1 ? Plot::decimalsFor(xTicks[1] - xTicks[0]) : 1;
    for (const double t : xTicks) {
        const int x = static_cast<int>(std::lround(toPoint({t, 0}).x()));
        p.setPen(grid);
        p.drawLine(x, plot.top(), x, plot.bottom());
        p.setPen(label);
        p.drawText(
            QRect(x - 60, plot.bottom() + 4, 120, lineHeight),
            Qt::AlignHCenter | Qt::AlignTop,
            formatNumber(t, xDecimals));
    }
    p.setPen(grid);
    p.drawRect(plot);

    Plot::drawAxisTitles(p, this, plot, tr("Device time (s)"), tr("ADC counts"));
    QList<std::pair<QString, QColor>> legend;
    for (int c = 0; c < m_names.size(); c++)
        legend.append({m_names[c], Plot::seriesColor(c)});
    Plot::drawLegend(p, plot, legend);

    // the signals
    p.setClipRect(plot);
    p.setRenderHint(QPainter::Antialiasing);
    const double secondsPerPixel = m_windowS / plot.width();
    for (size_t c = 0; c < m_samples.size(); c++) {
        QPolygonF line;
        for (const auto &s : visibleSamples(m_samples[c], t0, secondsPerPixel, plot.width()))
            line.append(toPoint(s));
        p.setPen(QPen(Plot::seriesColor(static_cast<int>(c)), 1.5));
        p.drawPolyline(line);
    }
}

std::vector<ScopeView::Sample> ScopeView::visibleSamples(
    const std::deque<Sample> &samples,
    double t0,
    double secondsPerPixel,
    int columns)
{
    if (samples.size() <= 2 * static_cast<size_t>(columns))
        return {samples.begin(), samples.end()};

    const auto columnOf = [&](const Sample &s) {
        return static_cast<int64_t>(std::floor((s.t - t0) / secondsPerPixel));
    };
    std::vector<Sample> visible;
    visible.reserve(2 * static_cast<size_t>(columns) + 2);
    for (auto it = samples.begin(); it != samples.end();) {
        const int64_t column = columnOf(*it);
        auto lo = it, hi = it;
        for (; it != samples.end() && columnOf(*it) == column; ++it) {
            if (it->value < lo->value)
                lo = it;
            if (it->value > hi->value)
                hi = it;
        }
        if (hi < lo)
            std::swap(lo, hi);
        visible.push_back(*lo);
        if (lo != hi)
            visible.push_back(*hi);
    }
    return visible;
}
