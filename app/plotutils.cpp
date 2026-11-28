/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "plotutils.h"

#include <QLocale>
#include <QPainter>
#include <QWidget>
#include <cmath>

namespace Plot
{

QString formatNumber(double value, int decimals)
{
    QLocale locale;
    locale.setNumberOptions(QLocale::OmitGroupSeparator);
    return locale.toString(value, 'f', decimals);
}

double niceStep(double range, int maxTicks)
{
    const double rough = range / maxTicks;
    const double magnitude = std::pow(10.0, std::floor(std::log10(rough)));
    const double normalized = rough / magnitude;
    return (normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 5 ? 5 : 10) * magnitude;
}

QList<double> ticks(double min, double max, double step)
{
    QList<double> ticks;
    if (!(step > 0))
        return ticks;
    for (double t = std::ceil(min / step) * step; t <= max + step * 1e-9; t += step)
        ticks.append(std::abs(t) < step * 1e-9 ? 0.0 : t);
    return ticks;
}

QList<double> niceTicks(double min, double max, int maxTicks)
{
    if (!(max > min) || maxTicks < 1)
        return {};
    return ticks(min, max, niceStep(max - min, maxTicks));
}

int decimalsFor(double step)
{
    if (step <= 0)
        return 0;
    return std::max(0, static_cast<int>(-std::floor(std::log10(step) + 1e-9)));
}

QColor seriesColor(int index)
{
    static const QColor colors[] = {
        QColor(0x3d, 0xae, 0xe9), // blue
        QColor(0xf6, 0x74, 0x00), // orange
        QColor(0x27, 0xae, 0x60), // green
        QColor(0xda, 0x44, 0x53), // red
        QColor(0x9b, 0x59, 0xb6), // purple
        QColor(0xc9, 0xa0, 0x1c), // ochre
        QColor(0x1a, 0xbc, 0x9c), // teal
        QColor(0x7f, 0x8c, 0x8d), // gray
    };
    return colors[index % std::size(colors)];
}

QColor gridColor(const QWidget *widget)
{
    QColor color = widget->palette().color(QPalette::Text);
    color.setAlphaF(0.15);
    return color;
}

QRect plotArea(const QWidget *widget, int yLabelWidth)
{
    const int lineHeight = widget->fontMetrics().height();
    const QRect plot = widget->rect()
                           .adjusted(yLabelWidth + lineHeight + 14, lineHeight + 12, -12, -(2 * lineHeight + 14));
    return plot.width() < 20 || plot.height() < 20 ? QRect() : plot;
}

void drawYGrid(
    QPainter &painter,
    const QWidget *widget,
    const QRect &plot,
    const QList<double> &ticks,
    double yMin,
    double yMax)
{
    const int lineHeight = painter.fontMetrics().height();
    const QColor grid = gridColor(widget);
    const QColor label = widget->palette().color(QPalette::Text);
    for (const double v : ticks) {
        const int y = static_cast<int>(std::lround(plot.bottom() - (v - yMin) / (yMax - yMin) * plot.height()));
        painter.setPen(grid);
        painter.drawLine(plot.left(), y, plot.right(), y);
        painter.setPen(label);
        painter.drawText(
            QRect(0, y - lineHeight / 2, plot.left() - 6, lineHeight),
            Qt::AlignRight | Qt::AlignVCenter,
            QString::number(v, 'f', 0));
    }
}

void drawAxisTitles(QPainter &painter, const QWidget *widget, const QRect &plot, const QString &x, const QString &y)
{
    const int lineHeight = painter.fontMetrics().height();
    painter.setPen(widget->palette().color(QPalette::Text));
    painter.drawText(QRect(plot.left(), plot.bottom() + lineHeight + 8, plot.width(), lineHeight), Qt::AlignHCenter, x);
    painter.save();
    painter.translate(4, plot.center().y());
    painter.rotate(-90);
    painter.drawText(QRect(-plot.height() / 2, 0, plot.height(), lineHeight), Qt::AlignHCenter, y);
    painter.restore();
}

void drawLegend(QPainter &painter, const QRect &plot, const QList<std::pair<QString, QColor>> &entries)
{
    const QFontMetrics fm = painter.fontMetrics();
    const int box = fm.height() * 2 / 3;
    const int top = 6;
    int x = plot.right();
    for (auto it = entries.crbegin(); it != entries.crend(); ++it) {
        const int textWidth = fm.horizontalAdvance(it->first);
        x -= textWidth;
        painter.setPen(it->second);
        painter.drawText(QPoint(x, top + fm.ascent()), it->first);
        x -= box + 4;
        painter.fillRect(QRect(x, top + (fm.height() - box) / 2, box, box), it->second);
        x -= 16;
    }
}

void drawPlaceholder(QPainter &painter, const QWidget *widget, const QString &text)
{
    QColor color = widget->palette().color(QPalette::Text);
    color.setAlphaF(0.6);
    painter.setPen(color);
    painter.drawText(widget->rect().adjusted(16, 16, -16, -16), Qt::AlignCenter | Qt::TextWordWrap, text);
}

} // namespace Plot
