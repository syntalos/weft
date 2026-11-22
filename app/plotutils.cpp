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

QList<double> niceTicks(double min, double max, int maxTicks)
{
    QList<double> ticks;
    if (!(max > min) || maxTicks < 1)
        return ticks;

    const double rough = (max - min) / maxTicks;
    const double magnitude = std::pow(10.0, std::floor(std::log10(rough)));
    const double normalized = rough / magnitude;
    const double step = (normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 5 ? 5 : 10) * magnitude;

    for (double t = std::ceil(min / step) * step; t <= max + step * 1e-9; t += step)
        ticks.append(std::abs(t) < step * 1e-9 ? 0.0 : t);
    return ticks;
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

void drawLegend(QPainter &painter, const QRect &area, const QList<std::pair<QString, QColor>> &entries)
{
    const QFontMetrics fm = painter.fontMetrics();
    const int box = fm.height() * 2 / 3;
    int x = area.right();
    for (auto it = entries.crbegin(); it != entries.crend(); ++it) {
        const int textWidth = fm.horizontalAdvance(it->first);
        x -= textWidth;
        painter.setPen(it->second);
        painter.drawText(QPoint(x, area.top() + fm.ascent()), it->first);
        x -= box + 4;
        painter.fillRect(QRect(x, area.top() + (fm.height() - box) / 2, box, box), it->second);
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
