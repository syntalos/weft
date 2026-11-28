/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QColor>
#include <QList>
#include <QRect>
#include <QString>
#include <string_view>
#include <utility>

class QPainter;
class QWidget;

inline QString qstr(std::string_view s)
{
    return QString::fromUtf8(s.data(), static_cast<qsizetype>(s.size()));
}

/**
 * Small helpers shared by the plot widgets, and number formatting for the whole app.
 */
namespace Plot
{

/** A number for display, in the user's locale but without group separators. */
QString formatNumber(double value, int decimals);

/** Tick positions at "nice" steps (1, 2 or 5 times a power of ten) within [min, max]. */
QList<double> niceTicks(double min, double max, int maxTicks);

/** Decimals needed to label ticks that are @p step apart. */
int decimalsFor(double step);

/** Color of data series @p index, repeating after 8 series. */
QColor seriesColor(int index);

/** Color for grid lines, axes and labels, derived from the widget's palette. */
QColor gridColor(const QWidget *widget);

/** Draw "■ label" entries in a row, right-aligned at the top of @p area. */
void drawLegend(QPainter &painter, const QRect &area, const QList<std::pair<QString, QColor>> &entries);

/** Draw @p text centered in @p widget, for plots without data. */
void drawPlaceholder(QPainter &painter, const QWidget *widget, const QString &text);

} // namespace Plot
