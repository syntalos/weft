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

/** A "nice" step (1, 2 or 5 times a power of ten) for at most @p maxTicks steps over @p range. */
double niceStep(double range, int maxTicks);

/** Multiples of @p step within [min, max], empty if @p step is not positive. */
QList<double> ticks(double min, double max, double step);

/** Ticks at a nice step within [min, max]. */
QList<double> niceTicks(double min, double max, int maxTicks);

/** Decimals needed to label ticks that are @p step apart. */
int decimalsFor(double step);

/** Color of data series @p index, repeating after 8 series. */
QColor seriesColor(int index);

/** Color for grid lines and the plot frame, derived from the widget's palette. */
QColor gridColor(const QWidget *widget);

/**
 * The plot area of a widget, leaving room for the y labels, the axis titles and the legend.
 * Empty if the widget is too small.
 */
QRect plotArea(const QWidget *widget, int yLabelWidth);

/** Horizontal grid lines at @p ticks, labelled left of the plot with whole numbers. */
void drawYGrid(
    QPainter &painter,
    const QWidget *widget,
    const QRect &plot,
    const QList<double> &ticks,
    double yMin,
    double yMax);

/** Draw the axis titles, @p x below the plot and @p y rotated left of it. */
void drawAxisTitles(QPainter &painter, const QWidget *widget, const QRect &plot, const QString &x, const QString &y);

/** Draw "■ label" entries in a row, right-aligned above the plot. */
void drawLegend(QPainter &painter, const QRect &plot, const QList<std::pair<QString, QColor>> &entries);

/** Draw @p text centered in @p widget, for plots without data. */
void drawPlaceholder(QPainter &painter, const QWidget *widget, const QString &text);

} // namespace Plot
