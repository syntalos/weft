/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <QApplication>
#include <QCommandLineParser>
#include <QIcon>

#include "mainwindow.h"

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QApplication::setApplicationName(QStringLiteral("Weft Workbench"));
    QApplication::setOrganizationName(QStringLiteral("Syntalos"));
    QApplication::setApplicationVersion(QStringLiteral(WEFT_VERSION));
    QApplication::setWindowIcon(QIcon(QStringLiteral(":/weft-workbench.png")));

    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Try out and test Weft I/O boards."));
    parser.addHelpOption();
    parser.addVersionOption();
    const QCommandLineOption portOption(
        QStringLiteral("port"),
        QStringLiteral("Connect to the board at this serial port right away."),
        QStringLiteral("port"));
    parser.addOption(portOption);
    parser.process(app);

    MainWindow window;
    window.show();
    if (parser.isSet(portOption))
        window.connectToPort(parser.value(portOption));

    return QApplication::exec();
}
