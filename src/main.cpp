// RF tuner: live motor pulses, attitude and link rate from the FC, plus rate-PID tuning.
// Usage: rf_tuner [--port /dev/ttyUSB0] [--baud 115200] [--set-pid roll,0.15,0.2,0.003] [--tab 1]
//                 [--screenshot out.png --quit-after 5]   (the last two are for scripted checks)
#include "tuner_window.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QTimer>
#include <cstdio>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QCommandLineParser cli;
    cli.addHelpOption();
    QCommandLineOption portOpt("port", "Serial port to open at start.", "name");
    QCommandLineOption baudOpt("baud", "Baud rate.", "baud", "115200");
    QCommandLineOption shotOpt("screenshot", "Save a PNG of the window before quitting.", "file");
    QCommandLineOption quitOpt("quit-after", "Quit after N seconds.", "s");
    QCommandLineOption pidOpt("set-pid", "Send rate PID after connecting: axis(roll|pitch|yaw),kp,ki,kd.", "spec");
    QCommandLineOption tabOpt("tab", "Tab to show: 0 live, 1 PID design.", "n", "0");
    QCommandLineOption watchOpt("watch", "Plug-and-play: also watch this path (e.g. /dev/pts/N) and connect when it carries FC telemetry.", "path");
    QCommandLineOption noAutoOpt("no-auto", "Disable auto-detect.");
    QCommandLineOption queryOpt("query-radio", "Send AT? to the PC radio after connecting.");
    QCommandLineOption scanOpt("scan-channel", "Run the channel scan after connecting.");
    cli.addOptions({ portOpt, baudOpt, shotOpt, quitOpt, pidOpt, tabOpt, watchOpt, noAutoOpt, queryOpt, scanOpt });
    cli.process(app);

    TunerWindow w;
    w.show();
    w.showTab(cli.value(tabOpt).toInt());
    w.setAutoDetect(!cli.isSet(noAutoOpt) && !cli.isSet(portOpt));
    if (cli.isSet(watchOpt)) w.watchPath(cli.value(watchOpt));
    if (cli.isSet(queryOpt)) QTimer::singleShot(1500, &w, [&w] { w.queryRadio(); });
    if (cli.isSet(scanOpt)) QTimer::singleShot(500, &w, [&w] { w.scanChannel(); });
    if (cli.isSet(portOpt)) {
        w.openPort(cli.value(portOpt), cli.value(baudOpt).toInt());
    }
    if (cli.isSet(pidOpt)) {
        const QStringList f = cli.value(pidOpt).split(',');
        const int axis = f.value(0) == "roll" ? 0 : f.value(0) == "pitch" ? 1 : f.value(0) == "yaw" ? 2 : -1;
        if (f.size() != 4 || axis < 0) {
            std::fprintf(stderr, "--set-pid expects axis,kp,ki,kd\n");
            return 2;
        }
        // after the connect-time GET_PID has gone out
        QTimer::singleShot(300, &w, [&w, axis, f] { w.presetPid(axis, f[1].toDouble(), f[2].toDouble(), f[3].toDouble()); });
    }
    if (cli.isSet(quitOpt)) {
        const int ms = int(cli.value(quitOpt).toDouble() * 1000);
        const QString shot = cli.value(shotOpt);
        QTimer::singleShot(ms, &app, [&w, shot] {
            if (!shot.isEmpty()) w.grab().save(shot);
            std::printf("%s\n", qPrintable(w.linkSummary()));
            QApplication::quit();
        });
    }
    return app.exec();
}
