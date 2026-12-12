#pragma once

#include <deque>
#include <QElapsedTimer>
#include <QMainWindow>
#include <QSerialPort>

extern "C" {
#include "fc_rftlm.h"
}

class QChart;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineSeries;
class QPushButton;
class QValueAxis;

class TunerWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit TunerWindow(QWidget *parent = nullptr);
    bool openPort(const QString &name, int baud);
    void showTab(int index);
    bool presetPid(int axis, double kp, double ki, double kd);   // fill the boxes and send
    QString linkSummary() const;
    void setAutoDetect(bool on);
    void watchPath(const QString &path);   // extra plug-and-play candidate (pty, symlink)
    void queryRadio();            // AT? to the radio plugged into the PC
    void scanChannel();           // step the PC radio through 2400..2525 MHz until telemetry appears

private slots:
    void refreshPorts();
    void toggleConnect();
    void onReadyRead();
    void onUiTick();
    void requestPid();
    void sendPid(int axis);
    void sendAllPid();
    void updateDesign();

private:
    void autoTick();
    void probeNext();
    void probeFinish(bool ok);
    void onPortError(QSerialPort::SerialPortError e);
    void radioCaptureDone();
    void updateRadioCompare();
    void scanStep();
    QString nrfText(const devscan_nrf_cfg_t &c) const;
    void handleFrame();
    void addPoint(QLineSeries *s, double t, double v);
    void writeFrame(const uint8_t *buf, size_t len);
    QChart *makeChart(const QString &title, QValueAxis **x, QValueAxis **y, double ymin, double ymax);

    QSerialPort port_;
    rftlm_decoder_t dec_{};
    QElapsedTimer clock_;

    // rates
    std::deque<qint64> tlmTimes_;          // ms, PC clock, last 1 s of telemetry frames
    std::deque<std::pair<qint64, int>> rxBytes_;
    qint64 lastTlmMs_ = -1;
    uint32_t lastDevMs_ = 0;
    double devHz_ = 0.0;
    int lastSeq_ = -1;
    quint64 lost_ = 0;
    quint64 tlmTotal_ = 0;
    qint64 cmdSentMs_ = -1;
    double lastRttMs_ = -1.0;

    // widgets
    QComboBox *portBox_;
    QComboBox *baudBox_;
    QPushButton *connectBtn_;
    QLabel *statusLbl_;
    QLabel *rateLbl_;
    QLabel *motorLbl_[4];
    QLabel *angleLbl_[3];
    QLabel *fcPidLbl_[3][3];
    QDoubleSpinBox *pid_[3][3];
    QComboBox *stepBox_;
    QLabel *ackLbl_;
    class QTabWidget *tabs_;

    // plug-and-play
    class QCheckBox *autoBox_;
    QStringList knownPorts_;
    QStringList probeList_;          // "port|baud" still to try
    QSerialPort probePort_;
    rftlm_decoder_t probeDec_{};
    int lastGoodBaud_ = 115200;
    bool probing_ = false;

    // devices + radio
    class QTableWidget *devTable_;
    QLabel *fcRadioLbl_;
    QLabel *pcRadioLbl_;
    class QLineEdit *freqCmd_;
    QPushButton *scanBtn_;
    QByteArray radioCapture_;
    bool capturing_ = false;
    devscan_nrf_cfg_t fcNrf_{};
    devscan_nrf_cfg_t pcNrf_{};
    bool pcQueried_ = false;
    int scanFreq_ = -1;
    quint64 scanTlmAtStep_ = 0;

    // charts
    QLineSeries *motorSeries_[4];
    QLineSeries *angleSeries_[3];
    QLineSeries *rateSeries_;
    QValueAxis *motorX_, *angleX_, *rateX_;
    QValueAxis *motorY_, *angleY_, *rateY_;

    // design (model step response)
    QComboBox *designAxis_;
    QDoubleSpinBox *plantGain_;
    QDoubleSpinBox *motorTau_;
    QLineSeries *designSp_;
    QLineSeries *designResp_;
    QValueAxis *designY_;
    QLabel *designLbl_;
};
