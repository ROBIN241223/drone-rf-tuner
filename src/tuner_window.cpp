#include "tuner_window.h"

#include <QChart>
#include <QCheckBox>
#include <QFile>
#include <QHeaderView>
#include <QLineEdit>
#include <QTableWidget>
#include <QChartView>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineSeries>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QSplitter>
#include <QTabWidget>
#include <QTimer>
#include <QValueAxis>
#include <QVBoxLayout>
#include <cmath>
#include <cstring>

extern "C" {
#include "fc_rate.h"
}

static const char *kAxisName[3] = { "Roll", "Pitch", "Yaw" };
static const char *kGainName[3] = { "Kp", "Ki", "Kd" };
static const double kWindowS = 10.0;   // seconds of history in the live charts

TunerWindow::TunerWindow(QWidget *parent) : QMainWindow(parent)
{
    RFTLM_DecoderInit(&dec_);
    clock_.start();
    setWindowTitle("RF Tuner - motor pulses / attitude / rate PID");

    // ---- connection bar
    portBox_ = new QComboBox;
    portBox_->setEditable(true);   // also accepts /dev/pts/N from the emulator
    portBox_->setMinimumWidth(180);
    auto *refreshBtn = new QPushButton("Refresh");
    baudBox_ = new QComboBox;
    for (int b : { 9600, 19200, 38400, 57600, 115200, 230400, 460800 }) {
        baudBox_->addItem(QString::number(b), b);
    }
    baudBox_->setCurrentText("115200");
    connectBtn_ = new QPushButton("Connect");
    statusLbl_ = new QLabel("Disconnected");
    auto *bar = new QHBoxLayout;
    bar->addWidget(new QLabel("Port:"));
    bar->addWidget(portBox_);
    bar->addWidget(refreshBtn);
    bar->addWidget(new QLabel("Baud:"));
    bar->addWidget(baudBox_);
    bar->addWidget(connectBtn_);
    autoBox_ = new QCheckBox("Auto-detect (plug && play)");
    autoBox_->setChecked(true);
    autoBox_->setToolTip("Watch for serial ports being plugged in, try each baud rate and connect to the one sending FC telemetry");
    bar->addWidget(autoBox_);
    bar->addWidget(statusLbl_, 1);

    // ---- link rate panel
    rateLbl_ = new QLabel("-");
    rateLbl_->setTextFormat(Qt::RichText);
    auto *rateBox = new QGroupBox("Return signal rate (to PC)");
    auto *rateLay = new QVBoxLayout(rateBox);
    rateLay->addWidget(rateLbl_);

    // ---- live values
    auto *liveBox = new QGroupBox("Live values");
    auto *liveLay = new QGridLayout(liveBox);
    for (int i = 0; i < 4; i++) {
        motorLbl_[i] = new QLabel("-");
        liveLay->addWidget(new QLabel(QString("Motor %1 [us]").arg(i + 1)), i, 0);
        liveLay->addWidget(motorLbl_[i], i, 1);
    }
    for (int i = 0; i < 3; i++) {
        angleLbl_[i] = new QLabel("-");
        liveLay->addWidget(new QLabel(QString("%1 [deg]").arg(kAxisName[i])), i, 2);
        liveLay->addWidget(angleLbl_[i], i, 3);
    }

    // ---- PID table
    auto *pidBox = new QGroupBox("Rate PID (rad/s loop, values in the FC param table)");
    auto *pidLay = new QGridLayout(pidBox);
    stepBox_ = new QComboBox;
    for (double s : { 0.1, 0.01, 0.001, 0.0001, 0.00001 }) {
        stepBox_->addItem(QString::number(s, 'f', s < 0.001 ? 5 : 3), s);
    }
    stepBox_->setCurrentIndex(2);
    pidLay->addWidget(new QLabel("Step:"), 0, 0);
    pidLay->addWidget(stepBox_, 0, 1);
    for (int g = 0; g < 3; g++) {
        pidLay->addWidget(new QLabel(QString("<b>%1</b> (set)").arg(kGainName[g])), 1, 1 + g);
        pidLay->addWidget(new QLabel(QString("%1 on FC").arg(kGainName[g])), 1, 5 + g);
    }
    const double defaults[3][3] = { { 0.15, 0.2, 0.003 }, { 0.15, 0.2, 0.003 }, { 0.2, 0.1, 0.0 } };
    for (int a = 0; a < 3; a++) {
        pidLay->addWidget(new QLabel(QString("<b>%1</b>").arg(kAxisName[a])), 2 + a, 0);
        for (int g = 0; g < 3; g++) {
            auto *sb = new QDoubleSpinBox;
            sb->setLocale(QLocale::c());   // '.' as decimal separator whatever the system locale
            sb->setDecimals(5);
            sb->setRange(0.0, RFTLM_GAIN_MAX);
            sb->setSingleStep(0.001);
            sb->setValue(defaults[a][g]);
            sb->setKeyboardTracking(false);
            pid_[a][g] = sb;
            pidLay->addWidget(sb, 2 + a, 1 + g);
            fcPidLbl_[a][g] = new QLabel("?");
            pidLay->addWidget(fcPidLbl_[a][g], 2 + a, 5 + g);
            connect(sb, &QDoubleSpinBox::valueChanged, this, &TunerWindow::updateDesign);
        }
        auto *send = new QPushButton("Send");
        connect(send, &QPushButton::clicked, this, [this, a] { sendPid(a); });
        pidLay->addWidget(send, 2 + a, 4);
    }
    auto *readBtn = new QPushButton("Read from FC");
    auto *sendAllBtn = new QPushButton("Send all");
    ackLbl_ = new QLabel("");
    pidLay->addWidget(readBtn, 5, 1);
    pidLay->addWidget(sendAllBtn, 5, 2);
    pidLay->addWidget(ackLbl_, 5, 3, 1, 5);
    connect(stepBox_, &QComboBox::currentIndexChanged, this, [this] {
        double s = stepBox_->currentData().toDouble();
        for (auto &row : pid_) for (auto *sb : row) sb->setSingleStep(s);
    });

    // ---- live charts
    auto *tabs = new QTabWidget;
    tabs_ = tabs;
    {
        auto *w = new QWidget;
        auto *v = new QVBoxLayout(w);
        QChart *mc = makeChart("Motor pulse width [us]", &motorX_, &motorY_, 900, 2100);
        for (int i = 0; i < 4; i++) {
            motorSeries_[i] = new QLineSeries;
            motorSeries_[i]->setName(QString("M%1").arg(i + 1));
            mc->addSeries(motorSeries_[i]);
            motorSeries_[i]->attachAxis(motorX_);
            motorSeries_[i]->attachAxis(motorY_);
        }
        QChart *ac = makeChart("Attitude [deg] (yaw on the right axis)", &angleX_, &angleY_, -45, 45);
        angleY_->setTitleText("roll / pitch");
        auto *yawAxis = new QValueAxis;
        yawAxis->setRange(-180, 180);
        yawAxis->setTitleText("yaw");
        ac->addAxis(yawAxis, Qt::AlignRight);
        for (int i = 0; i < 3; i++) {
            angleSeries_[i] = new QLineSeries;
            angleSeries_[i]->setName(kAxisName[i]);
            ac->addSeries(angleSeries_[i]);
            angleSeries_[i]->attachAxis(angleX_);
            angleSeries_[i]->attachAxis(i == 2 ? yawAxis : angleY_);
        }
        QChart *rc = makeChart("Telemetry rate [frames/s]", &rateX_, &rateY_, 0, 60);
        rateSeries_ = new QLineSeries;
        rateSeries_->setName("received");
        rc->addSeries(rateSeries_);
        rateSeries_->attachAxis(rateX_);
        rateSeries_->attachAxis(rateY_);
        rateX_->setTitleVisible(false);
        rateX_->setLabelFormat("%.0f");
        for (QChart *c : { mc, ac, rc }) {
            auto *cv = new QChartView(c);
            cv->setRenderHint(QPainter::Antialiasing);
            v->addWidget(cv, c == rc ? 2 : 3);
        }
        tabs->addTab(w, "Live");
    }

    // ---- design tab: step response of the firmware's own rate controller on a model
    {
        auto *w = new QWidget;
        auto *v = new QVBoxLayout(w);
        auto *form = new QHBoxLayout;
        designAxis_ = new QComboBox;
        for (auto *n : kAxisName) designAxis_->addItem(n);
        plantGain_ = new QDoubleSpinBox;
        plantGain_->setLocale(QLocale::c());
        plantGain_->setDecimals(2);
        plantGain_->setRange(1.0, 1000.0);
        plantGain_->setValue(60.0);
        plantGain_->setToolTip("Angular acceleration per unit torque command [rad/s^2]; identify it from a flight log");
        motorTau_ = new QDoubleSpinBox;
        motorTau_->setLocale(QLocale::c());
        motorTau_->setDecimals(3);
        motorTau_->setRange(0.001, 0.5);
        motorTau_->setSingleStep(0.005);
        motorTau_->setValue(0.030);
        motorTau_->setToolTip("Motor + ESC first-order time constant [s]");
        form->addWidget(new QLabel("Axis:"));
        form->addWidget(designAxis_);
        form->addWidget(new QLabel("Plant gain [rad/s² per unit torque]:"));
        form->addWidget(plantGain_);
        form->addWidget(new QLabel("Motor tau [s]:"));
        form->addWidget(motorTau_);
        form->addStretch(1);
        v->addLayout(form);
        QValueAxis *dx;
        QChart *dc = makeChart("Model step response: rate setpoint 1 rad/s (uses Core/Src/fc_rate.c)", &dx, &designY_, -0.2, 1.6);
        dx->setRange(0, 1.0);
        dx->setTitleText("t [s]");
        designSp_ = new QLineSeries;
        designSp_->setName("setpoint");
        designResp_ = new QLineSeries;
        designResp_->setName("rate");
        for (auto *s : { designSp_, designResp_ }) {
            dc->addSeries(s);
            s->attachAxis(dx);
            s->attachAxis(designY_);
        }
        auto *cv = new QChartView(dc);
        cv->setRenderHint(QPainter::Antialiasing);
        v->addWidget(cv, 1);
        designLbl_ = new QLabel;
        v->addWidget(designLbl_);
        v->addWidget(new QLabel("This is a model, not the drone: tune here first, then confirm with the Live tab."));
        connect(designAxis_, &QComboBox::currentIndexChanged, this, &TunerWindow::updateDesign);
        connect(plantGain_, &QDoubleSpinBox::valueChanged, this, &TunerWindow::updateDesign);
        connect(motorTau_, &QDoubleSpinBox::valueChanged, this, &TunerWindow::updateDesign);
        tabs->addTab(w, "PID design (graph)");
    }

    // ---- layout
    auto *left = new QWidget;
    auto *leftLay = new QVBoxLayout(left);
    leftLay->addWidget(rateBox);
    leftLay->addWidget(liveBox);
    leftLay->addWidget(pidBox);
    {
        auto *devBox = new QGroupBox("Detected on the FC (rescanned every 2 s while disarmed)");
        auto *dl = new QVBoxLayout(devBox);
        devTable_ = new QTableWidget(0, 4);
        devTable_->setHorizontalHeaderLabels({ "Bus", "Address", "Chip ID", "Device" });
        devTable_->horizontalHeader()->setStretchLastSection(true);
        devTable_->verticalHeader()->setVisible(false);
        devTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        devTable_->setMaximumHeight(150);
        dl->addWidget(devTable_);
        fcRadioLbl_ = new QLabel("FC radio: -");
        pcRadioLbl_ = new QLabel("ESP32 bridge: -");
        pcRadioLbl_->setWordWrap(true);
    pcRadioLbl_->setTextFormat(Qt::RichText);
        dl->addWidget(fcRadioLbl_);
        dl->addWidget(pcRadioLbl_);
        auto *rl = new QHBoxLayout;
        auto *devBtn = new QPushButton("Rescan FC");
        auto *qBtn = new QPushButton("Query bridge (AT?)");
        scanBtn_ = new QPushButton("Scan channel");
        freqCmd_ = new QLineEdit("AT+FREQ=%1G");
        freqCmd_->setToolTip("Command that retunes the ESP32 bridge; %1 = GHz with 3 decimals (2.476). AT+SCAN returns it to auto channel search.");
        rl->addWidget(devBtn);
        rl->addWidget(qBtn);
        rl->addWidget(scanBtn_);
        rl->addWidget(freqCmd_);
        dl->addLayout(rl);
        leftLay->addWidget(devBox);
        connect(devBtn, &QPushButton::clicked, this, [this] {
            uint8_t buf[RFTLM_MAX_FRAME];
            writeFrame(buf, RFTLM_EncodeGetDevices(buf));
        });
        connect(qBtn, &QPushButton::clicked, this, &TunerWindow::queryRadio);
        connect(scanBtn_, &QPushButton::clicked, this, &TunerWindow::scanChannel);
    }
    leftLay->addStretch(1);
    auto *split = new QSplitter;
    split->addWidget(left);
    split->addWidget(tabs);
    split->setStretchFactor(1, 1);
    auto *central = new QWidget;
    auto *root = new QVBoxLayout(central);
    root->addLayout(bar);
    root->addWidget(split, 1);
    setCentralWidget(central);
    resize(1400, 860);

    connect(refreshBtn, &QPushButton::clicked, this, &TunerWindow::refreshPorts);
    connect(connectBtn_, &QPushButton::clicked, this, &TunerWindow::toggleConnect);
    connect(&port_, &QSerialPort::readyRead, this, &TunerWindow::onReadyRead);
    connect(readBtn, &QPushButton::clicked, this, &TunerWindow::requestPid);
    connect(sendAllBtn, &QPushButton::clicked, this, &TunerWindow::sendAllPid);
    connect(&port_, &QSerialPort::errorOccurred, this, &TunerWindow::onPortError);
    connect(autoBox_, &QCheckBox::toggled, this, [this](bool on) { if (on) autoTick(); });
    auto *autoTimer = new QTimer(this);
    connect(autoTimer, &QTimer::timeout, this, &TunerWindow::autoTick);
    autoTimer->start(1000);
    auto *tick = new QTimer(this);
    connect(tick, &QTimer::timeout, this, &TunerWindow::onUiTick);
    tick->start(100);

    refreshPorts();
    updateDesign();
}

QChart *TunerWindow::makeChart(const QString &title, QValueAxis **x, QValueAxis **y, double ymin, double ymax)
{
    auto *c = new QChart;
    c->setTitle(title);
    c->legend()->setAlignment(Qt::AlignRight);
    *x = new QValueAxis;
    (*x)->setRange(0, kWindowS);
    (*x)->setTitleText("t [s]");
    *y = new QValueAxis;
    (*y)->setRange(ymin, ymax);
    c->addAxis(*x, Qt::AlignBottom);
    c->addAxis(*y, Qt::AlignLeft);
    return c;
}

void TunerWindow::refreshPorts()
{
    QString cur = portBox_->currentText();
    portBox_->clear();
    for (const QSerialPortInfo &p : QSerialPortInfo::availablePorts()) {
        portBox_->addItem(p.systemLocation());
    }
    if (!cur.isEmpty()) portBox_->setCurrentText(cur);
}

bool TunerWindow::openPort(const QString &name, int baud)
{
    port_.setPortName(name);
    port_.setBaudRate(baud);
    port_.setDataBits(QSerialPort::Data8);
    port_.setParity(QSerialPort::NoParity);
    port_.setStopBits(QSerialPort::OneStop);
    port_.setFlowControl(QSerialPort::NoFlowControl);
    if (!port_.open(QIODevice::ReadWrite)) {
        statusLbl_->setText("Open failed: " + port_.errorString());
        return false;
    }
    portBox_->setCurrentText(name);
    baudBox_->setCurrentText(QString::number(baud));
    RFTLM_DecoderInit(&dec_);
    tlmTimes_.clear();
    rxBytes_.clear();
    lastSeq_ = -1;
    lost_ = tlmTotal_ = 0;
    connectBtn_->setText("Disconnect");
    statusLbl_->setText("Connected to " + name);
    knownPorts_.removeAll(name);
    requestPid();
    uint8_t buf[RFTLM_MAX_FRAME];
    writeFrame(buf, RFTLM_EncodeGetDevices(buf));
    return true;
}

void TunerWindow::toggleConnect()
{
    if (port_.isOpen()) {
        port_.close();
        connectBtn_->setText("Connect");
        statusLbl_->setText("Disconnected");
        return;
    }
    openPort(portBox_->currentText(), baudBox_->currentData().toInt());
}

void TunerWindow::writeFrame(const uint8_t *buf, size_t len)
{
    if (!port_.isOpen() || len == 0) {
        ackLbl_->setText("Not connected");
        return;
    }
    port_.write(reinterpret_cast<const char *>(buf), qint64(len));
    cmdSentMs_ = clock_.elapsed();
}

void TunerWindow::requestPid()
{
    uint8_t buf[RFTLM_MAX_FRAME];
    writeFrame(buf, RFTLM_EncodeGetPid(buf));
}

void TunerWindow::sendPid(int axis)
{
    rftlm_pid_t p;
    p.axis = uint8_t(axis);
    p.kp = float(pid_[axis][0]->value());
    p.ki = float(pid_[axis][1]->value());
    p.kd = float(pid_[axis][2]->value());
    uint8_t buf[RFTLM_MAX_FRAME];
    writeFrame(buf, RFTLM_EncodePid(RFTLM_SET_PID, &p, buf));
    if (port_.isOpen()) ackLbl_->setText(QString("Sent %1, waiting for ACK...").arg(kAxisName[axis]));
}

void TunerWindow::sendAllPid()
{
    for (int a = 0; a < 3; a++) sendPid(a);
}

void TunerWindow::onReadyRead()
{
    const QByteArray data = port_.readAll();
    rxBytes_.push_back({ clock_.elapsed(), int(data.size()) });
    if (capturing_) radioCapture_ += data;
    for (char c : data) {
        if (RFTLM_DecoderPush(&dec_, uint8_t(c))) handleFrame();
    }
}

void TunerWindow::addPoint(QLineSeries *s, double t, double v)
{
    s->append(t, v);
    while (s->count() > 0 && s->at(0).x() < t - kWindowS) s->remove(0);
}

void TunerWindow::handleFrame()
{
    const qint64 now = clock_.elapsed();
    const double t = now / 1000.0;
    if (dec_.type == RFTLM_TLM) {
        rftlm_tlm_t m;
        if (!RFTLM_ParseTlm(&dec_, &m)) return;
        tlmTotal_++;
        tlmTimes_.push_back(now);
        int sent = 1;
        if (lastSeq_ >= 0) {
            int gap = (int(m.seq) - lastSeq_ - 1) & 0xFFFF;
            if (gap < 1000) { lost_ += quint64(gap); sent += gap; }   // larger = FC rebooted, not loss
        }
        lastSeq_ = m.seq;
        if (lastTlmMs_ >= 0 && m.t_ms > lastDevMs_) {
            double inst = 1000.0 * sent / double(m.t_ms - lastDevMs_);
            devHz_ = devHz_ <= 0 ? inst : 0.9 * devHz_ + 0.1 * inst;
        }
        lastDevMs_ = m.t_ms;
        lastTlmMs_ = now;
        const float ang[3] = { m.roll_deg, m.pitch_deg, m.yaw_deg };
        for (int i = 0; i < 4; i++) {
            addPoint(motorSeries_[i], t, m.pulse_us[i]);
            motorLbl_[i]->setText(m.pulse_us[i] ? QString::number(m.pulse_us[i]) : "0 (no pulse)");
        }
        for (int i = 0; i < 3; i++) {
            addPoint(angleSeries_[i], t, ang[i]);
            angleLbl_[i]->setText(QString::number(ang[i], 'f', 2));
        }
        QString st = (m.flags & RFTLM_FLAG_ARMED) ? "ARMED" : "disarmed";
        if (m.flags & RFTLM_FLAG_OUTPUT_VALID) st += ", controller output valid";
        statusLbl_->setText("Connected to " + port_.portName() + " - " + st);
    } else if (dec_.type == RFTLM_PID) {
        rftlm_pid_t p;
        if (!RFTLM_ParsePid(&dec_, &p) || p.axis > 2) return;
        const float g[3] = { p.kp, p.ki, p.kd };
        for (int k = 0; k < 3; k++) fcPidLbl_[p.axis][k]->setText(QString::number(g[k], 'f', 5));
        if (cmdSentMs_ >= 0) { lastRttMs_ = double(now - cmdSentMs_); cmdSentMs_ = -1; }
    } else if (dec_.type == RFTLM_DEVICES) {
        devscan_entry_t dv[RFTLM_MAX_DEVICES];
        uint32_t count = 0, total = 0;
        if (!RFTLM_ParseDevices(&dec_, dv, &count, &total)) return;
        devTable_->setRowCount(int(count));
        for (uint32_t i = 0; i < count; i++) {
            const bool i2c = dv[i].bus == DEVSCAN_BUS_I2C1;
            const QStringList cells = { DevScan_BusName(dv[i].bus),
                                        i2c ? QString("0x%1").arg(dv[i].addr, 2, 16, QChar('0')) : QString("CS"),
                                        QString("0x%1").arg(dv[i].id, 2, 16, QChar('0')),
                                        DevScan_KindName(dv[i].kind) };
            for (int c = 0; c < 4; c++) devTable_->setItem(int(i), c, new QTableWidgetItem(cells[c]));
        }
        if (total > count)
            devTable_->setToolTip(QString("%1 devices found, %2 shown (frame limit)").arg(total).arg(count));
    } else if (dec_.type == RFTLM_NRFCFG) {
        if (!RFTLM_ParseNrfCfg(&dec_, &fcNrf_)) return;
        fcRadioLbl_->setText("FC radio: " + nrfText(fcNrf_));
        updateRadioCompare();
    } else if (dec_.type == RFTLM_ACK) {
        rftlm_ack_t a;
        if (!RFTLM_ParseAck(&dec_, &a)) return;
        static const char *st[] = { "OK (applied next control cycle)", "rejected: value out of range",
                                    "rejected: bad axis", "busy: previous change not applied yet (guard active?)" };
        const char *axis = a.axis < 3 ? kAxisName[a.axis] : "?";
        ackLbl_->setText(QString("ACK %1: %2").arg(axis, a.status < 4 ? st[a.status] : "unknown"));
        if (cmdSentMs_ >= 0) { lastRttMs_ = double(now - cmdSentMs_); cmdSentMs_ = -1; }
        if (a.status == RFTLM_ACK_OK) QTimer::singleShot(100, this, &TunerWindow::requestPid);
    }
}

void TunerWindow::onUiTick()
{
    const qint64 now = clock_.elapsed();
    const double t = now / 1000.0;
    while (!tlmTimes_.empty() && tlmTimes_.front() < now - 1000) tlmTimes_.pop_front();
    while (!rxBytes_.empty() && rxBytes_.front().first < now - 1000) rxBytes_.pop_front();
    int bytes = 0;
    for (auto &b : rxBytes_) bytes += b.second;
    const double hz = double(tlmTimes_.size());
    const int baud = port_.isOpen() ? port_.baudRate() : 0;
    const double load = baud > 0 ? 100.0 * bytes * 10.0 / baud : 0.0;   // 10 bits per byte on the wire
    const double ageMs = lastTlmMs_ >= 0 ? double(now - lastTlmMs_) : -1.0;
    const double lossPct = (tlmTotal_ + lost_) ? 100.0 * double(lost_) / double(tlmTotal_ + lost_) : 0.0;

    QString color = (ageMs < 0 || ageMs > 500) ? "#c00" : (hz < 20 ? "#c80" : "#080");
    rateLbl_->setText(QString(
        "<span style='font-size:16pt; color:%1'><b>%2 frames/s</b></span><br>"
        "FC send rate (from FC clock): %3 Hz<br>"
        "Throughput: %4 B/s = %5 kbit/s (%6% of %7 baud)<br>"
        "Last frame: %8<br>"
        "Lost frames: %9 (%10%) &nbsp; CRC errors: %11<br>"
        "Command round trip: %12")
        .arg(color).arg(hz, 0, 'f', 0).arg(devHz_, 0, 'f', 1)
        .arg(bytes).arg(bytes * 8 / 1000.0, 0, 'f', 2).arg(load, 0, 'f', 1).arg(baud)
        .arg(ageMs < 0 ? QString("never") : QString("%1 ms ago").arg(ageMs, 0, 'f', 0))
        .arg(lost_).arg(lossPct, 0, 'f', 1).arg(dec_.crc_errors)
        .arg(lastRttMs_ < 0 ? QString("-") : QString("%1 ms").arg(lastRttMs_, 0, 'f', 0)));
    addPoint(rateSeries_, t, hz);

    const double x0 = std::max(0.0, t - kWindowS);
    for (QValueAxis *ax : { motorX_, angleX_, rateX_ }) ax->setRange(x0, x0 + kWindowS);
}

void TunerWindow::updateDesign()
{
    const int axis = designAxis_->currentIndex();
    fc_rate_config_t cfg;
    FC_RateControl_ConfigDefault(&cfg);
    for (int a = 0; a < 3; a++) {
        cfg.gain_rate_p[a] = float(pid_[a][0]->value());
        cfg.gain_rate_i[a] = float(pid_[a][1]->value());
        cfg.gain_rate_d[a] = float(pid_[a][2]->value());
    }
    FC_RateControl_Reset(&cfg);

    const float dt = 0.002f;   // the firmware's 500 Hz control loop
    const double b = plantGain_->value();
    const double tau = motorTau_->value();
    double rate = 0.0, torque_act = 0.0, peak = 0.0, t_rise = -1.0, t_settle = 0.0;
    QList<QPointF> resp, sp;
    float rs[3] = { 0, 0, 0 }, r[3] = { 0, 0, 0 }, tq[3];
    for (int k = 0; k <= 500; k++) {
        const double t = k * dt;
        rs[axis] = 1.0f;
        r[axis] = float(rate);
        if (!FC_RateControl_Update(&cfg, rs, r, dt, false, tq)) break;
        double cmd = std::clamp(double(tq[axis]), -1.0, 1.0);    // mixer saturation
        torque_act += (cmd - torque_act) * (1.0 - std::exp(-dt / tau));
        rate += b * torque_act * dt;
        resp.append(QPointF(t, rate));
        sp.append(QPointF(t, 1.0));
        peak = std::max(peak, rate);
        if (t_rise < 0 && rate >= 0.9) t_rise = t;
        if (std::fabs(rate - 1.0) > 0.05) t_settle = t;
        if (!std::isfinite(rate) || std::fabs(rate) > 100) break;
    }
    designResp_->replace(resp);
    designSp_->replace(sp);
    designY_->setRange(std::min(-0.2, -0.1 + rate), std::max(1.6, peak * 1.1));
    const bool settled = t_settle < 0.99;
    designLbl_->setText(QString("<b>%1</b>: Kp=%2 Ki=%3 Kd=%4 &nbsp;|&nbsp; overshoot %5% &nbsp; rise (90 percent) %6 &nbsp; settling (±5 percent) %7")
        .arg(kAxisName[axis])
        .arg(pid_[axis][0]->value(), 0, 'f', 5).arg(pid_[axis][1]->value(), 0, 'f', 5).arg(pid_[axis][2]->value(), 0, 'f', 5)
        .arg(std::max(0.0, (peak - 1.0) * 100.0), 0, 'f', 1)
        .arg(t_rise < 0 ? QString("not reached") : QString("%1 s").arg(t_rise, 0, 'f', 3))
        .arg(settled ? QString("%1 s").arg(t_settle, 0, 'f', 3) : QString("> 1 s")));
}

void TunerWindow::showTab(int index)
{
    tabs_->setCurrentIndex(index);
}

bool TunerWindow::presetPid(int axis, double kp, double ki, double kd)
{
    if (axis < 0 || axis > 2) return false;
    pid_[axis][0]->setValue(kp);
    pid_[axis][1]->setValue(ki);
    pid_[axis][2]->setValue(kd);
    designAxis_->setCurrentIndex(axis);
    sendPid(axis);
    return true;
}

QString TunerWindow::linkSummary() const
{
    QStringList pid;
    for (int a = 0; a < 3; a++)
        pid << QString("%1=%2/%3/%4").arg(kAxisName[a], fcPidLbl_[a][0]->text(), fcPidLbl_[a][1]->text(), fcPidLbl_[a][2]->text());
    return QString("status='%8' devices=%9 %10 | frames=%1 lost=%2 crc_err=%3 fc_hz=%4 rtt_ms=%5 ack='%6' fc_pid: %7")
        .arg(tlmTotal_).arg(lost_).arg(dec_.crc_errors).arg(devHz_, 0, 'f', 1).arg(lastRttMs_, 0, 'f', 0)
        .arg(ackLbl_->text(), pid.join(' '), statusLbl_->text()).arg(devTable_->rowCount())
        .arg(QString(pcRadioLbl_->text()).replace("<br>", " "));
}

// ---------------------------------------------------------------- plug-and-play

void TunerWindow::setAutoDetect(bool on)
{
    autoBox_->setChecked(on);
}

void TunerWindow::watchPath(const QString &path)
{
    portBox_->setCurrentText(path);
}

static QStringList candidatePorts(const QString &typed)
{
    QStringList out;
    for (const QSerialPortInfo &p : QSerialPortInfo::availablePorts()) {
        // USB adapters only: legacy /dev/ttyS* never carry the radio and are slow to probe
        if (p.hasVendorIdentifier() || p.portName().startsWith("ttyUSB") || p.portName().startsWith("ttyACM") ||
            p.portName().startsWith("COM") || p.portName().startsWith("cu.usb"))
            out << p.systemLocation();
    }
    if (!typed.isEmpty() && !out.contains(typed) && QFile::exists(typed)) out.prepend(typed);   // e.g. /dev/pts/N
    return out;
}

void TunerWindow::autoTick()
{
    if (!autoBox_->isChecked() || port_.isOpen() || probing_ || scanFreq_ >= 0) return;
    const QStringList now = candidatePorts(portBox_->currentText());
    // a port that newly appeared goes first; otherwise retry all (the FC may have powered up later)
    QStringList order;
    for (const QString &p : now) if (!knownPorts_.contains(p)) order << p;
    for (const QString &p : now) if (!order.contains(p)) order << p;
    knownPorts_ = now;
    if (order.isEmpty()) {
        statusLbl_->setText("Waiting for the radio to be plugged in...");
        return;
    }
    QList<int> bauds = { lastGoodBaud_, 115200, 57600, 9600, 38400, 19200, 230400, 460800 };
    probeList_.clear();
    for (const QString &p : order) {
        QList<int> seen;
        for (int b : bauds) if (!seen.contains(b)) { seen << b; probeList_ << QString("%1|%2").arg(p).arg(b); }
    }
    probing_ = true;
    probeNext();
}

void TunerWindow::probeNext()
{
    if (probeList_.isEmpty()) { probeFinish(false); return; }
    const QStringList pb = probeList_.takeFirst().split('|');
    probePort_.close();
    probePort_.setPortName(pb[0]);
    probePort_.setBaudRate(pb[1].toInt());
    probePort_.setFlowControl(QSerialPort::NoFlowControl);
    if (!probePort_.open(QIODevice::ReadWrite)) { QTimer::singleShot(0, this, &TunerWindow::probeNext); return; }
    statusLbl_->setText(QString("Auto-detect: trying %1 @ %2...").arg(pb[0], pb[1]));
    RFTLM_DecoderInit(&probeDec_);
    uint8_t buf[RFTLM_MAX_FRAME];
    probePort_.write(reinterpret_cast<const char *>(buf), qint64(RFTLM_EncodeGetPid(buf)));   // provoke a reply
    // 50 Hz telemetry gives ~20 frames in 400 ms; one CRC-valid frame is proof enough
    QTimer::singleShot(400, this, [this, pb] {
        for (char c : probePort_.readAll()) RFTLM_DecoderPush(&probeDec_, uint8_t(c));
        if (probeDec_.frames_ok > 0) {
            probePort_.close();
            lastGoodBaud_ = pb[1].toInt();
            probeList_.clear();
            probing_ = false;
            if (openPort(pb[0], lastGoodBaud_))
                statusLbl_->setText(QString("Auto-detected FC on %1 @ %2 baud").arg(pb[0], pb[1]));
            return;
        }
        probeNext();
    });
}

void TunerWindow::probeFinish(bool ok)
{
    probePort_.close();
    probing_ = false;
    if (!ok) statusLbl_->setText("Auto-detect: no FC telemetry on " + knownPorts_.join(", ") + " - retrying");
}

void TunerWindow::onPortError(QSerialPort::SerialPortError e)
{
    if (e == QSerialPort::ResourceError || e == QSerialPort::PermissionError) {   // unplugged
        port_.close();
        connectBtn_->setText("Connect");
        statusLbl_->setText("Radio unplugged" + QString(autoBox_->isChecked() ? " - waiting for it to come back" : ""));
        knownPorts_.clear();   // so the same port counts as "new" when it reappears
    }
}

// ---------------------------------------------------------------- NRF24 radio tools

QString TunerWindow::nrfText(const devscan_nrf_cfg_t &c) const
{
    if (!c.valid) return "no AT reply (is the ESP32 bridge firmware flashed?)";
    auto addr = [](const uint8_t a[5]) {
        QStringList s;
        for (int i = 0; i < 5; i++) s << QString("%1").arg(a[i], 2, 16, QChar('0')).toUpper();
        return s.join(':');
    };
    return QString("%1 MHz, %2 kbps%3, RX %4, TX %5")
        .arg(c.freq_mhz ? QString::number(c.freq_mhz) : "?")
        .arg(c.rate_kbps ? QString::number(c.rate_kbps) : "?")
        .arg(c.baud ? QString(", USB %1 baud").arg(c.baud) : QString())
        .arg(c.has_rx_addr ? addr(c.rx_addr) : "?")
        .arg(c.has_tx_addr ? addr(c.tx_addr) : "?");
}

void TunerWindow::queryRadio()
{
    if (!port_.isOpen()) { pcRadioLbl_->setText("ESP32 bridge: connect first"); return; }
    radioCapture_.clear();
    capturing_ = true;
    port_.write("\r\nAT?\r\n");   // leading CRLF ends any binary frame bytes already in the module buffer
    QTimer::singleShot(500, this, &TunerWindow::radioCaptureDone);
}

void TunerWindow::radioCaptureDone()
{
    capturing_ = false;
    // Telemetry keeps arriving during the query: cut whole A5 5A frames out first, otherwise
    // their printable bytes land in the middle of the AT reply lines.
    QByteArray text;
    const QByteArray &cap = radioCapture_;
    for (int i = 0; i < cap.size();) {
        const int len = (i + 3 < cap.size()) ? uint8_t(cap[i + 3]) : -1;
        if (uint8_t(cap[i]) == RFTLM_SYNC0 && i + 1 < cap.size() && uint8_t(cap[i + 1]) == RFTLM_SYNC1 &&
            len >= 0 && len <= int(RFTLM_MAX_PAYLOAD)) {
            i += int(RFTLM_OVERHEAD) + len;
            continue;
        }
        const char c = cap[i++];
        if ((c >= 32 && c < 127) || c == '\n' || c == '\r') text += c;
    }
    DevScan_ParseNrfConfig(text.constData(), &pcNrf_);
    pcQueried_ = true;
    updateRadioCompare();
}

void TunerWindow::updateRadioCompare()
{
    if (!pcQueried_) return;
    QString msg = "ESP32 bridge: " + nrfText(pcNrf_);
    if (pcNrf_.valid && fcNrf_.valid) {
        QStringList diff;
        if (pcNrf_.freq_mhz && fcNrf_.freq_mhz && pcNrf_.freq_mhz != fcNrf_.freq_mhz) diff << "frequency";
        if (pcNrf_.rate_kbps && fcNrf_.rate_kbps && pcNrf_.rate_kbps != fcNrf_.rate_kbps) diff << "air rate";
        if (pcNrf_.has_rx_addr && fcNrf_.has_tx_addr && memcmp(pcNrf_.rx_addr, fcNrf_.tx_addr, 5) != 0) diff << "PC RX != FC TX address";
        msg += diff.isEmpty() ? "<br><b style='color:#080'>matches the FC radio</b>"
                              : "<br><b style='color:#c00'>differs from the FC radio: " + diff.join(", ") + "</b>";
    }
    pcRadioLbl_->setText(msg);
}

void TunerWindow::scanChannel()
{
    if (scanFreq_ >= 0) {   // second click cancels
        scanFreq_ = -1;
        scanBtn_->setText("Scan channel");
        statusLbl_->setText("Channel scan cancelled");
        return;
    }
    if (!port_.isOpen()) { statusLbl_->setText("Connect to the PC radio port first (no FC needed)"); return; }
    scanFreq_ = 2400;
    scanBtn_->setText("Stop scan");
    scanStep();
}

void TunerWindow::scanStep()
{
    if (scanFreq_ < 0) return;
    if (scanFreq_ > 2525) {
        scanFreq_ = -1;
        scanBtn_->setText("Scan channel");
        statusLbl_->setText("Channel scan: no FC telemetry on 2400-2525 MHz (check address / air rate)");
        return;
    }
    const QString cmd = "\r\n" + freqCmd_->text().arg(scanFreq_ / 1000.0, 0, 'f', 3) + "\r\n";
    port_.write(cmd.toLatin1());
    statusLbl_->setText(QString("Channel scan: %1 MHz").arg(scanFreq_));
    // let the module retune, then count telemetry for 250 ms
    QTimer::singleShot(120, this, [this] {
        scanTlmAtStep_ = tlmTotal_;
        QTimer::singleShot(250, this, [this] {
            if (scanFreq_ < 0) return;
            if (tlmTotal_ - scanTlmAtStep_ >= 3) {
                statusLbl_->setText(QString("Channel scan: FC found on %1 MHz").arg(scanFreq_));
                scanBtn_->setText("Scan channel");
                scanFreq_ = -1;
                uint8_t buf[RFTLM_MAX_FRAME];
                writeFrame(buf, RFTLM_EncodeGetDevices(buf));   // FC radio config, to compare
                QTimer::singleShot(300, this, &TunerWindow::queryRadio);
                return;
            }
            scanFreq_++;
            scanStep();
        });
    });
}
