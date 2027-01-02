#include "selfdrive/ui/qt/offroad/npilot_status.h"

#include <algorithm>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QMap>
#include <QPushButton>
#include <QRegularExpression>
#include <QVBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>

#include "selfdrive/ui/qt/ntune/ntunewidget.h"
#include "selfdrive/ui/qt/offroad/jetlink_hub.h"

bool isNpilotOS() {
  static const bool npilot = QFileInfo::exists("/etc/npilot-rootfs-version");
  return npilot;
}

static QString readFile(const QString &path) {
  QFile f(path);
  return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()).trimmed() : QString();
}

// battery/online is the charger type (kernel sec_charging_common.h enum). Shown on the power
// row so a user with a panda other than the red panda (TIMEOUT) can tell what theirs gives.
static QString cableType(const QString &online) {
  static const QMap<QString, QString> names = {
    {"1", "NONE"}, {"3", "TA"}, {"4", "USB"}, {"5", "USB_CDP"}, {"6", "9V_TA"}, {"9", "12V_TA"},
    {"10", "WIRELESS"}, {"11", "HV_WIRELESS"}, {"17", "QC20"}, {"18", "QC30"}, {"19", "PDIC"},
    {"21", "OTG"}, {"30", "TIMEOUT"}, {"38", "PDIC_APDO"},
  };
  return names.value(online, online);
}

NpilotStatusWidget::NpilotStatusWidget(QWidget *parent) : QFrame(parent) {
  setObjectName("npilotStatus");
  setStyleSheet(R"(
    #npilotStatus { border-radius: 30px; background-color: #1d2126; }
    QLabel { background-color: transparent; }
  )");
  QVBoxLayout *main = new QVBoxLayout(this);
  main->setContentsMargins(44, 40, 44, 40);
  main->setSpacing(22);

  QHBoxLayout *title_row = new QHBoxLayout();
  QLabel *title = new QLabel(tr("Status"));
  title->setStyleSheet("font-size: 52px; font-weight: 700;");
  title_row->addWidget(title);
  title_row->addStretch(1);
  // Onroad without a panda or car (hardwared NpilotOnroadTest) to check the
  // driving screen; the driving screen has the button that ends it.
  QPushButton *onroad_test = new QPushButton(tr("Onroad Test"));
  onroad_test->setEnabled(QFileInfo::exists("/run/npilot-camera-40"));
  onroad_test->setStyleSheet(R"(
    QPushButton { font-size: 46px; font-weight: 600; padding: 24px 36px; border-radius: 22px;
                  color: #eef1f4; background-color: #2f353c; }
    QPushButton:pressed { background-color: #3a4149; }
  )");
  QObject::connect(onroad_test, &QPushButton::clicked, [=]() { Params().putBool("NpilotOnroadTest", true); });
  title_row->addWidget(onroad_test, 0, Qt::AlignVCenter);
  main->addLayout(title_row);

  QGridLayout *grid = new QGridLayout();
  grid->setHorizontalSpacing(16);
  grid->setVerticalSpacing(22);
  grid->setColumnMinimumWidth(1, 260);
  grid->setColumnStretch(2, 1);
  main->addLayout(grid);
  main->addStretch(1);

  auto add = [&](const QString &name) {
    Row r = addRow();
    int row = grid->rowCount();
    grid->addWidget(r.dot, row, 0, Qt::AlignTop);
    r.name->setText(name);
    grid->addWidget(r.name, row, 1, Qt::AlignTop);
    QVBoxLayout *v = new QVBoxLayout();
    v->setSpacing(4);
    v->addWidget(r.value);
    v->addWidget(r.hint);
    grid->addLayout(v, row, 2);
    return r;
  };
  camera = add(tr("Camera"));
  imu = add(tr("IMU"));
  panda = add(tr("Panda"));
  model = add(tr("Driving model"));
  external_model = add(tr("External model"));
  device = add(tr("Device"));
  power = add(tr("Power"));
  network = add(tr("Wi-Fi"));

  // CPU and GPU die sensors (cpu-0-0-usr, gpuss-0-usr, ...); the S20 reports none in deviceState.
  // The hottest die runs well above the body, so the battery temperature is shown next to it.
  for (const QString &zone : QDir("/sys/class/thermal").entryList({"thermal_zone*"}, QDir::Dirs)) {
    QString path = "/sys/class/thermal/" + zone;
    QString type = readFile(path + "/type");
    if ((type.startsWith("cpu-") || type.startsWith("gpuss-")) && type.endsWith("-usr")) {
      thermal_zones << path + "/temp";
    }
  }

  android_proc = new QProcess(this);
  QObject::connect(android_proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [=](int code, QProcess::ExitStatus st) {
    showAndroidStatus(QString::fromUtf8(android_proc->readAllStandardOutput()), st == QProcess::NormalExit && code == 0);
    if (refresh_pending) {
      refresh_pending = false;
      refresh();
    }
  });
  QObject::connect(android_proc, &QProcess::errorOccurred, [=](QProcess::ProcessError err) {
    if (err == QProcess::FailedToStart) showAndroidStatus("", false);
  });

  QObject::connect(uiState(), &UIState::uiUpdate, this, &NpilotStatusWidget::updateState);
  for (Row *r : {&camera, &imu, &panda, &model, &external_model, &device, &power, &network}) setRow(*r, Unknown, tr("Checking..."));
  for (QLabel *l : {model.name, model.dot, model.value}) l->hide();
}

NpilotStatusWidget::Row NpilotStatusWidget::addRow() {
  Row r;
  r.name = new QLabel();
  r.name->setStyleSheet("font-size: 44px; color: #9aa4b0;");
  r.dot = new QLabel();
  r.dot->setFixedSize(22, 39);
  r.value = new QLabel();
  r.value->setWordWrap(true);
  r.value->setStyleSheet("font-size: 44px; font-weight: 600;");
  r.hint = new QLabel();
  r.hint->setWordWrap(true);
  r.hint->setStyleSheet("font-size: 36px; color: #9aa4b0;");
  r.hint->hide();
  return r;
}

void NpilotStatusWidget::setRow(Row &row, Level level, const QString &value, const QString &hint) {
  static const char *colors[] = {"#6f7883", "#4fbf6c", "#ff9f43", "#e5484d", "#f4c21b"};
  if (row.level != level) {
    row.level = level;
    row.dot->setStyleSheet(QString("margin-top: 17px; border-radius: 11px; background-color: %1;").arg(colors[level]));
  }
  row.value->setText(value);
  row.hint->setText(hint);
  row.hint->setVisible(!hint.isEmpty());
}

void NpilotStatusWidget::refresh() {
  readLocal();
  if (android_proc->state() != QProcess::NotRunning) {
    refresh_pending = true;
    return;
  }
  android_proc->start("sudo", {"-n", "chroot", "/proc/1/root", "/system/bin/sh", "-c",
                               "getprop init.svc.npilot-camera-40; getprop init.svc.npilot-sensors; cmd wifi status"});
}

void NpilotStatusWidget::updateState(const UIState &s) {
  if (!isVisible()) return;
  if (s.scene.pandaType != cereal::PandaState::PandaType::UNKNOWN) {
    setRow(panda, Ok, tr("Connected"));
  } else {
    setRow(panda, Error, tr("Not connected"), tr("Connect the panda to the phone's USB port."));
  }

  const SubMaster &sm = *(s.sm);
  if (sm.updated("deviceState")) {
    readExternalModel();
    auto ds = sm["deviceState"].getDeviceState();
    QStringList temps;
    if (temp_c >= 0) temps << tr("chip %1°C").arg(temp_c);
    if (battery_c >= 0) temps << tr("battery %1°C").arg(battery_c);
    const QString usage = tr("storage %1% free").arg(int(ds.getFreeSpacePercent())) + " · " +
                          tr("memory %1% used").arg(ds.getMemoryUsagePercent());
    setRow(device, Ok, temps.isEmpty() ? usage : temps.join(" · "), temps.isEmpty() ? "" : usage);
  }
}

void NpilotStatusWidget::readLocal() {
  temp_c = -1;
  for (const QString &path : thermal_zones) temp_c = std::max(temp_c, readFile(path).toInt() / 1000);

  // the build output of selfdrive/modeld (the UI runs from selfdrive/ui)
  bool built = !QDir("../modeld/models").entryList({"*tinygrad.pkl"}, QDir::Files).isEmpty();
  setRow(model, Error, tr("Not built"), built ? "" : tr("Build openpilot (scons) in /data/openpilot."));
  for (QLabel *l : {model.name, model.dot, model.value}) l->setVisible(!built);
  readExternalModel();

  const QString ps = "/sys/class/power_supply/";
  // present 0: no battery (car power only), so no battery temperature, level or current
  const bool no_battery = readFile(ps + "battery/present") == "0";
  QString battery_temp = no_battery ? QString() : readFile(ps + "battery/temp");  // tenths of a degree
  battery_c = battery_temp.isEmpty() ? -1 : battery_temp.toInt() / 10;
  bool plugged = readFile(ps + "usb/online") == "1" || readFile(ps + "ac/online") == "1" || readFile(ps + "wireless/online") == "1";
  QString battery = readFile(ps + "battery/capacity");
  QString cable = readFile(ps + "battery/online");
  QString level = plugged && !cable.isEmpty() ? " · " + cableType(cable) : "";
  if (no_battery) {
    level += tr(" · no battery");
  } else if (!battery.isEmpty()) {
    level += QString(" · %1%").arg(battery);
  }
  // without a battery the phone only runs on outside power
  if (plugged || no_battery) {
    setRow(power, Ok, tr("Connected") + level);
  } else {
    setRow(power, Warning, tr("On battery") + level, tr("Connect the phone to the car's power."));
  }
}

void NpilotStatusWidget::readExternalModel() {
  const QString address = QString::fromStdString(Params().get("JetlinkAddress"));
  if (address.isEmpty()) {
    setRow(external_model, Unknown, tr("Off"));
    return;
  }
  if (address.section(':', 0, 0).trimmed().toLower() != "auto") {
    setRow(external_model, Unknown, tr("%1 · when driving").arg(address));
    return;
  }
  const JetlinkCable cable = jetlinkCable();
  if (cable == JetlinkCable::None) {
    setRow(external_model, Warning, tr("Not connected"));
  } else {
    const QString kind = jetlinkDevice();
    setRow(external_model, Standby, tr("Standby (%1) · when driving").arg(!kind.isEmpty() ? kind : cable == JetlinkCable::Usb ? "USB" : tr("Ethernet")));
  }
}

void NpilotStatusWidget::showAndroidStatus(const QString &out, bool ok) {
  QStringList lines = out.split('\n');
  if (!ok || lines.size() < 3) {
    for (Row *r : {&camera, &imu, &network}) setRow(*r, Warning, tr("Unavailable"), tr("Android status could not be read."));
    return;
  }
  auto service = [&](Row &row, const QString &state, const QString &name) {
    if (state == "running") {
      setRow(row, Ok, tr("Ready"));
    } else {
      setRow(row, Error, tr("Not running"), tr("The ROM service %1 is not running.").arg(name));
    }
  };
  if (QFileInfo::exists("/run/npilot-camera-40")) {
    service(camera, lines[0].trimmed(), "npilot-camera-40");
  } else {
    setRow(camera, Error, tr("Please update the ROM."));
  }
  service(imu, lines[1].trimmed(), "npilot-sensors");

  QString wifi = lines.mid(2).join('\n');
  QRegularExpressionMatch ssid = QRegularExpression("Wifi is connected to \"(.*)\"").match(wifi);
  if (wifi.contains("Wifi is disabled")) {
    setRow(network, Warning, tr("Off"), tr("Not needed to drive. Turn it on in Settings > Network to install or update."));
  } else if (!ssid.hasMatch()) {
    setRow(network, Warning, tr("Not connected"), tr("Not needed to drive. Connect in Settings > Network to install or update."));
  } else {
    setRow(network, Ok, wifi.contains("VALIDATED") ? ssid.captured(1) : tr("%1 (no internet)").arg(ssid.captured(1)));
  }
}

NpilotQuickWidget::NpilotQuickWidget(QWidget *parent) : QFrame(parent) {
  setObjectName("npilotQuick");
  setStyleSheet(QString(R"(
    #npilotQuick { border-radius: 30px; background-color: #1d2126; }
    QLabel { background-color: transparent; }
    QLabel#quickName { font-size: 46px; color: #eef1f4; }
    QLabel#quickValue { font-family: "@MONO@"; font-size: 44px; color: #f4c21b; }
    QFrame#quickRow { background-color: #262b31; border-radius: 22px; }
    QPushButton { font-size: 46px; font-weight: 600; padding: 24px 36px; border-radius: 22px; color: #f4c21b;
                  background-color: #2f353c; border: 2px solid rgba(244, 194, 27, 0.45); }
    QPushButton:pressed { background-color: #3a4149; }
  )").replace("@MONO@", ntuneMonoFamily()));
  QVBoxLayout *main = new QVBoxLayout(this);
  main->setContentsMargins(44, 40, 44, 40);
  main->setSpacing(18);
  QLabel *title = new QLabel(tr("Quick check"));
  title->setStyleSheet("font-size: 52px; font-weight: 700;");
  main->addWidget(title);
  main->addSpacing(4);

  auto add = [&](const QString &name, QLabel **name_label = nullptr) {
    QFrame *row = new QFrame();
    row->setObjectName("quickRow");
    QHBoxLayout *h = new QHBoxLayout(row);
    h->setContentsMargins(30, 26, 30, 26);
    QLabel *n = new QLabel(name);
    n->setObjectName("quickName");
    if (name_label) *name_label = n;
    QLabel *v = new QLabel("--");
    v->setObjectName("quickValue");
    h->addWidget(n);
    h->addStretch(1);
    h->addWidget(v);
    main->addWidget(row);
    return v;
  };
  live = add(tr("Use learned values"));
  lat_accel = add(tr("Steering force"), &lat_accel_name);
  path = add(tr("Curve amount"));
  lag = add(tr("Steering lag learning"));
  main->addStretch(1);

  QPushButton *open = new QPushButton(tr("Open nTune"));
  QObject::connect(open, &QPushButton::clicked, [=]() { emit openSettings(0, "nTunePanel"); });
  main->addWidget(open);
}

static QJsonObject readNtune(const QString &key) {
  QFile f(QString("%1/%2").arg(CONF_PATH, NTUNE_FILES[key]));
  return f.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(f.readAll()).object() : QJsonObject();
}

void NpilotQuickWidget::refresh() {
  QJsonObject torque = readNtune("lat_torque"), common = readNtune("common");
  const bool other = readCarLateralKind() == CarLateralKind::Other;
  live->parentWidget()->setVisible(!other);
  if (other) {
    const SteerRatioLearnState s = readSteerRatioLearnState();
    float car_sr = 0.f;
    const bool car_known = readCarSteerRatio(&car_sr);
    lat_accel_name->setText(tr("Steering ratio"));
    const double sr = s.known ? s.steerRatio : (car_known ? car_sr : -1);
    lat_accel->setText(sr > 0 ? QString::number(sr, 'f', 2) : "--");
  } else {
    float laf_default = 2.3f, fr_default = 0.1f;
    readCarTorqueDefaults(&laf_default, &fr_default);
    const bool on = torque.value("useLiveTorque").toDouble(1.0) > 0.5;
    const TorqueLearnState s = readTorqueLearnState();
    live->setText(on ? tr("On · %1%").arg(s.percent) : tr("Off"));
    lat_accel_name->setText(tr("Steering force"));
    lat_accel->setText(QString::number(torque.value("latAccelFactor").toDouble(laf_default), 'f', 2));
  }
  path->setText(QString::number(common.value("pathFactor").toDouble(0.96), 'f', 2));

  QString lag_text = "--";
  std::string bytes = Params().get("LiveDelay");
  if (!bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
      auto ld = cmsg.getRoot<cereal::Event>().getLiveDelay();
      lag_text = QString("%1 s").arg(ld.getLateralDelay(), 0, 'f', 2);
      if (ld.getCalPerc() < 100) lag_text += QString(" · %1%").arg(ld.getCalPerc());
    } catch (kj::Exception) {}
  }
  lag->setText(lag_text);
}
