#include <cassert>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>
#include <thread>
#include <cstdlib>

#include <QDebug>

#include "common/watchdog.h"
#include "common/util.h"
#include "selfdrive/ui/qt/network/networking.h"
#include "selfdrive/ui/qt/offroad/settings.h"
#include "selfdrive/ui/qt/qt_window.h"
#include "selfdrive/ui/qt/widgets/prime.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"
#include "selfdrive/ui/qt/offroad/developer_panel.h"
#include "selfdrive/ui/qt/offroad/firehose.h"
#include "selfdrive/ui/qt/offroad/jetlink_hub.h"
#include "selfdrive/ui/qt/widgets/toggle.h"
#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/qt_window.h"
#include "selfdrive/ui/qt/ntune/ntunepannel.h"

#include <QComboBox>
#include <QFileInfo>
#include <QProcess>
#include <QVBoxLayout>
#include <QTimer>
#include <QRegularExpression>
#include <QAbstractItemView>
#include <QScroller>
#include <QListView>
#include <QListWidget>
#include <QGridLayout>
#include <QFontMetrics>
#include <QPointer>
#include <QScrollBar>

// nPilotOS (Galaxy S20 rootfs): Android owns Wi-Fi, and there is no recording or developer setup
static bool isNpilot() {
  static const bool npilot = QFileInfo::exists("/etc/npilot-rootfs-version");
  return npilot;
}

// runs an Android command from the Ubuntu chroot the UI lives in
static QStringList androidCommand(const QStringList &args) {
  return QStringList{"-n", "chroot", "/proc/1/root"} + args;
}

NpilotNetworkPanel::NpilotNetworkPanel(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(30);

  title = new QLabel(tr("Checking Wi-Fi..."));
  title->setStyleSheet("font-size: 70px; font-weight: 600;");
  layout->addWidget(title);

  detail = new QLabel();
  detail->setWordWrap(true);
  detail->setStyleSheet("font-size: 48px; color: #9aa4b0;");
  layout->addWidget(detail);

  layout->addSpacing(30);
  QPushButton *settings_btn = new QPushButton(tr("Wi-Fi Settings"));
  settings_btn->setStyleSheet(R"(
    QPushButton { height: 150px; border-radius: 26px; font-size: 52px; font-weight: 600; background-color: #2f353c; }
    QPushButton:pressed { background-color: #3a4149; }
  )");
  layout->addWidget(settings_btn);
  layout->addStretch(1);
  QObject::connect(settings_btn, &QPushButton::clicked, [=]() {
    emit androidSettingsOpened();
    QProcess::startDetached("sudo", androidCommand({"/system/bin/am", "start", "-a", "android.settings.WIFI_SETTINGS"}));
  });

  status_proc = new QProcess(this);
  QObject::connect(status_proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [=](int code, QProcess::ExitStatus st) {
    showStatus(QString::fromUtf8(status_proc->readAllStandardOutput()), st == QProcess::NormalExit && code == 0);
    if (refresh_pending) {
      refresh_pending = false;
      refresh();
    }
  });
  QObject::connect(status_proc, &QProcess::errorOccurred, [=](QProcess::ProcessError err) {
    if (err == QProcess::FailedToStart) showStatus("", false);
  });

  // a connect or disconnect changes addresses and routes; one refresh per burst
  coalesce = new QTimer(this);
  coalesce->setSingleShot(true);
  coalesce->setInterval(500);
  QObject::connect(coalesce, &QTimer::timeout, this, &NpilotNetworkPanel::refresh);
  monitor = new QProcess(this);
  QObject::connect(monitor, &QProcess::readyReadStandardOutput, [=]() {
    monitor->readAllStandardOutput();
    if (isVisible() && !coalesce->isActive()) coalesce->start();
  });
  monitor->start("ip", {"-o", "monitor", "address", "route", "link"});
}

void NpilotNetworkPanel::showEvent(QShowEvent *event) {
  QWidget::showEvent(event);
  refresh();
}

void NpilotNetworkPanel::refresh() {
  if (status_proc->state() != QProcess::NotRunning) {
    refresh_pending = true;
    return;
  }
  status_proc->start("sudo", androidCommand({"/system/bin/cmd", "wifi", "status"}));
}

void NpilotNetworkPanel::showStatus(const QString &out, bool ok) {
  if (!ok || out.isEmpty()) {
    title->setText(tr("Wi-Fi status unavailable"));
    detail->setText(tr("Open the Wi-Fi settings to check the connection."));
    return;
  }
  if (out.contains("Wifi is disabled")) {
    title->setText(tr("Wi-Fi is off"));
    detail->setText(tr("Turn on Wi-Fi and connect to a network in the Wi-Fi settings."));
    return;
  }
  QRegularExpressionMatch ssid = QRegularExpression("Wifi is connected to \"(.*)\"").match(out);
  if (!ssid.hasMatch()) {
    title->setText(tr("Not connected"));
    detail->setText(tr("Connect to a Wi-Fi network in the Wi-Fi settings."));
    return;
  }

  auto field = [&](const QString &re) { return QRegularExpression(re).match(out).captured(1); };
  QString ip = field("IP: /([0-9.]+)");
  QString rssi = field("RSSI: (-?\\d+)");
  QString speed = field("Link speed: (\\d+)Mbps");
  QString freq = field("Frequency: (\\d+)MHz");
  bool internet = out.contains("VALIDATED");

  title->setText(internet ? tr("Connected") : tr("Connected, no internet"));
  QStringList lines;
  lines << tr("Network: %1").arg(ssid.captured(1));
  lines << tr("IP address: %1").arg(ip.isEmpty() ? tr("none yet") : ip);
  if (!rssi.isEmpty()) {
    int dbm = rssi.toInt();
    QString quality = dbm >= -55 ? tr("Excellent") : dbm >= -67 ? tr("Good") : dbm >= -75 ? tr("Fair") : tr("Weak");
    lines << tr("Signal: %1 (%2 dBm)").arg(quality).arg(dbm);
  }
  if (!speed.isEmpty()) {
    QString band = freq.isEmpty() ? "" : QString(" · %1 GHz").arg(freq.toInt() >= 5000 ? (freq.toInt() >= 5925 ? "6" : "5") : "2.4");
    lines << tr("Link speed: %1 Mbps").arg(speed) + band;
  }
  detail->setText(lines.join("\n"));
}

// The driving view reads IsMetric only in its showEvent (at most every 5 s):
// apply the unit toggle now instead of on some later show.
static void applyMetricNow(ParamControl *toggle) {
  QObject::connect(toggle, &ToggleControl::toggleFlipped, [](bool) {
    uiState()->scene.is_metric = Params().getBool("IsMetric");
  });
}

DevicePanel::DevicePanel(SettingsWindow *parent) : ListWidget(parent) {
  // nPilotOS never registers with comma (no dongle ID); the serial is the phone's (system/hardware/s20 get_serial)
  // and sits next to the panel title
  if (!isNpilot()) {
    addItem(new LabelControl(tr("Dongle ID"), getDongleId().value_or(tr("N/A"))));
    addItem(new LabelControl(tr("Serial"), params.get("HardwareSerial").c_str()));
  }

  pair_device = new ButtonControl(tr("Pair Device"), tr("PAIR"),
                                  tr("Pair your device with comma connect (connect.comma.ai) and claim your comma prime offer."));
  connect(pair_device, &ButtonControl::clicked, [=]() {
    PairingPopup popup(this);
    popup.exec();
  });
  addItem(pair_device);


  // offroad-only buttons

  auto dcamBtn = new ButtonControl(tr("Driver Camera"), tr("PREVIEW"),
                                   tr("Preview the driver facing camera to ensure that driver monitoring has good visibility. (vehicle must be off)"));
  connect(dcamBtn, &ButtonControl::clicked, [=]() { emit showDriverView(); });
  addItem(dcamBtn);
  dcamBtn->setVisible(false);  // nPilot: hidden (kept for the DriverView plumbing)

  if (isNpilot()) addHeader(tr("Calibration"));
  resetCalibBtn = new ButtonControl(isNpilot() ? tr("Camera calibration") : tr("Reset Calibration"), tr("RESET"), "");
  connect(resetCalibBtn, &ButtonControl::showDescriptionEvent, this, &DevicePanel::updateCalibDescription);
  connect(resetCalibBtn, &ButtonControl::clicked, [&]() {
    if (!uiState()->engaged()) {
      if (ConfirmationDialog::confirm(tr("Are you sure you want to reset calibration?"), tr("Reset"), this)) {
        // Check engaged again in case it changed while the dialog was open
        if (!uiState()->engaged()) {
          params.remove("CalibrationParams");
          params.remove("LiveTorqueParameters");
          params.remove("LiveParameters");
          params.remove("LiveParametersV2");
          params.remove("LiveDelay");
          params.putBool("OnroadCycleRequested", true);
          updateCalibDescription();
        }
      }
    } else {
      ConfirmationDialog::alert(tr("Disengage to Reset Calibration"), this);
    }
  });
  addItem(resetCalibBtn);

  steerLag = new LabelControl(tr("Steering lag learning"), "");
  addItem(steerLag);

  if (isNpilot()) addHeader(tr("Hardware"));
  auto retrainingBtn = new ButtonControl(tr("Review Training Guide"), tr("REVIEW"),
                                         isNpilot() ? "" : tr("Review the rules, features, and limitations of openpilot"));
  connect(retrainingBtn, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to review the training guide?"), tr("Review"), this)) {
      emit reviewTrainingGuide();
    }
  });
  addItem(retrainingBtn);

  if (Hardware::TICI()) {
    auto regulatoryBtn = new ButtonControl(tr("Regulatory"), tr("VIEW"), "");
    connect(regulatoryBtn, &ButtonControl::clicked, [=]() {
      const std::string txt = util::read_file("../assets/offroad/fcc.html");
      ConfirmationDialog::rich(QString::fromStdString(txt), this);
    });
    addItem(regulatoryBtn);
  }

  QString current_language = tr("CHANGE");
  if (isNpilot()) {
    const QMap<QString, QString> all = getSupportedLanguages();
    current_language = all.key(uiState()->language, tr("CHANGE"));
  }
  auto translateBtn = new ButtonControl(isNpilot() ? tr("Language") : tr("Change Language"), current_language, "");
  connect(translateBtn, &ButtonControl::clicked, [=]() {
    QMap<QString, QString> langs = getSupportedLanguages();
    QString selection = MultiOptionDialog::getSelection(tr("Select a language"), langs.keys(), langs.key(uiState()->language), this);
    if (!selection.isEmpty()) {
      // put language setting, exit Qt UI, and trigger fast restart
      params.put("LanguageSetting", langs[selection].toStdString());
      qApp->exit(18);
      watchdog_kick(0);
    }
  });
  addItem(translateBtn);

  if (isNpilot()) {
    auto androidBtn = new ButtonControl(tr("System settings"), tr("OPEN"));
    connect(androidBtn, &ButtonControl::clicked, [=]() {
      emit androidSettingsOpened();
      QProcess::startDetached("sudo", androidCommand({"/system/bin/am", "start", "-a", "android.settings.SETTINGS"}));
    });
    addItem(androidBtn);
  }

  QObject::connect(uiState()->prime_state, &PrimeState::changed, [this] (PrimeState::Type type) {
    pair_device->setVisible(type == PrimeState::PRIME_TYPE_UNPAIRED);
  });
  /*QObject::connect(uiState(), &UIState::offroadTransition, [=](bool offroad) {
    for (auto btn : findChildren<ButtonControl *>()) {
      if (btn != pair_device && btn != resetCalibBtn) {
        btn->setEnabled(offroad);
      }
    }
  });*/

  // power buttons
  QHBoxLayout *power_layout = new QHBoxLayout();
  power_layout->setSpacing(22);
  power_layout->setContentsMargins(0, 36, 0, 0);

  QPushButton *reboot_btn = new QPushButton(tr("Reboot"));
  reboot_btn->setObjectName("reboot_btn");
  power_layout->addWidget(reboot_btn);
  QObject::connect(reboot_btn, &QPushButton::clicked, this, &DevicePanel::reboot);

  QPushButton *rebuild_btn = new QPushButton(tr("Rebuild"));
  rebuild_btn->setObjectName("rebuild_btn");
  power_layout->addWidget(rebuild_btn);
  QObject::connect(rebuild_btn, &QPushButton::clicked, this, &DevicePanel::rebuild);

  QPushButton *poweroff_btn = new QPushButton(tr("Power Off"));
  poweroff_btn->setObjectName("poweroff_btn");
  power_layout->addWidget(poweroff_btn);
  QObject::connect(poweroff_btn, &QPushButton::clicked, this, &DevicePanel::poweroff);

  if (!Hardware::PC()) {
    connect(uiState(), &UIState::offroadTransition, poweroff_btn, &QPushButton::setVisible);
  }

  setStyleSheet(R"(
    #reboot_btn, #rebuild_btn, #poweroff_btn { height: 130px; border-radius: 26px; background-color: #2f353c; font-size: 48px; font-weight: 600; }
    #reboot_btn:pressed, #rebuild_btn:pressed, #poweroff_btn:pressed { background-color: #3a4149; }
    #poweroff_btn { color: #ff7b7f; border: 2px solid rgba(229, 72, 77, 0.45); }
  )");
  addItem(power_layout);
}

void DevicePanel::showEvent(QShowEvent *event) {
  ListWidget::showEvent(event);
  std::string bytes = params.get("LiveDelay");
  QString value = "--", desc;
  if (!bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
      auto ld = cmsg.getRoot<cereal::Event>().getLiveDelay();
      value = QString("%1 s").arg(ld.getLateralDelay(), 0, 'f', 2);
      desc = ld.getCalPerc() < 100 ? tr("%1% · builds up above 54 km/h").arg(ld.getCalPerc()) : tr("Learned");
    } catch (kj::Exception) {}
  }
  steerLag->setText(value);
  steerLag->setDescription(desc);
}

void DevicePanel::updateCalibDescription() {
  QString desc = tr("Not yet · it calibrates by itself while driving");
  std::string calib_bytes = params.get("CalibrationParams");
  if (!calib_bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(calib_bytes.data(), calib_bytes.size()));
      auto calib = cmsg.getRoot<cereal::Event>().getLiveCalibration();
      if (calib.getCalStatus() != cereal::LiveCalibrationData::Status::UNCALIBRATED) {
        double pitch = calib.getRpyCalib()[1] * (180 / M_PI);
        double yaw = calib.getRpyCalib()[2] * (180 / M_PI);
        desc = tr("Done · %1° %2, %3° %4")
                   .arg(QString::number(std::abs(pitch), 'g', 1), pitch > 0 ? tr("down") : tr("up"),
                        QString::number(std::abs(yaw), 'g', 1), yaw > 0 ? tr("left") : tr("right"));
      }
    } catch (kj::Exception) {
      qInfo() << "invalid CalibrationParams";
    }
  }
  resetCalibBtn->setDescription(desc);
}

void DevicePanel::reboot() {
  if (!uiState()->engaged()) {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to reboot?"), tr("Reboot"), this)) {
      // Check engaged again in case it changed while the dialog was open
      if (!uiState()->engaged()) {
        params.putBool("DoReboot", true);
      }
    }
  } else {
    ConfirmationDialog::alert(tr("Disengage to Reboot"), this);
  }
}

void execAndReboot(const std::string& cmd) {
    system(cmd.c_str());
    Params().putBool("DoReboot", true);
}

void DevicePanel::rebuild() {
  if (!uiState()->engaged()) {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to rebuild?"), tr("Rebuild"), this)) {
      if (!uiState()->engaged()) {
        std::thread worker(execAndReboot, "cd /data/openpilot; scons -c; rm .sconsign.dblite; rm -rf /tmp/scons_cache; rm prebuilt");
        worker.detach();
      }
    }
  } else {
    ConfirmationDialog::alert(tr("Disengage to Rebuild"), this);
  }
}

void DevicePanel::poweroff() {
  if (!uiState()->engaged()) {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to power off?"), tr("Power Off"), this)) {
      // Check engaged again in case it changed while the dialog was open
      if (!uiState()->engaged()) {
        params.putBool("DoShutdown", true);
      }
    }
  } else {
    ConfirmationDialog::alert(tr("Disengage to Power Off"), this);
  }
}

void SettingsWindow::showEvent(QShowEvent *event) {
  android_settings_open = false;
  setCurrentPanel(0);
}

bool SettingsWindow::keepForAndroidSettings() {
  if (!android_settings_open) return false;
  if (focus_proc->state() != QProcess::NotRunning) {
    android_settings_open = false;
    return false;
  }
  device()->resetInteractiveTimeout();
  focus_proc->start("sudo", androidCommand({"/system/bin/dumpsys", "window", "displays"}));
  return true;
}

bool SettingsWindow::keepForUpdate() {
  if (!uiState()->scene.started || uiState()->engaged() || !software_panel->isVisible()) return false;
  const std::string state = Params().get("UpdaterState");
  if (state.empty() || state == "idle") return false;
  device()->resetInteractiveTimeout();
  return true;
}

void SettingsWindow::setCurrentPanel(int index, const QString &param) {
  if (!param.isEmpty()) {
    // Check if param ends with "Panel" to determine if it's a panel name
    if (param.endsWith("Panel")) {
      QString panelName = param;
      panelName.chop(5); // Remove "Panel" suffix

      // Find the panel by name
      for (int i = 0; i < nav_btns->buttons().size(); i++) {
        if (nav_btns->buttons()[i]->text() == tr(panelName.toStdString().c_str())) {
          index = i;
          break;
        }
      }
    } else {
      emit expandToggleDescription(param);
      emit scrollToToggle(param);
    }
  }

  panel_widget->setCurrentIndex(index);
  nav_btns->buttons()[index]->setChecked(true);
}

SettingsWindow::SettingsWindow(QWidget *parent) : QFrame(parent) {

  // setup two main layouts
  sidebar_widget = new QWidget;
  QVBoxLayout *sidebar_layout = new QVBoxLayout(sidebar_widget);
  panel_widget = new QStackedWidget();

  // close button
  QPushButton *close_btn = new QPushButton(tr("← Back"));
  close_btn->setStyleSheet(R"(
    QPushButton {
      font-size: 48px;
      font-weight: 600;
      margin: 0px;
      padding: 15px;
      border-width: 0;
      border-radius: 50px;
      color: #eef1f4;
      background-color: #2f353c;
    }
    QPushButton:pressed {
      background-color: #3a4149;
    }
  )");
  close_btn->setFixedSize(280, 108);
  sidebar_layout->addSpacing(10);
  sidebar_layout->addWidget(close_btn, 0, Qt::AlignLeft);
  sidebar_layout->addSpacing(10);
  QObject::connect(close_btn, &QPushButton::clicked, this, &SettingsWindow::closeSettings);

  // setup panels
  DevicePanel *device = new DevicePanel(this);
  QObject::connect(device, &DevicePanel::reviewTrainingGuide, this, &SettingsWindow::reviewTrainingGuide);
  QObject::connect(device, &DevicePanel::showDriverView, this, &SettingsWindow::showDriverView);
  QObject::connect(device, &DevicePanel::closeSettings, this, &SettingsWindow::closeSettings);
  QObject::connect(device, &DevicePanel::androidSettingsOpened, [=]() { android_settings_open = true; });

  QWidget *networking;
  if (isNpilot()) {
    auto np = new NpilotNetworkPanel(this);
    QObject::connect(np, &NpilotNetworkPanel::androidSettingsOpened, [=]() { android_settings_open = true; });
    networking = np;
  } else {
    auto nm = new Networking(this);
    QObject::connect(uiState()->prime_state, &PrimeState::changed, nm, &Networking::setPrimeType);
    networking = nm;
  }

  software_panel = new SoftwarePanel(this);
  QList<QPair<QString, QWidget *>> panels = {
    {tr("Device"), device},
    {tr("Network"), networking},
    {tr("Software"), software_panel},
    //{tr("Firehose"), new FirehosePanel(this)},
  };
  if (!isNpilot()) {
    panels.append({tr("Developer"), new DeveloperPanel(this)});
  }
  panels.append({tr("Options"), new CommunityPanel(this)});

  if (isNpilot()) {
    panels.append({"Jetlink", new JetlinkPanel(this)});
  }
  panels.append({"nTune", new nTuneMainWidget(this)});

  nav_btns = new QButtonGroup(this);
  for (auto &[name, panel] : panels) {
    QPushButton *btn = new QPushButton(name);
    btn->setCheckable(true);
    btn->setChecked(nav_btns->buttons().size() == 0);
    btn->setStyleSheet(R"(
      QPushButton {
        color: #6f7883;
        border: none;
        background: none;
        font-size: 58px;
        font-weight: 600;
        padding: 12px 36px 12px 28px;
        border-radius: 20px;
      }
      QPushButton:checked {
        color: #eef1f4;
        background-color: #1d2126;
        border-right: 8px solid #f4c21b;
        padding-right: 28px;
      }
      QPushButton:pressed {
        color: #cdd3da;
      }
    )");
    btn->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
    nav_btns->addButton(btn);
    sidebar_layout->addWidget(btn, 0, Qt::AlignRight);

    const int lr_margin = (name != tr("Network") || isNpilot()) ? 50 : 0;  // Network panel handles its own margins
    panel->setContentsMargins(lr_margin, 25, lr_margin, 25);

    QWidget *page = panel;
    if (name != "nTune") {
      page = new QWidget(this);
      QVBoxLayout *page_layout = new QVBoxLayout(page);
      page_layout->setContentsMargins(0, 0, 0, 0);
      page_layout->setSpacing(0);
      QHBoxLayout *title_row = new QHBoxLayout();
      title_row->setContentsMargins(std::max(lr_margin, 50), 40, std::max(lr_margin, 50), 0);
      QLabel *panel_title = new QLabel(name);
      panel_title->setStyleSheet("font-size: 64px; font-weight: 700; background-color: transparent;");
      title_row->addWidget(panel_title);
      title_row->addStretch(1);
      if (panel == device && isNpilot()) {
        QLabel *serial = new QLabel(QString::fromStdString(Params().get("HardwareSerial")));
        serial->setStyleSheet(controlValueStyle() + " color: #9aa4b0; background-color: transparent;");
        title_row->addWidget(serial, 0, Qt::AlignBottom);
      }
      page_layout->addLayout(title_row);
      page_layout->addWidget(panel, 1);
    }
    ScrollView *panel_frame = new ScrollView(page, this);
    panel_widget->addWidget(panel_frame);

    QObject::connect(btn, &QPushButton::clicked, [=, w = panel_frame]() {
      btn->setChecked(true);
      panel_widget->setCurrentWidget(w);
    });
  }
  if (isNpilot()) {
    focus_proc = new QProcess(this);
    QObject::connect(focus_proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [=](int code, QProcess::ExitStatus st) {
      QString out = QString::fromUtf8(focus_proc->readAllStandardOutput());
      QString app = QRegularExpression("mFocusedApp=ActivityRecord\\{\\S+ \\S+ (\\S+)").match(out).captured(1);
      if (st != QProcess::NormalExit || code != 0 || app.isEmpty() || app == "com.npilot.home/.HomeActivity") {
        android_settings_open = false;
      }
    });
    QObject::connect(focus_proc, &QProcess::errorOccurred, [=](QProcess::ProcessError err) {
      if (err == QProcess::FailedToStart) android_settings_open = false;
    });
  }
  sidebar_layout->setContentsMargins(50, 50, 100, 50);

  // main settings layout, sidebar + main panel
  QHBoxLayout *main_layout = new QHBoxLayout(this);

  sidebar_widget->setFixedWidth(500);
  main_layout->addWidget(sidebar_widget);
  main_layout->addWidget(panel_widget);

  setStyleSheet(R"(
    * {
      color: white;
      font-size: 50px;
    }
    SettingsWindow {
      background-color: black;
    }
    QStackedWidget, ScrollView {
      background-color: #1d2126;
      border-radius: 30px;
    }
  )");
}


static QStringList get_list(const char* path)
{
  QStringList stringList;
  QFile textFile(path);
  if(textFile.open(QIODevice::ReadOnly))
  {
      QTextStream textStream(&textFile);
      while (true)
      {
        QString line = textStream.readLine();
        if (line.isNull())
            break;
        else
            stringList.append(line);
      }
  }

  return stringList;
}

CommunityPanel::CommunityPanel(SettingsWindow *parent) : ListWidget(parent) {

  QString selected_car = QString::fromStdString(Params().get("SelectedCar_v2"));

  QString car_desc = selected_car;
  if (car_desc.isEmpty()) {
    std::string cp_bytes = params.get("CarParamsPersistent");
    if (!cp_bytes.empty()) {
      try {
        AlignedBuffer aligned_buf;
        capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
        car_desc = tr("%1 · auto-detected").arg(QString::fromStdString(cmsg.getRoot<cereal::CarParams>().getCarFingerprint()));
      } catch (kj::Exception) {}
    }
  }
  auto changeCar = new ButtonControl(tr("Select your car"), tr("CHANGE"), car_desc);

  connect(changeCar, &ButtonControl::clicked, [=]() {
    CarSelectDialog dialog(get_list(Params().getParamPath("SupportedCars").c_str()), selected_car, this);
    if (dialog.exec() && dialog.selection != selected_car) {
      Params().put("SelectedCar_v2", dialog.selection.toStdString());

      qApp->exit(18);
      watchdog_kick(0);
    }
  });
  // param, title, desc, icon, restart needed
  using ToggleDef = std::tuple<QString, QString, QString, QString, bool>;
  auto add_toggles = [&](const std::vector<ToggleDef> &defs) {
    for (auto &[param, title, desc, icon, needs_restart] : defs) {
      // nPilotOS has no driver camera stream (the UI would wait on it in reverse)
      if (isNpilot() && param == "DriverCameraOnReverse") continue;
      // loggerd always runs on comma devices; the toggle only gates it on nPilotOS
      if (!isNpilot() && (param == "NpilotLogging" || param == "NpilotRecordVideo")) continue;
      auto toggle = new ParamControl(param, title, desc, icon, this);

      bool locked = params.getBool((param + "Lock").toStdString());
      toggle->setEnabled(!locked);

      if (needs_restart && !locked) {
        restartOnChange(toggle, param);
      }

      addItem(toggle);
      toggles[param.toStdString()] = toggle;
    }
  };

  // ---- Vehicle
  addHeader(tr("Vehicle"));
  addItem(changeCar);
  detectedSetup = new LabelControl(tr("Detected setup"), "", "", this);
  connect(detectedSetup->addInfoButton(), &QPushButton::clicked, [=]() {
    updateToggles();
    ConfirmationDialog::rich(detected_setup_info, this);
  });
  addItem(detectedSetup);
  add_toggles({
    {
      "IsLdwsCar",
      tr("LDWS only"),
      tr("If your car only supports LDWS, turn it on."),
      "../assets/offroad/icon_warning.png",
      true,
    },
  });

  // ---- Cruise
  addHeader(tr("Cruise"));
  longMethod = new ButtonControl(tr("openpilot longitudinal control method"), tr("CHANGE"), "", this);
  connect(longMethod, &ButtonControl::clicked, this, &CommunityPanel::selectLongMethod);
  connect(longMethod->addInfoButton(), &QPushButton::clicked, [=]() {
    updateToggles();
    ConfirmationDialog::rich(long_method_info, this);
  });
  addItem(longMethod);
  add_toggles({
    {
      "CruiseStateControl",
      tr("openpilot manages cruise on/off, gap and set speed"),
      tr("For CAN cars with openpilot longitudinal control. openpilot manages cruise on/off, gap and set speed in place of stock SCC."),
      "../assets/offroad/icon_road.png",
      true,
    },
    {
      "SyncSetSpeedWhileGas",
      tr("Sync set speed while gas pressed"),
      tr("The set speed is synchronized with the current speed while pressing the gas pedal."),
      "../assets/offroad/icon_road.png",
      true,
    },
    {
      "Autospeed",
      tr("Autospeed"),
      tr("Follows the driving model: stops at red lights, slows for the road and curves ahead. "
         "Off keeps only lead following and the set speed."),
      "../assets/offroad/icon_road.png",
      false,
    },
  });
  // LongitudinalPersonality (0 aggressive, 1 standard): npilot sets the following distance with the distance button
  // (leadDistanceBars), so the personality only sets the planner's jerk weight and upstream's accel boost (8ca7fef60).
  // Relaxed would be Standard without the boost, it is not offered.
  addItem(new ButtonParamControl("LongitudinalPersonality", tr("Driving Personality"),
                                 tr("How eagerly it accelerates. Standard is recommended. Distance is set with the wheel button."),
                                 "../assets/offroad/icon_road.png", {tr("Aggressive"), tr("Standard")}));

  // ---- Display and alerts
  addHeader(tr("Display and alerts"));
  auto metric = new ParamControl("IsMetric", tr("Use Metric System"), tr("Display speed in km/h instead of mph."),
                                 "../assets/icons/metric.png", this);
  applyMetricNow(metric);
  restartOnChange(metric, "IsMetric");
  addItem(metric);
  toggles["IsMetric"] = metric;
  add_toggles({
    {
      "HapticFeedbackWhenSpeedCamera",
      tr("Haptic feedback (speed-cam alert)"),
      tr("Haptic feedback when a speed camera is detected"),
      "../assets/offroad/icon_openpilot.png",
      true,
    },
    /*{
      "UseExternalNaviRoutes",
      tr("Use external navi routes"),
      "",
      "../assets/offroad/icon_openpilot.png",
    },*/
    {
      "DriverCameraOnReverse",
      tr("Driver Camera On Reverse"),
      tr("Displays the driver camera when in reverse."),
      "../assets/icons/eye_open.png",
      false,
    },
  });

  // ---- Recording (nPilotOS: loggerd and video recording are off unless turned on here)
  if (isNpilot()) {
    addHeader(tr("Recording"));
    add_toggles({
      {
        "NpilotLogging",
        tr("Record drive logs"),
        tr("Records rlog/qlog while driving (no video)."),
        "../assets/offroad/icon_openpilot.png",
        false,
      },
      {
        "NpilotRecordVideo",
        tr("Record drive video"),
        tr("Records road and wide road video (HEVC, 20 Mbps each) with the logs, for analysis. Uses about 300 MB of storage a minute."),
        "../assets/offroad/icon_openpilot.png",
        false,
      },
      /*{
        "SendCarParamLogs",
        tr("Send car param logs (for debugging)"),
        tr(""),
        "../assets/icon_openpilot.png",
      },*/
    });
  }

  /*connect(toggles["SccOnBus2"], &ToggleControl::toggleFlipped, [=]() {
    updateToggles();
  });*/
}

class RestartWarningDialog : public DialogBase {
public:
  RestartWarningDialog(const QString &title, const QString &body, const QString &cancel, const QString &confirm, QWidget *parent)
      : DialogBase(parent) {
    QFrame *box = new QFrame(this);
    box->setObjectName("box");
    box->setStyleSheet(R"(
      #box { background-color: #1d2126; border: 2px solid rgba(255, 159, 67, 0.45); border-radius: 30px; }
      QLabel { background-color: transparent; border: none; }
      #title { font-size: 54px; font-weight: 700; color: #ff9f43; }
      #body { font-size: 46px; color: #cdd3da; }
      QPushButton { height: 130px; font-size: 46px; }
      #confirm_btn { color: #ff9f43; border: 2px solid rgba(255, 159, 67, 0.45); }
    )");
    QVBoxLayout *v = new QVBoxLayout(box);
    v->setContentsMargins(60, 56, 60, 48);
    v->setSpacing(0);

    QPixmap icon = QPixmap("../assets/offroad/icon_warning.png").scaledToWidth(120, Qt::SmoothTransformation);
    QPainter p(&icon);
    p.setCompositionMode(QPainter::CompositionMode_SourceIn);
    p.fillRect(icon.rect(), QColor(0xff, 0x9f, 0x43));
    p.end();
    QLabel *icon_label = new QLabel;
    icon_label->setPixmap(icon);
    v->addWidget(icon_label, 0, Qt::AlignHCenter);
    v->addSpacing(28);

    QLabel *title_label = new QLabel(title);
    title_label->setObjectName("title");
    v->addWidget(title_label, 0, Qt::AlignHCenter);
    v->addSpacing(18);

    QLabel *body_label = new QLabel(body);
    body_label->setObjectName("body");
    body_label->setWordWrap(true);
    body_label->setAlignment(Qt::AlignHCenter);
    v->addWidget(body_label);
    v->addSpacing(50);

    QHBoxLayout *buttons = new QHBoxLayout;
    buttons->setSpacing(30);
    QPushButton *cancel_btn = new QPushButton(cancel);
    QPushButton *confirm_btn = new QPushButton(confirm);
    confirm_btn->setObjectName("confirm_btn");
    buttons->addWidget(cancel_btn);
    buttons->addWidget(confirm_btn);
    v->addLayout(buttons);
    QObject::connect(cancel_btn, &QPushButton::clicked, this, &QDialog::reject);
    QObject::connect(confirm_btn, &QPushButton::clicked, this, &QDialog::accept);

    QVBoxLayout *outer = new QVBoxLayout(this);
    outer->setContentsMargins(380, 0, 380, 0);
    outer->addStretch(1);
    outer->addWidget(box);
    outer->addStretch(1);
  }
};

void CommunityPanel::restartOnChange(ParamControl *toggle, const QString &param) {
  toggle->setCheck([=](bool) {
    return !uiState()->engaged() ||
           RestartWarningDialog(tr("openpilot will disengage"), tr("Applying this restarts openpilot. Apply now?"),
                                tr("Cancel"), tr("Restart"), this).exec();
  });
  QObject::connect(toggle, &ParamControl::toggleFlipped, [=](bool state) {
    if (uiState()->scene.started && params.getBool(param.toStdString()) == state) {
      params.putBool("OnroadCycleRequested", true);
    }
  });
}

JetlinkPanel::JetlinkPanel(QWidget *parent) : ListWidget(parent) {
  server = new ButtonControl(tr("External model server"), tr("CHANGE"),
                             tr("Runs a larger driving model on an inference device with Jetlink. If it is connected before you engage, it drives. "
                                "If the connection is lost, the built-in model takes over until you disengage."), this);
  connect(server, &ButtonControl::clicked, this, &JetlinkPanel::selectServer);
  addItem(server);

  hub = new JetlinkHub(this);
  addItem(hub);

  timer = new QTimer(this);
  timer->setInterval(1000);
  connect(timer, &QTimer::timeout, this, &JetlinkPanel::refresh);
}

void JetlinkPanel::showEvent(QShowEvent *event) {
  refresh();
  timer->start();
}

void JetlinkPanel::hideEvent(QHideEvent *event) {
  timer->stop();
}

void JetlinkPanel::refresh() {
  const QString address = QString::fromStdString(params.get("JetlinkAddress"));
  const std::string state = params.get("JetlinkStatus");
  server->setValue(address.isEmpty() ? tr("Off") : address.toLower() == "auto" ? tr("Automatic (USB or Ethernet)") : address);
  hub->refresh(uiState()->scene.pandaType != cereal::PandaState::PandaType::UNKNOWN,
               uiState()->scene.started && (state == "running" || state == "ready"));
}

void JetlinkPanel::selectServer() {
  const QString current = QString::fromStdString(params.get("JetlinkAddress"));
  const bool automatic = current.toLower() == "auto";
  const QString off = tr("Off"), lan = tr("Automatic (USB or Ethernet)"), enter = tr("Enter an address");
  QStringList options = {off, lan};
  if (!current.isEmpty() && !automatic) options << current;
  options << enter;
  const QString selection = MultiOptionDialog::getSelection(tr("External model server"), options,
                                                            current.isEmpty() ? off : automatic ? lan : current, this);
  if (selection.isEmpty()) return;
  QString address = selection == off ? "" : selection == lan ? "auto" : selection;
  if (selection == enter) {
    address = InputDialog::getText(tr("External model server"), this, tr("IP address or address:port"),
                                   false, 1, automatic ? "" : current).trimmed();
    if (address.isEmpty()) return;
  }
  if (address == current) return;
  if (uiState()->engaged() &&
      !RestartWarningDialog(tr("openpilot will disengage"), tr("Applying this restarts openpilot. Apply now?"),
                            tr("Cancel"), tr("Restart"), this).exec()) return;
  if (address.isEmpty()) params.remove("JetlinkAddress");
  else params.put("JetlinkAddress", address.toStdString());
  params.remove("JetlinkStatus");
  if (uiState()->scene.started) params.putBool("OnroadCycleRequested", true);
  refresh();
}

void CommunityPanel::showEvent(QShowEvent *event) {
  updateToggles();
}

namespace {
constexpr uint32_t HYUNDAI_CANFD_LKA_STEERING = 1U;
constexpr uint32_t HYUNDAI_CANFD = 1U << 13;
constexpr uint32_t HYUNDAI_CANFD_CAMERA_SCC = 1U << 3;
constexpr uint32_t HYUNDAI_CAMERA_SCC = 1U << 15;
constexpr uint32_t HYUNDAI_CANFD_ANGLE_STEERING = 1U << 30;
constexpr uint32_t HYUNDAI_EX_CCNC = 1U << 5;
constexpr uint32_t HYUNDAI_EX_CCNC_LKA_ALT_BUTTONS = 1U << 6;
constexpr uint32_t HYUNDAI_EX_SCC_ON_BUS2 = 1U << 7;

QString info_title(const QString &title) {
  return "<div style=\"font-size: 54px; font-weight: 600; color: #ffffff; margin-bottom: 20px;\">" + title + "</div>";
}

QString info_row(const QString &name, const QString &text) {
  return "<tr><td style=\"padding: 7px 36px 7px 0; font-size: 40px; color: #e6e9ec; font-weight: 600; white-space: nowrap;\">" + name +
         "</td><td style=\"padding: 7px 0; font-size: 40px;\">" + text + "</td></tr>";
}

QString info_note(const QString &text) {
  return "<div style=\"margin-top: 16px; font-size: 38px; color: #9aa4b0;\">" + text + "</div>";
}
}

void CommunityPanel::updateToggles() {
  QString reason = tr("Connect your car so openpilot can check support.");
  QString alpha_short = tr("connect your car to check");
  QString setup_text = tr("Not detected yet");
  QStringList setup_rows;
  bool cp_known = false, hyundai = false, canfd = false, op_long = false, alpha_available = false, camera_scc = false;
  const auto cp_bytes = params.get("CarParamsPersistent");
  if (!cp_bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
      const auto CP = cmsg.getRoot<cereal::CarParams>();
      reason = CP.getAlphaLongitudinalAvailable() ? QString() : tr("Unavailable for the detected vehicle configuration.");
      alpha_short = tr("unavailable for this car");

      cp_known = true;
      hyundai = CP.getBrand() == "hyundai";
      op_long = CP.getOpenpilotLongitudinalControl();
      alpha_available = CP.getAlphaLongitudinalAvailable();
      const uint32_t flags = CP.getFlags(), ex_flags = CP.getExFlags();
      const int scc_bus = CP.getSccBus();
      canfd = hyundai && (flags & HYUNDAI_CANFD);
      const bool lka_steering = canfd && (flags & HYUNDAI_CANFD_LKA_STEERING);
      const bool ccnc = hyundai && (ex_flags & (HYUNDAI_EX_CCNC | HYUNDAI_EX_CCNC_LKA_ALT_BUTTONS));
      camera_scc = hyundai && (canfd ? (flags & HYUNDAI_CANFD_CAMERA_SCC) && !(ex_flags & HYUNDAI_EX_SCC_ON_BUS2)
                                     : (flags & HYUNDAI_CAMERA_SCC));
      if (reason.isEmpty() && canfd && scc_bus == 2) {
        bool adas_fw = false;
        for (const auto &fw : CP.getCarFw()) adas_fw |= fw.getEcu() == cereal::CarParams::Ecu::ADAS;
        if (!adas_fw) {
          reason = tr("Connect your car so openpilot can check support.");
          alpha_short = tr("connect your car to check");
        }
      }

      QString long_text, long_desc;
      if (op_long && scc_bus == 2) {
        long_text = tr("openpilot long");
        long_desc = tr("openpilot, SCC on BUS 2 (always on)");
      } else if (op_long && !alpha_available) {
        long_text = tr("openpilot long");
        long_desc = tr("openpilot long");
      } else if (op_long) {
        long_text = tr("openpilot long");
        long_desc = lka_steering ? tr("openpilot Alpha, ADAS ECU disabled") : tr("openpilot Alpha, radar disabled");
      } else {
        long_text = tr("Stock SCC");
        long_desc = alpha_available ? tr("Stock SCC, openpilot Alpha available") : tr("Stock SCC, openpilot Alpha unavailable");
      }

      if (hyundai) {
        QString steering = lka_steering ? tr("LKA steering (HDA2)") : tr("LFA steering");
        if (flags & HYUNDAI_CANFD_ANGLE_STEERING) steering += tr(", angle");
        QString scc;
        if (scc_bus == 2) {
          scc = camera_scc ? tr("Camera SCC") : tr("SCC on BUS 2");
        } else {
          scc = lka_steering ? tr("ADAS SCC") : tr("Radar SCC");
        }
        const QString bus = canfd ? QStringLiteral("CAN-FD") : QStringLiteral("CAN");
        setup_text = QString("%1%2%3 · %4").arg(bus, lka_steering ? QStringLiteral(" HDA2") : QString(),
                                                 ccnc ? QStringLiteral(" ccNC") : QString(), long_text);
        setup_rows << info_row(tr("Bus"), bus);
        if (canfd) setup_rows << info_row(tr("Steering"), steering);
        setup_rows << info_row(QStringLiteral("SCC"), scc);
        if (ccnc) setup_rows << info_row(tr("Cluster"), QStringLiteral("ccNC"));
      } else {
        setup_text = long_text;
      }
      setup_rows << info_row(tr("Longitudinal"), long_desc);
    } catch (kj::Exception) {}
  }
  if (params.getBool("IsReleaseBranch")) {
    reason = tr("Unavailable on release branches.");
    alpha_short = tr("unavailable on release branches");
  }

  detectedSetup->setText(setup_text);
  detected_setup_info = info_title(tr("Detected setup")) +
                        (setup_rows.isEmpty() ? QString()
                                              : "<table cellspacing=\"0\" cellpadding=\"0\">" + setup_rows.join("") + "</table>") +
                        info_note(setup_rows.isEmpty() ? tr("Connect your car so openpilot can detect it.")
                                                       : tr("Detected at the last start. Changes apply from the next start."));

  const bool scc_on_bus2 = params.getBool("SccOnBus2");
  long_alpha_reason = reason;
  long_camera_scc = camera_scc && !scc_on_bus2;
  long_auto = cp_known && !hyundai && op_long && !alpha_available;
  long_hyundai = !cp_known || hyundai;

  const bool long_next = op_long || scc_on_bus2 || (reason.isEmpty() && params.getBool("AlphaLongitudinalEnabled"));
  toggles.at("IsLdwsCar")->setVisible(!cp_known || (hyundai && !canfd) || params.getBool("IsLdwsCar"));
  toggles.at("CruiseStateControl")->setVisible((hyundai && !canfd && long_next) || params.getBool("CruiseStateControl"));

  const QString alpha_note = long_camera_scc || long_auto ? QString() : reason;
  long_method_info = info_title(tr("openpilot longitudinal control method")) + "<table cellspacing=\"0\" cellpadding=\"0\">" +
                     info_row(tr("Off (stock SCC)"), tr("Stock cruise controls acceleration and braking."));
  if (long_hyundai) {
    long_method_info += info_row(tr("SCC rewired (BUS 2)"),
                                 tr("Hyundai, Kia and Genesis only. For cars with SCC moved to BUS 2. openpilot always controls acceleration and braking. "
                                    "CAN FD HDA2 cars are handled as LFA steering."));
  }
  long_method_info += info_row(tr("Alpha longitudinal control"),
                               tr("openpilot controls acceleration and braking in place of stock cruise. On Hyundai, Kia and Genesis, the radar or ADAS ECU is blocked when openpilot starts.") +
                               "<br><span style=\"color: #ff5f57; font-weight: 600;\">" + tr("Stock AEB may be disabled.") + "</span>" +
                               (alpha_note.isEmpty() ? QString() : "<br><span style=\"color: #ff9f43;\">" + alpha_note + "</span>")) +
                      info_row(tr("Camera SCC"), tr("openpilot controls acceleration and braking automatically. No selection needed.")) +
                      "</table>";
  longMethod->setValue(long_camera_scc ? tr("Camera SCC (automatic)") : long_auto ? tr("openpilot long") : currentLongMethod());
  longMethod->setDescription(alpha_note.isEmpty() ? QString()
                             : "<span style=\"color: #ff9f43;\">" + tr("Alpha longitudinal control") + ": " + alpha_short + "</span>");
  longMethod->setEnabled(!params.getBool("AlphaLongitudinalEnabledLock"));
}

QString CommunityPanel::currentLongMethod() {
  if (long_hyundai && params.getBool("SccOnBus2")) return tr("SCC rewired (BUS 2)");
  if (params.getBool("AlphaLongitudinalEnabled")) return tr("Alpha longitudinal control");
  return tr("Off (stock SCC)");
}

void CommunityPanel::selectLongMethod() {
  updateToggles();

  const QString off = tr("Off (stock SCC)"), rewired = tr("SCC rewired (BUS 2)"), alpha = tr("Alpha longitudinal control");
  QStringList options = {off};
  if (long_hyundai) options << rewired;
  options << alpha;
  const QStringList disabled = long_alpha_reason.isEmpty() ? QStringList() : QStringList{alpha};

  const QString current = long_auto ? tr("openpilot long") : currentLongMethod();
  const QString selection = MultiOptionDialog::getSelection(tr("openpilot longitudinal control method"), options, current, this, disabled);
  if (selection.isEmpty() || selection == current) return;

  if (selection == alpha) {
    const QString content("<body><h2 style=\"text-align: center;\">" + alpha + "</h2><br>"
                          "<p style=\"text-align: center; margin: 0 128px; font-size: 50px;\">" +
                          tr("Off by default. When enabled, openpilot controls acceleration and braking in place of stock ACC to maintain set speed and following distance.<br>"
                             "On Hyundai and Kia CAN FD cars, the LFA button still controls steering separately (MADS).<br>"
                             "Changing this setting restarts openpilot if the ignition is on. Stock automatic emergency braking (AEB) may be disabled.") +
                          "</p></body>");
    if (!ConfirmationDialog(content, tr("Enable"), tr("Cancel"), true, this).exec()) return;
  }
  if (uiState()->engaged() &&
      !RestartWarningDialog(tr("openpilot will disengage"), tr("Applying this restarts openpilot. Apply now?"),
                            tr("Cancel"), tr("Restart"), this).exec()) {
    return;
  }

  params.putBool("SccOnBus2", selection == rewired);
  params.putBool("AlphaLongitudinalEnabled", selection == alpha);
  if (uiState()->scene.started && currentLongMethod() == selection) params.putBool("OnroadCycleRequested", true);
  updateToggles();
}

class CarOptionButton : public QPushButton {
public:
  CarOptionButton(const QString &primary, const QString &secondary, bool vertical, int height, QWidget *parent = nullptr)
      : QPushButton(parent), vertical(vertical) {
    setCheckable(!vertical);
    setFixedHeight(height);
    primary_label = new QLabel(primary);
    secondary_label = new QLabel(secondary);
    QBoxLayout *layout = vertical ? static_cast<QBoxLayout *>(new QVBoxLayout(this)) : new QHBoxLayout(this);
    layout->setContentsMargins(vertical ? 36 : 44, 0, 44, 0);
    layout->setSpacing(vertical ? 2 : 24);
    if (vertical) layout->addStretch(1);
    for (QLabel *l : {primary_label, secondary_label}) {
      l->setAttribute(Qt::WA_TransparentForMouseEvents);
      layout->addWidget(l, 0, vertical ? Qt::AlignLeft : Qt::AlignVCenter);
      if (!vertical && l == primary_label) layout->addStretch(1);
    }
    if (vertical) layout->addStretch(1);
    QObject::connect(this, &QPushButton::toggled, [=]() { refresh(); });
    refresh();
  }

  void setHighlight(bool on) {
    highlight = on;
    refresh();
  }

private:
  void refresh() {
    bool filled = isChecked();
    QString background = filled ? "#f4c21b" : "#262b31";
    QString border = highlight && !filled ? "3px solid #f4c21b" : "3px solid transparent";
    QString pressed = filled ? "#e0b012" : "#333a42";
    setStyleSheet(QString("QPushButton { background-color: %1; border: %2; border-radius: 24px; } QPushButton:pressed { background-color: %3; }")
                    .arg(background, border, pressed));
    QString main_color = filled ? "#22272d" : (highlight ? "#f4c21b" : "#eef1f4");
    QString sub_color = filled ? "#4a4030" : "#8a939d";
    primary_label->setStyleSheet(QString("background: transparent; border: none; font-size: %1px; font-weight: %2; color: %3;")
                                   .arg(46).arg(vertical || filled ? 600 : 400).arg(main_color));
    secondary_label->setStyleSheet(QString("background: transparent; border: none; font-size: %1px; font-weight: 400; color: %2;")
                                     .arg(vertical ? 30 : 38).arg(sub_color));
  }

  bool vertical;
  bool highlight = false;
  QLabel *primary_label;
  QLabel *secondary_label;
};

static int carTextWidth(const QString &text, int pixel_size, bool bold) {
  QFont font("Inter");
  font.setPixelSize(pixel_size);
  font.setWeight(bold ? QFont::DemiBold : QFont::Normal);
  return QFontMetrics(font).horizontalAdvance(text);
}

CarSelectDialog::CarSelectDialog(const QStringList &cars, const QString &current, QWidget *parent)
    : DialogBase(parent), selection(current), current(current) {
  for (const QString &car : cars) {
    if (!car.trimmed().isEmpty()) cars_by_make[car.section(' ', 0, 0)].append(car);
  }
  QStringList makes;
  for (const QString &pinned : {"Hyundai", "Kia", "Genesis"}) {
    if (cars_by_make.contains(pinned)) makes.append(pinned);
  }
  QStringList others;
  for (const QString &make : cars_by_make.keys()) {
    if (!makes.contains(make)) others.append(make);
  }
  std::sort(others.begin(), others.end(), [](const QString &a, const QString &b) {
    return a.normalized(QString::NormalizationForm_D).toLower() < b.normalized(QString::NormalizationForm_D).toLower();
  });
  makes += others;

  QFrame *container = new QFrame(this);
  container->setObjectName("container");
  container->setStyleSheet(R"(
    #container { background-color: #1d2126; border-radius: 30px; }
    QLabel { background: transparent; border: none; }
    #title { font-size: 60px; font-weight: 600; color: #eef1f4; }
    #subtitle { font-size: 38px; color: #8a939d; }
    #back_btn { font-size: 44px; font-weight: 600; border-radius: 50px; background-color: #2f353c; }
    #back_btn:pressed { background-color: #3a4149; }
    #cancel_btn, #confirm_btn { font-size: 50px; }
    #confirm_btn:disabled { color: #6f7883; background-color: #262b31; border: none; }
    #confirm_btn:enabled { color: #f4c21b; background-color: #2f353c; border: 2px solid rgba(244, 194, 27, 0.45); }
    #confirm_btn:enabled:pressed { background-color: #3a4149; }
  )");
  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(60, 50, 60, 50);
  main_layout->setSpacing(0);

  group = new QButtonGroup(this);
  group->setExclusive(true);
  pages = new QStackedWidget;
  pages->setStyleSheet("QStackedWidget { background: transparent; border-radius: 0px; }");

  QWidget *make_page = new QWidget;
  QVBoxLayout *make_layout = new QVBoxLayout(make_page);
  make_layout->setContentsMargins(0, 0, 0, 0);
  make_layout->setSpacing(0);
  QWidget *make_header = new QWidget;
  make_header->setFixedHeight(100);
  QHBoxLayout *make_header_layout = new QHBoxLayout(make_header);
  make_header_layout->setContentsMargins(0, 0, 0, 0);
  make_header_layout->setSpacing(36);
  QLabel *title = new QLabel(tr("Select your car"));
  title->setObjectName("title");
  make_header_layout->addWidget(title);
  QLabel *subtitle = new QLabel(tr("Choose the manufacturer, then the model"));
  subtitle->setObjectName("subtitle");
  make_header_layout->addWidget(subtitle);
  make_header_layout->addStretch(1);
  make_layout->addWidget(make_header);
  make_layout->addSpacing(30);

  QWidget *grid_widget = new QWidget;
  QVBoxLayout *grid_outer = new QVBoxLayout(grid_widget);
  grid_outer->setContentsMargins(0, 0, 28, 0);
  grid_outer->setSpacing(18);

  CarOptionButton *auto_btn = new CarOptionButton(tr("Auto detect"), tr("Identify the car automatically when it starts"), false, 108);
  auto_btn->setChecked(current.isEmpty());
  group->addButton(auto_btn);
  QObject::connect(auto_btn, &QPushButton::toggled, [=](bool checked) { if (checked) select(""); });
  grid_outer->addWidget(auto_btn);

  QGridLayout *grid = new QGridLayout;
  grid->setSpacing(18);
  int tile_width = 0;
  for (const QString &make : makes) {
    tile_width = std::max(tile_width, carTextWidth(make, 46, true) + 36 + 44 + 6 + 8);
  }
  const int grid_width = parent->window()->width() - 2 * 50 - 2 * 60 - 28;
  const int columns = std::clamp((grid_width + 18) / (tile_width + 18), 3, 5);
  for (int i = 0; i < makes.size(); i++) {
    const QString make = makes[i];
    auto tile = new CarOptionButton(make, tr("%1 models").arg(cars_by_make[make].size()), true, 118);
    make_tiles[make] = tile;
    QObject::connect(tile, &QPushButton::clicked, [=]() { showMake(make); });
    grid->addWidget(tile, i / columns, i % columns);
  }
  for (int c = 0; c < columns; c++) grid->setColumnStretch(c, 1);
  grid_outer->addLayout(grid);
  grid_outer->addStretch(1);

  ScrollView *make_scroll = new ScrollView(grid_widget, this);
  make_scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  make_layout->addWidget(make_scroll, 1);
  pages->addWidget(make_page);

  QWidget *model_page = new QWidget;
  QVBoxLayout *model_page_layout = new QVBoxLayout(model_page);
  model_page_layout->setContentsMargins(0, 0, 0, 0);
  model_page_layout->setSpacing(0);
  QWidget *model_header = new QWidget;
  model_header->setFixedHeight(100);
  QHBoxLayout *header = new QHBoxLayout(model_header);
  header->setContentsMargins(0, 0, 0, 0);
  header->setSpacing(36);
  QPushButton *back_btn = new QPushButton(tr("← Back"));
  back_btn->setObjectName("back_btn");
  back_btn->setFixedSize(260, 100);
  QObject::connect(back_btn, &QPushButton::clicked, [=]() { pages->setCurrentIndex(0); });
  header->addWidget(back_btn);
  make_title = new QLabel;
  make_title->setObjectName("title");
  header->addWidget(make_title);
  make_count = new QLabel;
  make_count->setObjectName("subtitle");
  header->addWidget(make_count);
  header->addStretch(1);
  model_page_layout->addWidget(model_header);
  model_page_layout->addSpacing(30);

  QWidget *model_list = new QWidget;
  model_layout = new QGridLayout(model_list);
  model_layout->setContentsMargins(0, 0, 28, 0);
  model_layout->setSpacing(16);
  model_layout->setColumnStretch(0, 1);
  model_layout->setColumnStretch(1, 1);
  model_scroll = new ScrollView(model_list, this);
  model_scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  model_page_layout->addWidget(model_scroll, 1);
  pages->addWidget(model_page);

  main_layout->addWidget(pages, 1);
  main_layout->addSpacing(36);

  QHBoxLayout *buttons = new QHBoxLayout;
  buttons->setSpacing(50);
  QPushButton *cancel_btn = new QPushButton(tr("Cancel"));
  cancel_btn->setObjectName("cancel_btn");
  cancel_btn->setFixedHeight(130);
  confirm_btn = new QPushButton(tr("Select"));
  confirm_btn->setObjectName("confirm_btn");
  confirm_btn->setFixedHeight(130);
  confirm_btn->setEnabled(false);
  QObject::connect(cancel_btn, &QPushButton::clicked, this, &QDialog::reject);
  QObject::connect(confirm_btn, &QPushButton::clicked, this, &QDialog::accept);
  buttons->addWidget(cancel_btn);
  buttons->addWidget(confirm_btn);
  main_layout->addLayout(buttons);

  QVBoxLayout *outer = new QVBoxLayout(this);
  outer->setContentsMargins(50, 50, 50, 50);
  outer->addWidget(container);

  select(current);
}

void CarSelectDialog::select(const QString &car) {
  selection = car;
  QString make = car.section(' ', 0, 0);
  for (auto it = make_tiles.begin(); it != make_tiles.end(); ++it) {
    it.value()->setHighlight(!car.isEmpty() && it.key() == make);
  }
  confirm_btn->setEnabled(selection != current);
}

void CarSelectDialog::showMake(const QString &make) {
  while (QLayoutItem *item = model_layout->takeAt(0)) {
    delete item->widget();
    delete item;
  }
  for (int r = 0; r < model_layout->rowCount(); r++) model_layout->setRowStretch(r, 0);

  const QStringList &cars = cars_by_make[make];
  make_title->setText(make);
  make_count->setText(tr("%1 models").arg(cars.size()));

  static const QRegularExpression years_re("(?<= )(\\d{4}-\\d{2}|\\d{4})(,|$)");
  static const QRegularExpression years_only_re("^(\\d{4}-\\d{2}|\\d{4})$");
  const int column_width = (pages->width() - 28 - model_layout->horizontalSpacing()) / 2;
  int grid_row = 0;
  CarOptionButton *half_row = nullptr;
  QPointer<CarOptionButton> selected_btn;
  for (const QString &car : cars) {
    QString model = car.mid(make.length() + 1);
    QString years;
    QRegularExpressionMatch m = years_re.match(model);
    if (m.hasMatch() && m.capturedStart() > 0) {
      years = model.mid(m.capturedStart());
      model = model.left(m.capturedStart() - 1);
    } else if (years_only_re.match(model).hasMatch()) {
      years = model;
      model = make;
    }
    auto row = new CarOptionButton(model, years, false, 104);
    row->setChecked(car == selection);
    if (car == selection) selected_btn = row;
    group->addButton(row);
    QObject::connect(row, &QPushButton::toggled, [=](bool checked) { if (checked) select(car); });
    int needed = 44 + 44 + 6 + 8 + carTextWidth(model, 46, true) + (years.isEmpty() ? 0 : 24 + carTextWidth(years, 38, false));
    if (needed > column_width) {
      if (half_row) {
        model_layout->removeWidget(half_row);
        model_layout->addWidget(half_row, grid_row++, 0, 1, 2);
        half_row = nullptr;
      }
      model_layout->addWidget(row, grid_row++, 0, 1, 2);
    } else if (half_row) {
      model_layout->addWidget(row, grid_row++, 1);
      half_row = nullptr;
    } else {
      model_layout->addWidget(row, grid_row, 0);
      half_row = row;
    }
  }
  model_layout->setRowStretch(model_layout->rowCount(), 1);

  pages->setCurrentIndex(1);
  model_scroll->verticalScrollBar()->setValue(0);
  if (selected_btn) {
    QTimer::singleShot(0, this, [=]() { model_scroll->ensureWidgetVisible(selected_btn, 0, 200); });
  }
}

SelectCar::SelectCar(QWidget* parent): QWidget(parent) {

  QVBoxLayout* main_layout = new QVBoxLayout(this);
  main_layout->setMargin(20);
  main_layout->setSpacing(20);

  // Back button
  QPushButton* back = new QPushButton(tr("Back"));
  back->setObjectName("back_btn");
  back->setFixedSize(500, 100);
  connect(back, &QPushButton::clicked, [=]() { emit backPress(); });
  main_layout->addWidget(back, 0, Qt::AlignLeft);

  QListWidget* list = new QListWidget(this);
  list->setStyleSheet("QListView {padding: 40px; background-color: #262b31; border-radius: 26px; height: 140px;} QListView::item{height: 100px} QListView::item:selected{background-color: #f4c21b; color: #22272d; border-radius: 16px;}");
  //list->setAttribute(Qt::WA_AcceptTouchEvents, true);
  QScroller::grabGesture(list->viewport(), QScroller::LeftMouseButtonGesture);
  list->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);

  list->addItem(tr("[ Not selected ]"));

  QStringList items = get_list(Params().getParamPath("SupportedCars").c_str());
  list->addItems(items);
  list->setCurrentRow(0);

  QString selected = QString::fromStdString(Params().get("SelectedCar_v2"));

  int index = 0;
  for(QString item : items) {
    if(selected == item) {
        list->setCurrentRow(index + 1);
        break;
    }
    index++;
  }

  QObject::connect(list, QOverload<QListWidgetItem*>::of(&QListWidget::itemClicked),
    [=](QListWidgetItem* item){

    if(list->currentRow() == 0)
        Params().remove("SelectedCar_v2");
    else
        Params().put("SelectedCar_v2", list->currentItem()->text().toStdString());

    emit selectedCar();
    });

  main_layout->addWidget(list);
}
