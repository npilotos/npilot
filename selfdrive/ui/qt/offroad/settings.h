#pragma once

#include <map>
#include <string>

#include <QButtonGroup>
#include <QFrame>
#include <QLabel>
#include <QMap>
#include <QPushButton>
#include <QStackedWidget>
#include <QWidget>
#include <QStackedLayout>

#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/widgets/controls.h"

class QProcess;

// ********** settings window + top-level panels **********
class SettingsWindow : public QFrame {
  Q_OBJECT

public:
  explicit SettingsWindow(QWidget *parent = 0);
  void setCurrentPanel(int index, const QString &param = "");
  bool keepForAndroidSettings();
  bool keepForUpdate();

protected:
  void showEvent(QShowEvent *event) override;

signals:
  void closeSettings();
  void reviewTrainingGuide();
  void showDriverView();
  void expandToggleDescription(const QString &param);
  void scrollToToggle(const QString &param);

private:
  QPushButton *sidebar_alert_widget;
  QWidget *sidebar_widget;
  QButtonGroup *nav_btns;
  QStackedWidget *panel_widget;
  QWidget *software_panel;
  QProcess *focus_proc = nullptr;
  bool android_settings_open = false;
};

class DevicePanel : public ListWidget {
  Q_OBJECT
public:
  explicit DevicePanel(SettingsWindow *parent);

signals:
  void reviewTrainingGuide();
  void showDriverView();
  void closeSettings();
  void androidSettingsOpened();

private slots:
  void poweroff();
  void reboot();
  void rebuild();
  void updateCalibDescription();

private:
  Params params;
  ButtonControl *pair_device;
  ButtonControl *resetCalibBtn;
  LabelControl *steerLag;

protected:
  void showEvent(QShowEvent *event) override;
};

class SoftwarePanel : public ListWidget {
  Q_OBJECT
public:
  explicit SoftwarePanel(QWidget* parent = nullptr);

private:
  void showEvent(QShowEvent *event) override;
  void updateLabels();
  void checkForUpdates();

  bool is_onroad = false;
  bool engaged = false;

  QLabel *onroadLbl;
  LabelControl *versionLbl;
  ButtonControl *updateBtn;
  ButtonControl *targetBranchBtn;

  Params params;
  ParamWatcher *fs_watch;
};

// Forward declaration
class FirehosePanel;




class SelectCar : public QWidget {
  Q_OBJECT
public:
  explicit SelectCar(QWidget* parent = 0);

private:

signals:
  void backPress();
  void selectedCar();

};

class CarOptionButton;
class QGridLayout;
class ScrollView;

class CarSelectDialog : public DialogBase {
  Q_OBJECT
public:
  CarSelectDialog(const QStringList &cars, const QString &current, QWidget *parent);
  QString selection;

private:
  void showMake(const QString &make);
  void select(const QString &car);

  QString current;
  QMap<QString, QStringList> cars_by_make;
  QMap<QString, CarOptionButton *> make_tiles;
  QButtonGroup *group;
  QStackedWidget *pages;
  QLabel *make_title;
  QLabel *make_count;
  QGridLayout *model_layout;
  ScrollView *model_scroll;
  QPushButton *confirm_btn;
};

class CommunityPanel : public ListWidget {
  Q_OBJECT
public:
  explicit CommunityPanel(SettingsWindow *parent);
  void showEvent(QShowEvent *event) override;

private:
  Params params;
  std::map<std::string, ParamControl*> toggles;
  LabelControl *detectedSetup;
  ButtonControl *longMethod;
  QString long_alpha_reason, long_method_info, detected_setup_info;
  bool long_camera_scc = false;
  bool long_auto = false;
  bool long_hyundai = true;

  void updateToggles();
  QString currentLongMethod();
  void selectLongMethod();
  void restartOnChange(ParamControl *toggle, const QString &param);
};

class QTimer;
class JetlinkHub;

class JetlinkPanel : public ListWidget {
  Q_OBJECT
public:
  explicit JetlinkPanel(QWidget *parent = nullptr);

protected:
  void showEvent(QShowEvent *event) override;
  void hideEvent(QHideEvent *event) override;

private:
  void refresh();
  void selectServer();

  Params params;
  ButtonControl *server;
  JetlinkHub *hub;
  QTimer *timer;
};

// nPilotOS: Android owns Wi-Fi. Shows its state (from `cmd wifi status` in the
// Android root) and opens Android's Wi-Fi settings. Refreshed when shown and on
// network changes (netlink, `ip monitor`), not on a timer.
class NpilotNetworkPanel : public QWidget {
  Q_OBJECT
public:
  explicit NpilotNetworkPanel(QWidget *parent = nullptr);

signals:
  void androidSettingsOpened();

protected:
  void showEvent(QShowEvent *event) override;

private:
  void refresh();
  void showStatus(const QString &out, bool ok);

  QLabel *title;
  QLabel *detail;
  QProcess *status_proc;
  QProcess *monitor;
  QTimer *coalesce;
  bool refresh_pending = false;
};
