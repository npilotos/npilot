#pragma once

#include <QFrame>
#include <QLabel>
#include <QProcess>
#include <QStringList>

#include "selfdrive/ui/ui.h"

// nPilotOS (Galaxy S20): the offroad home card that replaces the comma prime
// and pairing cards with what has to be ready before driving.
bool isNpilotOS();

class NpilotStatusWidget : public QFrame {
  Q_OBJECT

public:
  explicit NpilotStatusWidget(QWidget *parent = nullptr);
  // reads the Android services, Wi-Fi, battery and temperature
  void refresh();

private:
  enum Level { Unknown, Ok, Warning, Error, Standby };
  struct Row { QLabel *name, *dot, *value, *hint; int level = -1; };

  Row addRow();
  void setRow(Row &row, Level level, const QString &value, const QString &hint = "");
  void updateState(const UIState &s);
  void showAndroidStatus(const QString &out, bool ok);
  void readLocal();
  void readExternalModel();

  Row camera, imu, panda, model, external_model, device, power, network;
  QProcess *android_proc;
  bool refresh_pending = false;
  QStringList thermal_zones;
  int temp_c = -1;
  int battery_c = -1;
};

class NpilotQuickWidget : public QFrame {
  Q_OBJECT

public:
  explicit NpilotQuickWidget(QWidget *parent = nullptr);
  void refresh();

signals:
  void openSettings(int index = 0, const QString &param = "");

private:
  QLabel *live, *lat_accel, *path, *lag;
  QLabel *lat_accel_name;
};
