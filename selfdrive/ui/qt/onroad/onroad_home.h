#pragma once

#include <QLabel>
#include <QPushButton>

#include "selfdrive/ui/qt/onroad/alerts.h"
#include "selfdrive/ui/qt/onroad/annotated_camera.h"
#include "selfdrive/ui/qt/screenrecorder/screenrecorder.h"

// nPilotOS: the border's round inner corners, over the camera view (the phone's screen has round corners)
class BorderCorners : public QWidget {
public:
  BorderCorners(QWidget *parent, int border, int radius);
  QColor color;

protected:
  void paintEvent(QPaintEvent *event) override;
  const int border, radius;
};

class OnroadWindow : public QWidget {
  Q_OBJECT

public:
  OnroadWindow(QWidget* parent = 0);

private:
  void paintEvent(QPaintEvent *event);
  OnroadAlerts *alerts;
  AnnotatedCameraWidget *nvg;
  QColor bg = bg_colors[STATUS_DISENGAGED];
  QHBoxLayout* split;
  QPushButton *end_test;  // nPilotOS onroad test from the home screen
  QPushButton *test_cam;  // the onroad test's camera view: main or ultra-wide
  void setTestWideCam(bool wide);
  QLabel *record_dropped;  // nPilotOS: the drive video dropped frames (loggerd)
  ScreenRecoder *recorder = nullptr;  // nPilotOS screen recording (bottom right)
  BorderCorners *corners = nullptr;  // nPilotOS
  int border = UI_BORDER_SIZE;

  void resizeEvent(QResizeEvent *event) override;

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
