#pragma once

#include <QColor>
#include <QProcess>
#include <QPushButton>
#include <QTimer>

// nPilotOS: records the screen with Android's screenrecord (3 minute files)
class ScreenRecoder : public QPushButton {
  Q_OBJECT

public:
  ScreenRecoder(QWidget *parent = 0);
  virtual ~ScreenRecoder();

  void start();
  void stop();
  void toggle();

protected:
  void paintEvent(QPaintEvent*) override;

private:
  bool recording = false;
  bool blink_on = false;
  qint64 android_pid = 0;  // screenrecord's pid, printed by the Android shell that starts it

  QProcess *proc;
  QTimer *blink_timer;

  void interrupt();
};
