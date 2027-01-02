#include "selfdrive/ui/qt/screenrecorder/screenrecorder.h"

#include <QDir>
#include <QPainter>

#include "selfdrive/ui/ui.h"
#include "system/hardware/hw.h"

static const QString VIDEO_DIR = QString::fromStdString(Path::comma_home()) + "/media/0/videos";
static const QString ANDROID_ROOTFS = "/data/npilot/rootfs";

ScreenRecoder::ScreenRecoder(QWidget *parent) : QPushButton(parent) {
  const int size = 190;
  setFixedSize(size, size);
  setFocusPolicy(Qt::NoFocus);

  proc = new QProcess(this);
  proc->setProcessChannelMode(QProcess::MergedChannels);
  QObject::connect(proc, &QProcess::readyReadStandardOutput, [=]() {
    while (android_pid == 0 && proc->canReadLine()) {
      android_pid = proc->readLine().trimmed().toLongLong();
    }
    proc->readAll();
    // stopped before the pid arrived
    if (android_pid > 0 && !recording) interrupt();
  });
  QObject::connect(proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [=](int code, QProcess::ExitStatus st) {
    android_pid = 0;
    if (recording) {
      recording = false;
      // screenrecord's 3 minute limit ends a file: continue in a new one
      if (st == QProcess::NormalExit && code == 0) {
        start();
      } else {
        blink_timer->stop();
        update();
      }
    }
  });

  blink_timer = new QTimer(this);
  QObject::connect(blink_timer, &QTimer::timeout, [=]() {
    blink_on = !blink_on;
    update();
  });

  QObject::connect(this, &QPushButton::clicked, [=]() { toggle(); });
  QObject::connect(uiState(), &UIState::offroadTransition, [=](bool offroad) {
    if (offroad) {
      stop();
    }
  });
}

ScreenRecoder::~ScreenRecoder() {
  stop();
}

void ScreenRecoder::paintEvent(QPaintEvent *event) {
  QRect r = QRect(0, 0, width(), height());
  r -= QMargins(5, 5, 5, 5);
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(QPen(QColor::fromRgbF(1, 1, 1, 0.4), 10, Qt::SolidLine, Qt::FlatCap));
  p.setBrush(Qt::NoBrush);
  p.drawEllipse(r);

  r -= QMargins(40, 40, 40, 40);
  p.setPen(Qt::NoPen);

  QColor bg = recording && blink_on ? QColor::fromRgbF(1, 0, 0, 0.6) : QColor::fromRgbF(0, 0, 0, 0.3);
  p.setBrush(QBrush(bg));
  p.drawEllipse(r);
}

void ScreenRecoder::toggle() {
  if (!recording)
    start();
  else
    stop();
}

void ScreenRecoder::start() {
  // the previous screenrecord is still finishing its file
  if (recording || proc->state() != QProcess::NotRunning)
    return;

  QDir().mkpath(VIDEO_DIR);
  const QString cmd = QString("f=%1/$(date +%Y%m%d-%H%M%S).mp4 && "
                              "{ /system/bin/screenrecord $f & p=$!; echo $p; wait $p; r=$?; chown 1000:1000 $f; exit $r; }").arg(ANDROID_ROOTFS + VIDEO_DIR);

  recording = true;
  blink_on = true;
  android_pid = 0;
  proc->start("sudo", {"-n", "chroot", "/proc/1/root", "/system/bin/sh", "-c", cmd});
  blink_timer->start(500);
  update();
}

void ScreenRecoder::stop() {
  if (recording) {
    recording = false;
    blink_timer->stop();
    update();
    interrupt();
  }
}

// SIGINT lets screenrecord finish the mp4 (other signals leave it unplayable)
void ScreenRecoder::interrupt() {
  if (android_pid > 0) {
    QProcess::startDetached("sudo", {"-n", "kill", "-INT", QString::number(android_pid)});
  }
}
