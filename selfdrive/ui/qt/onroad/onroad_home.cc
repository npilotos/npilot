#include "selfdrive/ui/qt/onroad/onroad_home.h"

#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QStackedLayout>

#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/offroad/npilot_status.h"

// nPilotOS: the S20's screen corners are round and cut the border there, so the border is wider and its inner
// corners follow the screen's (radius by eye on the phone; Android reports none)
constexpr int kNpilotBorder = 26, kNpilotScreenRadius = 114;

BorderCorners::BorderCorners(QWidget *parent, int border, int radius) : QWidget(parent), border(border), radius(radius) {
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
}

void BorderCorners::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  QPainterPath ring, inner;
  ring.addRect(rect());
  const int r = std::max(radius - border, 0);
  inner.addRoundedRect(QRectF(rect()).adjusted(border, border, -border, -border), r, r);
  p.fillPath(ring.subtracted(inner), color);
}

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  if (isNpilotOS()) border = kNpilotBorder;
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(border);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  nvg = new AnnotatedCameraWidget(VISION_STREAM_ROAD, this);

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addWidget(nvg);

  if (getenv("DUAL_CAMERA_VIEW")) {
    CameraWidget *arCam = new CameraWidget("camerad", VISION_STREAM_ROAD, this);
    split->insertWidget(0, arCam);
  }

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  end_test = new QPushButton(tr("End Test"), this);
  end_test->setStyleSheet(R"(
    QPushButton { font-size: 40px; font-weight: 600; padding: 22px 40px; border-radius: 26px; color: #f4c21b;
                  background-color: rgba(16, 18, 21, 168); border: 2px solid rgba(244, 194, 27, 115); }
    QPushButton:pressed { background-color: rgba(16, 18, 21, 230); }
  )");
  end_test->adjustSize();
  end_test->hide();
  QObject::connect(end_test, &QPushButton::clicked, [=]() { Params().putBool("NpilotOnroadTest", false); });

  // the onroad test's camera view: without a car the speed never picks the ultra-wide, so a button does
  test_cam = new QPushButton(this);
  test_cam->setStyleSheet(R"(
    QPushButton { font-size: 40px; font-weight: 600; padding: 22px 40px; border-radius: 26px; color: #eef1f4;
                  background-color: rgba(16, 18, 21, 168); border: 2px solid rgba(255, 255, 255, 20); }
    QPushButton:pressed { background-color: rgba(16, 18, 21, 230); }
  )");
  test_cam->hide();
  setTestWideCam(false);
  QObject::connect(test_cam, &QPushButton::clicked, [=]() {
    if (nvg->hasWideCam()) setTestWideCam(!nvg->test_wide_cam);
  });

  record_dropped = new QLabel(tr("Drive video dropped frames"), this);
  record_dropped->setStyleSheet("font-size: 40px; font-weight: 500; padding: 20px 40px; border-radius: 10px; "
                                "color: #FFFFFF; background-color: rgba(226, 44, 44, 200);");
  record_dropped->adjustSize();
  record_dropped->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  record_dropped->hide();

  if (isNpilotOS()) {
    corners = new BorderCorners(this, border, kNpilotScreenRadius);
    corners->color = bg;
    recorder = new ScreenRecoder(this);
  }

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &OnroadWindow::updateState);
  QObject::connect(uiState(), &UIState::offroadTransition, this, &OnroadWindow::offroadTransition);
}

void OnroadWindow::setTestWideCam(bool wide) {
  nvg->test_wide_cam = wide;
  test_cam->setText(wide ? tr("Camera: Wide") : tr("Camera: Main"));
  test_cam->adjustSize();
  test_cam->move(end_test->x() - 20 - test_cam->width(), end_test->y());
}

void OnroadWindow::updateState(const UIState &s) {
  if (!s.scene.started) {
    return;
  }

  // The button's own state, not isVisible(): that is false while settings cover
  // the driving screen, which would let the test's alerts in.
  const bool onroad_test = !end_test->isHidden();
  // a real (panda) ignition ends the onroad test (hardwared)
  if (s.scene.ignition && onroad_test) {
    end_test->hide();
    test_cam->hide();
    setTestWideCam(false);
  }
  // the onroad test has no car or panda: its alerts (CAN error, ...) stay hidden but the
  // phone battery warning (offroadTransition cleared them when the test started)
  alerts->updateState(s, !end_test->isHidden());
  nvg->updateState(s);

  if (isNpilotOS() && s.sm->frame % UI_FREQ == 0) {
    const bool dropped = !Params().get("Offroad_NpilotRecordDropped").empty();
    if (dropped == record_dropped->isHidden()) {
      record_dropped->setVisible(dropped);
      record_dropped->raise();
    }
  }

  const bool big_model = s.sm->alive("modelV2") && (*s.sm)["modelV2"].getModelV2().getBig();
  QColor bgColor = s.status == STATUS_ENGAGED && big_model ? bg_color_big_model : bg_colors[s.status];
  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    update();
    if (corners) {
      corners->color = bg;
      corners->update();
    }
  }
}

void OnroadWindow::offroadTransition(bool offroad) {
  alerts->clear();
  end_test->setVisible(!offroad && isNpilotOS() && Params().getBool("NpilotOnroadTest"));
  end_test->raise();
  setTestWideCam(false);  // each test (and each drive) starts on the main camera
  test_cam->setVisible(!end_test->isHidden());
  test_cam->raise();
}

void OnroadWindow::resizeEvent(QResizeEvent *event) {
  QWidget::resizeEvent(event);
  if (corners) {
    corners->setGeometry(rect());
    corners->raise();
    alerts->raise();
  }
  int end_test_right = width() - border - 40;
  if (recorder) {
    // mirrors the left bottom icons: their centers are in the camera view (inside the border)
    const int cx = width() - border - UI_BORDER_SIZE * 2 - 192 / 2;
    const int cy = height() - border - UI_FOOTER_HEIGHT / 2 - 10;
    recorder->move(cx - recorder->width() / 2, cy - recorder->height() / 2);
    recorder->raise();
    end_test_right = recorder->x() - 40;
  }
  end_test->move(end_test_right - end_test->width(), height() - end_test->height() - border - 40);
  test_cam->move(end_test->x() - 20 - test_cam->width(), end_test->y());
  record_dropped->move(border + 40, border + 40);
  end_test->raise();
  test_cam->raise();
  record_dropped->raise();
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 255));
}
