#pragma once

#include <QVBoxLayout>
#include <memory>

#include "selfdrive/ui/qt/onroad/buttons.h"
#include "selfdrive/ui/qt/onroad/driver_monitoring.h"
#include "selfdrive/ui/qt/onroad/model.h"
#include "selfdrive/ui/qt/widgets/cameraview.h"

#include "selfdrive/ui/qt/onroad/custom_hud.h"

class AnnotatedCameraWidget : public CameraWidget {
  Q_OBJECT

public:
  explicit AnnotatedCameraWidget(VisionStreamType type, QWidget* parent = 0);
  void updateState(const UIState &s);
  // nPilotOS onroad test: the ultra-wide camera's view (the test has no car, so the speed never picks it)
  bool test_wide_cam = false;
  bool hasWideCam() const { return available_streams.count(VISION_STREAM_WIDE_ROAD) > 0; }

private:
  QVBoxLayout *main_layout;
  DriverMonitorRenderer dmon;
  //HudRenderer hud;
  ModelRenderer model;
  std::unique_ptr<PubMaster> pm;

  int skip_frame_count = 0;
  bool wide_cam_requested = false;

protected:
  void paintGL() override;
  void initializeGL() override;
  void showEvent(QShowEvent *event) override;
  mat4 calcFrameMatrix() override;

  double prev_draw_t = 0;
  FirstOrderFilter fps_filter;

  void paintEvent(QPaintEvent *event) override;

private:
  uint64_t last_update_params = 0;
  CustomHudRenderer custom_hud;

  QPoint startPos;
};
