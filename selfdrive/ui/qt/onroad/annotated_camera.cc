
#include "selfdrive/ui/qt/onroad/annotated_camera.h"

#include <QPainter>
#include <algorithm>
#include <cmath>

#include "common/swaglog.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/onroad/buttons.h"
#include "selfdrive/ui/qt/offroad/npilot_status.h"

#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

// nPilotOS (Galaxy S20): the main camera's focal length in pixels at 1920 width, written by
// system/npilot/camerad.py (the bridge's value x4/3); the same file and fallback as
// common/transformations/camera.py.
static float npilotFocalLength() {
  static const float focal = []() {
    QFile f("/data/npilot_camera.json");
    double v = f.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(f.readAll()).object().value("road_focal_length").toDouble() : 0.0;
    return v > 0 ? (float)v : 3000.0f * 1920 / 4032 * 4 / 3;  // camera.py NPILOT_ROAD_FOCAL_SCALE
  }();
  return focal;
}

// nPilotOS ultra-wide (the wide road stream), its own optics against the main camera (1904.76 px): a pinhole of
// 769.3 px at (961.3, 722.3), turned from the main camera by pitch -0.21 deg and roll +0.23 deg. Fitted on
// 2026-11-08 by matching the edges of main and ultra-wide frames of the same frame id (32 pairs, day and night,
// SM-G986N); lens distortion did not improve the fit. The 2026-10-27 values (780 px at (979, 712), no turn) drew the
// right lane line 17-32 px right of the road's line. Not camera.py's _NPILOT_WIDE: that one imitates the comma wide
// camera for the model.
static const float NPILOT_WIDE_F = 769.3f, NPILOT_WIDE_CX = 961.3f, NPILOT_WIDE_CY = 722.3f;
static const Eigen::Matrix3f NPILOT_WIDE_FROM_MAIN = (
    Eigen::AngleAxisf(0.23f * M_PI / 180.0f, Eigen::Vector3f::UnitZ()) *     // roll (view frame z forward)
    Eigen::AngleAxisf(-0.21f * M_PI / 180.0f, Eigen::Vector3f::UnitX()) *    // pitch (x right)
    Eigen::AngleAxisf(0.01f * M_PI / 180.0f, Eigen::Vector3f::UnitY())       // yaw (y down)
  ).toRotationMatrix();

// Pixel in the ultra-wide frame (scaled by sx, sy from 1920x1440) of a main camera view direction (z > 0).
static Eigen::Vector2f npilotWidePixel(const Eigen::Vector3f &main_view, float sx, float sy) {
  const Eigen::Vector3f d = NPILOT_WIDE_FROM_MAIN * main_view;
  return {(NPILOT_WIDE_CX + NPILOT_WIDE_F * d.x() / d.z()) * sx, (NPILOT_WIDE_CY + NPILOT_WIDE_F * d.y() / d.z()) * sy};
}

// Window that shows camera view and variety of info drawn on top
AnnotatedCameraWidget::AnnotatedCameraWidget(VisionStreamType type, QWidget *parent)
    : fps_filter(UI_FREQ, 3, 1. / UI_FREQ), CameraWidget("camerad", type, parent) {
  pm = std::make_unique<PubMaster>(std::vector<const char*>{"uiDebug"});

  main_layout = new QVBoxLayout(this);
  main_layout->setMargin(UI_BORDER_SIZE);
  main_layout->setSpacing(0);
}

void AnnotatedCameraWidget::updateState(const UIState &s) {
  dmon.updateState(s);
}

void AnnotatedCameraWidget::initializeGL() {
  CameraWidget::initializeGL();
  qInfo() << "OpenGL version:" << QString((const char*)glGetString(GL_VERSION));
  qInfo() << "OpenGL vendor:" << QString((const char*)glGetString(GL_VENDOR));
  qInfo() << "OpenGL renderer:" << QString((const char*)glGetString(GL_RENDERER));
  qInfo() << "OpenGL language version:" << QString((const char*)glGetString(GL_SHADING_LANGUAGE_VERSION));

  prev_draw_t = millis_since_boot();
  setBackgroundColor(bg_colors[STATUS_DISENGAGED]);
}

mat4 AnnotatedCameraWidget::calcFrameMatrix() {
  // Project point at "infinity" to compute x and y offsets
  // to ensure this ends up in the middle of the screen
  // for narrow come and a little lower for wide cam.
  // TODO: use proper perspective transform?

  // Select intrinsic matrix and calibration based on camera type
  auto *s = uiState();
  bool wide_cam = active_stream_type == VISION_STREAM_WIDE_ROAD;
  Eigen::Matrix3f intrinsic_matrix = wide_cam ? ECAM_INTRINSIC_MATRIX : FCAM_INTRINSIC_MATRIX;
  const auto &calibration = wide_cam ? s->scene.view_from_wide_calib : s->scene.view_from_calib;
  float zoom = wide_cam ? 2.0 : 1.1;

  int w = width(), h = height();
  const bool npilot = isNpilotOS() && stream_width > 0 && stream_height > 0;
  const bool npilot_wide = npilot && wide_cam;
  const float sx = stream_width / 1920.0f, sy = stream_height / 1440.0f;
  if (npilot) {
    // The S20 frames (1920x1440, 4:3) are not the comma ones these constants
    // describe; the zoom below fills the view.
    if (npilot_wide) {
      // Placement only (principal point); points use npilotWidePixel.
      intrinsic_matrix << NPILOT_WIDE_F * sx, 0.0, NPILOT_WIDE_CX * sx,
                          0.0, NPILOT_WIDE_F * sx, NPILOT_WIDE_CY * sy,
                          0.0, 0.0, 1.0;
    } else {
      // main camera: common/transformations/camera.py
      const float f = npilotFocalLength() * sx;
      intrinsic_matrix << f, 0.0, stream_width / 2.0f,
                          0.0, f, stream_height / 2.0f,
                          0.0, 0.0, 1.0;
    }
  }

   // Compute the calibration transformation matrix
  const auto calib_transform = intrinsic_matrix * calibration;
  Eigen::Vector3f inf(1000., 0., 0.);
  auto Kep = calib_transform * inf;
  Eigen::Vector2f horizon(Kep.x() / Kep.z(), Kep.y() / Kep.z());
  if (npilot_wide) horizon = npilotWidePixel(s->scene.view_from_calib * inf, sx, sy);

  float center_x = intrinsic_matrix(0, 2);
  float center_y = intrinsic_matrix(1, 2);
  // The frame around the principal point; on comma cameras it is the frame center,
  // on the S20 ultra-wide it is not. Room on the shorter side of each axis:
  const float frame_w = stream_width > 0 ? stream_width : 2 * center_x;
  const float frame_h = stream_height > 0 ? stream_height : 2 * center_y;
  const float half_x = std::min(center_x, frame_w - center_x);
  const float half_y = std::min(center_y, frame_h - center_y);
  if (isNpilotOS() && stream_width > 0 && stream_height > 0) {
    zoom = std::max(w / 2.f / half_x, h / 2.f / half_y);  // fill the view
  }

  // never negative: a frame that just fits (nPilotOS fills the width) has no room to move
  float max_x_offset = std::max(0.f, half_x * zoom - w / 2 - 5);
  float max_y_offset = std::max(0.f, half_y * zoom - h / 2 - 5);
  float x_offset = std::clamp<float>((horizon.x() - center_x) * zoom, -max_x_offset, max_x_offset);
  float y_offset = std::clamp<float>((horizon.y() - center_y) * zoom, -max_y_offset, max_y_offset);

  // Apply transformation such that video pixel coordinates match video
  // 1) Put (0, 0) in the middle of the video
  // 2) Apply same scaling as video
  // 3) Put (0, 0) in top left corner of video
  Eigen::Matrix3f video_transform =(Eigen::Matrix3f() <<
    zoom, 0.0f, (w / 2 - x_offset) - (center_x * zoom),
    0.0f, zoom, (h / 2 - y_offset) - (center_y * zoom),
    0.0f, 0.0f, 1.0f).finished();

  if (npilot) {
    // project each point: model outputs are seen from npilot_road_shift (modeld's camera shift), so lane lines, road
    // edges and vision leads move back to the main camera; the path (it starts at the car, not at the shifted view) and
    // radar leads (the car's own frame) stay; the ultra-wide then turns from the main camera (npilotWidePixel)
    const Eigen::Matrix3f view_from_calib = s->scene.view_from_calib;
    const Eigen::Vector3f view_shift = VIEW_FROM_DEVICE * s->scene.npilot_road_shift;
    const Eigen::Matrix3f K = intrinsic_matrix;
    model.setProjection([=](const Eigen::Vector3f &p, bool shifted, QPointF *out) {
      const Eigen::Vector3f v = view_from_calib * p + (shifted ? view_shift : Eigen::Vector3f::Zero());
      if (v.z() <= 0) return false;  // behind the camera
      Eigen::Vector2f px;
      if (npilot_wide) {
        px = npilotWidePixel(v, sx, sy);
      } else {
        const Eigen::Vector3f k = K * v;
        px = {k.x() / k.z(), k.y() / k.z()};
      }
      const Eigen::Vector3f sc = video_transform * Eigen::Vector3f(px.x(), px.y(), 1.f);
      *out = QPointF(sc.x(), sc.y());
      return true;
    });
  } else {
    model.setTransform(video_transform * calib_transform);
  }

  // The quad spans the frame and is centered on the frame center.
  float zx = zoom * frame_w / w;
  float zy = zoom * frame_h / h;
  float tx = (-x_offset + (frame_w / 2 - center_x) * zoom) / w * 2;
  float ty = (y_offset - (frame_h / 2 - center_y) * zoom) / h * 2;
  return mat4{{
    zx, 0.0, 0.0, tx,
    0.0, zy, 0.0, ty,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
  }};
}

void AnnotatedCameraWidget::paintGL() {
}

void AnnotatedCameraWidget::paintEvent(QPaintEvent *event) {
  UIState *s = uiState();
  SubMaster &sm = *(s->sm);
  const double start_draw_t = millis_since_boot();

  QPainter p(this);

  // Wide or narrow cam dependent on speed
  bool has_wide_cam = available_streams.count(VISION_STREAM_WIDE_ROAD);
  if (has_wide_cam) {
    float v_ego = sm["carState"].getCarState().getVEgo();
    if ((v_ego < 10) || available_streams.size() == 1) {
      wide_cam_requested = true;
    } else if (v_ego > 15) {
      wide_cam_requested = false;
    }
    wide_cam_requested = wide_cam_requested && sm["carParams"].getCarParams().getOpenpilotLongitudinalControl();
  }

  if(s->scene.show_driver_camera) {
    CameraWidget::setStreamType(VISION_STREAM_DRIVER);
  }
  else {
    // not by has_wide_cam: the streams are unknown while the view connects to another one, and going back to the
    // main camera for it went on for 10 s (the button asks only when the ultra-wide is there)
    const bool wide = wide_cam_requested || test_wide_cam;
    CameraWidget::setStreamType(wide ? VISION_STREAM_WIDE_ROAD : VISION_STREAM_ROAD);
  }

  p.beginNativePainting();
  CameraWidget::setFrameId(sm["modelV2"].getModelV2().getFrameId());
  CameraWidget::paintGL();
  p.endNativePainting();

  if (!s->scene.show_driver_camera) {
    model.draw(p, rect());
    dmon.draw(p, rect());
    custom_hud.draw(p, rect());
  }

  double cur_draw_t = millis_since_boot();
  double dt = cur_draw_t - prev_draw_t;
  double fps = fps_filter.update(1. / dt * 1000);
  if (fps < 15) {
    LOGW("slow frame rate: %.2f fps", fps);
  }
  prev_draw_t = cur_draw_t;

  // publish debug msg
  MessageBuilder msg;
  auto m = msg.initEvent().initUiDebug();
  m.setDrawTimeMillis(cur_draw_t - start_draw_t);
  pm->send("uiDebug", msg);
}

void AnnotatedCameraWidget::showEvent(QShowEvent *event) {
  CameraWidget::showEvent(event);

  auto now = millis_since_boot();
  if(now - last_update_params > 1000*5) {
    last_update_params = now;
    ui_update_params(uiState());
  }

  prev_draw_t = millis_since_boot();
}