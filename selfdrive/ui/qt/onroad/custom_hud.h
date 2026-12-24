#pragma once

#include <QPainter>
#include <QTimeZone>
#include "selfdrive/ui/ui.h"

class CustomHudRenderer : public QObject {
  Q_OBJECT

public:
  CustomHudRenderer();
  void updateState(const UIState &s);
  void draw(QPainter &p, const QRect &surface_rect);
  static void drawLeadTag(QPainter &p, const QPointF &vd, float d_rel, float d_rel2, const QRect &surface_rect);

private:
  QPixmap ic_turn_signal_l;
  QPixmap ic_turn_signal_r;
  QPixmap ic_safety_speed_bump;
  QPixmap ic_battery;
  QPixmap ic_gps;
  QPixmap ic_storage;
  QPixmap ic_cpu;
  QPixmap ic_model;
  QPixmap ic_wheel;
  QPixmap ic_brake;
  QPixmap ic_tire;
  QTimeZone time_zone;

  void drawHud(QPainter &p, const QRect &rect);
  int drawClock(QPainter &p, const QRect &rect);
  void drawSetSpeed(QPainter &p, const QRect &rect);
  void drawSpeed(QPainter &p, const QRect &rect);
  bool drawTrafficSignal(QPainter &p, const QRect &rect);
  void drawRoadName(QPainter &p, const QRect &rect);
  int drawDeviceState(QPainter &p, const QRect &rect, int top);
  void drawSteer(QPainter &p, const QRect &rect, int top);
  void drawBottomChips(QPainter &p, const QRect &rect);
  void drawInfoText(QPainter &p, const QRect &rect);
  void drawTurnSignals(QPainter &p, const QRect &rect);
};
