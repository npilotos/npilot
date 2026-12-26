#include "selfdrive/ui/qt/onroad/custom_hud.h"
#include "selfdrive/ui/qt/onroad/buttons.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/offroad/npilot_status.h"
#include <cmath>
#include <cstring>
#include <tuple>
#include <QDateTime>
#include <QFile>
#include <QHash>
#include <QImageReader>
#include <QPainterPath>
#include <QProcess>
#include <QStaticText>
#include <QTextLayout>

namespace {

// The HUD draws the same few strings every frame. Shaping them (harfbuzz) and
// measuring them took about a third of the UI thread's HUD time on the S20, so
// layouts and measurements are kept per font and string. Strings that change
// (speeds, distances) add entries; the cache starts over when it grows large.
// Keyed by the font itself (qHash/operator== over its request) rather than
// QFont::key(), which builds a string on every lookup.
struct TextKey {
  QFont font;
  QString text;
  QRect rect;     // the measuring rectangle, null for unbounded text
  int flags;      // -1 for unbounded text

  bool operator==(const TextKey &o) const {
    return flags == o.flags && rect == o.rect && text == o.text && font == o.font;
  }
};

uint qHash(const TextKey &k, uint seed = 0) {
  QtPrivate::QHashCombine hash;
  seed = hash(seed, k.font);
  seed = hash(seed, k.text);
  seed = hash(seed, k.flags);
  seed = hash(seed, k.rect.x());
  seed = hash(seed, k.rect.y());
  seed = hash(seed, k.rect.width());
  return hash(seed, k.rect.height());
}

struct TextLayout {
  QStaticText text;
  qreal ascent;
};

class TextCache {
public:
  const TextLayout &layout(const QFont &font, const QString &text) {
    TextKey key{font, text, QRect(), -1};
    auto it = layouts.find(key);
    if (it == layouts.end()) {
      trim(layouts);
      QStaticText st(text);
      st.setTextFormat(Qt::PlainText);
      st.prepare(QTransform(), font);
      QTextLayout tl(text, font);
      tl.beginLayout();
      const QTextLine line = tl.createLine();
      tl.endLayout();
      it = layouts.insert(key, {st, line.isValid() ? line.ascent() : QFontMetricsF(font).ascent()});
    }
    return *it;
  }

  // QFontMetrics(font).boundingRect(text)
  QRect bounds(const QFont &font, const QString &text) {
    TextKey key{font, text, QRect(), -1};
    auto it = rects.find(key);
    if (it == rects.end()) {
      trim(rects);
      it = rects.insert(key, QFontMetrics(font).boundingRect(text));
    }
    return *it;
  }

  // QFontMetrics(font).boundingRect(r, flags, text)
  QRect bounds(const QFont &font, const QRect &r, int flags, const QString &text) {
    TextKey key{font, text, r, flags};
    auto it = rects.find(key);
    if (it == rects.end()) {
      trim(rects);
      it = rects.insert(key, QFontMetrics(font).boundingRect(r, flags, text));
    }
    return *it;
  }

private:
  template <class T> static void trim(QHash<TextKey, T> &h) {
    if (h.size() >= 512) h.clear();
  }
  QHash<TextKey, TextLayout> layouts;
  QHash<TextKey, QRect> rects;
};

TextCache text_cache;

// p.drawText(x, baseline, text)
void drawTextAt(QPainter &p, int x, int baseline, const QString &text) {
  const TextLayout &l = text_cache.layout(p.font(), text);
  p.drawStaticText(QPointF(x, baseline - l.ascent), l.text);
}

const QColor kInk(238, 241, 244), kSoft(205, 211, 218), kMuted(154, 164, 176);
const QColor kLane(244, 194, 27);
const QColor kGood(79, 191, 108), kWarn(255, 159, 67), kBad(229, 72, 77), kBadText(255, 123, 127);
const QColor kAccel(90, 169, 255), kTarget(143, 230, 166), kSignDark(17, 17, 17);
const QColor kGlass(16, 18, 21, 168), kGlassLine(255, 255, 255, 20);

QFont monoFont(int px, QFont::Weight weight = QFont::Medium) {
  QFont f("JetBrains Mono");
  f.setPixelSize(px);
  f.setWeight(weight);
  return f;
}

QPixmap hudIcon(const QString &name, int w, int h) {
  QImageReader reader("../assets/images/hud/" + name + ".svg");
  reader.setScaledSize(QSize(w * 2, h * 2));
  QPixmap pm = QPixmap::fromImage(reader.read());
  pm.setDevicePixelRatio(2.0);
  return pm;
}

void glassRect(QPainter &p, const QRectF &r, qreal radius, const QColor &fill = kGlass, const QColor &line = kGlassLine) {
  p.setPen(QPen(line, 2));
  p.setBrush(fill);
  p.drawRoundedRect(r.adjusted(1, 1, -1, -1), radius, radius);
}

int textWidth(const QFont &f, const QString &t) {
  return text_cache.bounds(f, t).width();
}

void textAt(QPainter &p, const QFont &f, const QColor &c, qreal x, qreal baseline, const QString &t) {
  p.setFont(f);
  p.setPen(c);
  drawTextAt(p, x, baseline, t);
}

void textCentered(QPainter &p, const QFont &f, const QColor &c, qreal cx, qreal baseline, const QString &t) {
  const QRect b = text_cache.bounds(f, t);
  textAt(p, f, c, cx - b.width() / 2.0 - b.x(), baseline, t);
}

void textRight(QPainter &p, const QFont &f, const QColor &c, qreal right, qreal baseline, const QString &t) {
  const QRect b = text_cache.bounds(f, t);
  textAt(p, f, c, right - b.width() - b.x(), baseline, t);
}

QString speedText(float kph, bool is_metric) {
  return QString::number((int)((is_metric ? kph : kph * KM_TO_MILE) + 0.5));
}

bool tpmsValid(float tpms) {
  return tpms >= 5 && tpms <= 60;
}

QString tpmsText(float tpms) {
  return tpmsValid(tpms) ? QString::number((int)std::round(tpms)) : QString("-");
}

QColor tpmsColor(float tpms) {
  if (!tpmsValid(tpms)) return kMuted;
  return tpms < 31 ? kBadText : kInk;
}

QString readPowerSupply(const QString &file) {
  QFile f("/sys/class/power_supply/" + file);
  return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()).trimmed() : QString();
}

}  // namespace


CustomHudRenderer::CustomHudRenderer() {
  ic_turn_signal_l = QPixmap("../assets/images/turn_signal_l.png");
  ic_turn_signal_r = QPixmap("../assets/images/turn_signal_r.png");
  ic_safety_speed_bump = QPixmap("../assets/images/safety_speed_bump.png");
  ic_battery = hudIcon("battery", 40, 40);
  ic_gps = hudIcon("gps", 40, 40);
  ic_storage = hudIcon("storage", 40, 40);
  ic_cpu = hudIcon("cpu", 40, 40);
  ic_model = hudIcon("model", 40, 40);
  ic_wheel = hudIcon("wheel", 96, 96);
  ic_brake = hudIcon("brake", 70, 70);
  ic_tire = hudIcon("tire", 40, 96);

  if (isNpilotOS()) {
    auto *proc = new QProcess(this);
    QObject::connect(proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), [=](int, QProcess::ExitStatus) {
      const QByteArray id = proc->readAllStandardOutput().trimmed();
      if (QTimeZone::isTimeZoneIdAvailable(id)) {
        time_zone = QTimeZone(id);
      }
      proc->deleteLater();
    });
    proc->start("sudo", {"-n", "chroot", "/proc/1/root", "/system/bin/getprop", "persist.sys.timezone"});
  }
}

void CustomHudRenderer::updateState(const UIState &s) {
}

void CustomHudRenderer::draw(QPainter &p, const QRect &surface_rect) {
  p.save();

  QLinearGradient bg(0, 0, 0, 360);
  bg.setColorAt(0, QColor(0, 0, 0, 128));
  bg.setColorAt(1, QColor(0, 0, 0, 0));
  p.fillRect(0, 0, surface_rect.width(), 360, bg);

  drawHud(p, surface_rect);

  p.restore();
}

void CustomHudRenderer::drawHud(QPainter &p, const QRect &rect) {
  p.setRenderHint(QPainter::Antialiasing);
  p.setRenderHint(QPainter::SmoothPixmapTransform);
  p.setPen(Qt::NoPen);
  p.setOpacity(1.);

  drawSetSpeed(p, rect);
  drawSpeed(p, rect);
  //drawTurnSignals(p, rect);
  if (!drawTrafficSignal(p, rect)) {
    drawRoadName(p, rect);
  }
  const int clock_bottom = drawClock(p, rect);
  const int device_bottom = drawDeviceState(p, rect, clock_bottom + 24);
  drawSteer(p, rect, device_bottom + 24);
  drawBottomChips(p, rect);
  drawInfoText(p, rect);
}

void CustomHudRenderer::drawSetSpeed(QPainter &p, const QRect &rect) {
  UIState *s = uiState();
  const SubMaster &sm = *(s->sm);
  const auto car_state = sm["carState"].getCarState();
  const auto ex_state = car_state.getExState();
  const auto navi_data = sm["naviData"].getNaviData();
  const bool is_metric = s->scene.is_metric;

  // kph
  const float apply_max_speed = ex_state.getApplyMaxSpeed();
  const float cruise_max_speed = ex_state.getCruiseMaxSpeed();
  const bool is_cruise_set = car_state.getCruiseState().getEnabled();

  const int cam_limit_speed = navi_data.getCamLimitSpeed();
  const int cam_limit_left_dist = navi_data.getCamLimitSpeedLeftDist();
  const int section_limit_speed = navi_data.getSectionLimitSpeed();
  const int section_left_dist = navi_data.getSectionLeftDist();
  const int road_limit_speed = navi_data.getRoadLimitSpeed();

  int limit_speed = 0;
  int left_dist = 0;
  if (cam_limit_speed > 0 && cam_limit_left_dist > 0) {
    limit_speed = cam_limit_speed;
    left_dist = cam_limit_left_dist;
  } else if (section_limit_speed > 0 && section_left_dist > 0) {
    limit_speed = section_limit_speed;
    left_dist = section_left_dist;
  }
  if (navi_data.getActive() <= 0) {
    limit_speed = ex_state.getNavSpeedLimit();
  }

  const int x = 40, y = 40, w = 270, h = 240, cx = x + w / 2;
  glassRect(p, QRectF(x, y, w, h), 34);

  if (is_cruise_set) {
    const bool has_apply = apply_max_speed > 0;
    textCentered(p, InterFont(116, QFont::ExtraBold), kInk, cx, y + (has_apply ? 136 : 162), speedText(cruise_max_speed, is_metric));
    if (has_apply) {
      textCentered(p, monoFont(64, QFont::Bold), kLane, cx, y + 214, speedText(apply_max_speed, is_metric));
    }
  } else {
    textCentered(p, InterFont(64, QFont::ExtraBold), kMuted, cx, y + 130, "—");
    textCentered(p, InterFont(40, QFont::Medium), kSoft, cx, y + 202, tr("Cruise off"));
  }

  const int sy = y + h + 50;
  if (limit_speed > 0) {
    const QRectF sign(cx - 100, sy, 200, 200);
    if (navi_data.getCamType() == 22) {
      p.drawPixmap(sign.adjusted(16, 6, -16, -26).toRect(), ic_safety_speed_bump);
    } else {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(255, 255, 255, 242));
      p.drawEllipse(sign.adjusted(-8, -8, 8, 8));
      p.setPen(QPen(QColor(229, 39, 45), 24));
      p.setBrush(Qt::white);
      p.drawEllipse(sign.adjusted(12, 12, -12, -12));
      const bool wide = limit_speed >= 100;
      textCentered(p, InterFont(wide ? 62 : 78, QFont::ExtraBold), kSignDark, cx, sign.center().y() + (wide ? 23 : 28),
                   QString::number(limit_speed));
    }

    if (left_dist > 0) {
      const QString t = left_dist < 1000 ? QString("%1m").arg(left_dist)
                                         : QString("%1km").arg(left_dist / 1000.f, 0, 'f', 1);
      const QFont f = monoFont(66, QFont::Bold);
      const int tw = textWidth(f, t), ph = 94;
      const QRectF pill(cx - tw / 2.0 - 26, sign.bottom() + 22, tw + 52, ph);
      glassRect(p, pill, ph / 2.0);
      textCentered(p, f, left_dist < 500 ? kLane : kInk, cx, pill.center().y() + 24, t);
    }
  } else if (road_limit_speed > 0 && road_limit_speed < 200) {
    const QRectF sign(cx - 95, sy, 190, 230);
    p.setPen(Qt::NoPen);
    p.setBrush(Qt::white);
    p.drawRoundedRect(sign.adjusted(-10, -10, 10, 10), 40, 40);
    p.setPen(QPen(kSignDark, 8));
    p.drawRoundedRect(sign.adjusted(4, 4, -4, -4), 26, 26);
    const QFont sf = InterFont(30, QFont::ExtraBold);
    textCentered(p, sf, kSignDark, cx, sign.top() + 64, "SPEED");
    textCentered(p, sf, kSignDark, cx, sign.top() + 98, "LIMIT");
    textCentered(p, InterFont(80, QFont::ExtraBold), kSignDark, cx, sign.top() + 190, QString::number(road_limit_speed));
  }
}

void CustomHudRenderer::drawSpeed(QPainter &p, const QRect &rect) {
  UIState *s = uiState();
  const SubMaster &sm = *(s->sm);
  const auto car_state = sm["carState"].getCarState();
  const auto navi_data = sm["naviData"].getNaviData();
  const float cur_speed = std::max(0.0, car_state.getVEgoCluster() * (s->scene.is_metric ? MS_TO_KPH : MS_TO_MPH));
  const float accel = car_state.getAEgo();
  const int cx = rect.width() / 2;

  const int active_nda = navi_data.getActive();
  if (active_nda > 0) {
    const QString t = QString(active_nda == 1 ? "NDA" : "HDA") + (navi_data.getIsNda2() ? " 2" : "");
    const QFont f = InterFont(33, QFont::ExtraBold);
    const int tw = textWidth(f, t);
    const QRectF badge(cx - tw / 2.0 - 22, 28, tw + 44, 50);
    glassRect(p, badge, 25, QColor(79, 191, 108, 51), QColor(79, 191, 108, 115));
    textCentered(p, f, QColor(127, 227, 154), cx, badge.center().y() + 12, t);
  }

  textCentered(p, InterFont(210, QFont::ExtraBold), kInk, cx, 262, QString::number((int)std::round(cur_speed)));
  textCentered(p, InterFont(44, QFont::Medium), kSoft, cx, 322, s->scene.is_metric ? "km/h" : "mph");

  const QRectF track(cx - 180, 342, 360, 12);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(255, 255, 255, 36));
  p.drawRoundedRect(track, 6, 6);
  const float frac = std::min(std::abs(accel) / (accel >= 0 ? 2.f : 3.f), 1.f);
  if (frac > 0.01f) {
    const float fw = frac * 180;
    p.setBrush(accel >= 0 ? kAccel : kBad);
    p.drawRoundedRect(QRectF(accel >= 0 ? cx : cx - fw, track.top(), fw, track.height()), 6, 6);
  }
  p.setBrush(QColor(255, 255, 255, 128));
  p.drawRect(QRectF(cx - 1, track.top() - 4, 2, 20));
}

bool CustomHudRenderer::drawTrafficSignal(QPainter &p, const QRect &rect) {
  const SubMaster &sm = *(uiState()->sm);
  const auto ts = sm["naviData"].getNaviData().getTs();
  if (ts.getDistance() <= 0) {
    return false;
  }

  const int x = 350, y = 44, d = 104, gap = 18, pad = 16, side = 22;
  const QRectF box(x, y, side * 2 + d * 3 + gap * 2, d + pad * 2);
  glassRect(p, box, box.height() / 2);

  const QColor red(229, 55, 47), green(34, 179, 74);
  const struct { bool on; QColor color; int remain; QColor remain_color; } lights[3] = {
    {ts.getIsRedLightOn(), red, ts.getRedLightRemainTime(), QColor(255, 107, 98)},
    {ts.getIsLeftLightOn(), green, ts.getLeftLightRemainTime(), QColor(127, 227, 154)},
    {ts.getIsGreenLightOn(), green, ts.getGreenLightRemainTime(), QColor(127, 227, 154)},
  };

  for (int i = 0; i < 3; i++) {
    const QRectF c(x + side + i * (d + gap), y + pad, d, d);
    const QPointF center = c.center();
    p.setPen(Qt::NoPen);
    if (lights[i].on) {
      QColor glow = lights[i].color;
      glow.setAlpha(80);
      p.setBrush(glow);
      p.drawEllipse(c.adjusted(-8, -8, 8, 8));
    }
    p.setBrush(lights[i].on ? lights[i].color : QColor(42, 47, 53));
    p.drawEllipse(c);

    const QColor mark = lights[i].on ? Qt::white : QColor(255, 255, 255, 64);
    if (i == 1) {
      p.setPen(QPen(mark, 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawLine(center + QPointF(22, 0), center + QPointF(-22, 0));
      const QPointF head[] = {center + QPointF(-6, -16), center + QPointF(-22, 0), center + QPointF(-6, 16)};
      p.drawPolyline(head, std::size(head));
    } else {
      textCentered(p, InterFont(48, QFont::ExtraBold), mark, center.x(), center.y() + 17, i == 0 ? "R" : "G");
    }

    if (lights[i].remain > 0) {
      const QFont f = monoFont(44, QFont::Bold);
      const QRectF pill(center.x() - 55, box.bottom() + 12, 110, 62);
      glassRect(p, pill, 31);
      textCentered(p, f, lights[i].remain_color, center.x(), pill.center().y() + 16, QString::number(lights[i].remain));
    }
  }
  return true;
}

void CustomHudRenderer::drawRoadName(QPainter &p, const QRect &rect) {
  if (rect.width() < 1080) return;

  const SubMaster &sm = *(uiState()->sm);
  const QString name = QString::fromStdString(sm["naviData"].getNaviData().getCurrentRoadName().cStr());
  if (!name.isEmpty()) {
    const int x = 350, max_w = rect.width() / 2 - 200 - x;
    const QFont f = InterFont(60, QFont::DemiBold);
    if (textWidth(f, name) <= max_w) {
      textAt(p, f, kSoft, x, 105, name);
    } else {
      textAt(p, InterFont(53, QFont::DemiBold), kSoft, x, 102, name);
    }
  }
}

int CustomHudRenderer::drawClock(QPainter &p, const QRect &rect) {
  static qint64 shown_sec = -1;
  static QString hh, mm, date, weekday;
  const qint64 ms = QDateTime::currentMSecsSinceEpoch();
  if (ms / 1000 != shown_sec) {
    shown_sec = ms / 1000;
    const QDateTime utc = QDateTime::fromMSecsSinceEpoch(ms, Qt::UTC);
    const QDateTime now = time_zone.isValid() ? utc.toTimeZone(time_zone) : utc.toLocalTime();
    const QString days[] = {tr("Mon"), tr("Tue"), tr("Wed"), tr("Thu"), tr("Fri"), tr("Sat"), tr("Sun")};
    hh = now.toString("HH");
    mm = now.toString("mm");
    date = now.toString("M.dd");
    weekday = days[now.date().dayOfWeek() - 1];
  }

  const int w = 410, h = 118, x = rect.width() - 40 - w, y = 40;
  glassRect(p, QRectF(x, y, w, h), 34);

  const QFont tf = monoFont(74, QFont::Bold);
  static const qreal adv = QFontMetricsF(tf).horizontalAdvance('0');
  const int base = y + 86, tx = x + 30;
  textAt(p, tf, kInk, tx, base, hh);
  QColor colon = kLane;
  colon.setAlpha(90 + 165 * (0.5 + 0.5 * std::cos(2 * M_PI * (ms % 1000) / 1000.0)));
  textAt(p, tf, colon, tx + adv * 2, base, ":");
  textAt(p, tf, kInk, tx + adv * 3, base, mm);

  const int right = x + w - 30;
  textRight(p, InterFont(34, QFont::DemiBold), kSoft, right, y + 50, weekday);
  textRight(p, monoFont(34), kMuted, right, y + 92, date);
  return y + h;
}

int CustomHudRenderer::drawDeviceState(QPainter &p, const QRect &rect, int top) {
  const SubMaster &sm = *(uiState()->sm);
  const auto device_state = sm["deviceState"].getDeviceState();

  struct Row {
    const QPixmap *icon;
    QString label, value;
    QColor color;
    QString suffix;
    QColor suffix_color;
  };
  std::vector<Row> rows;

  const float accuracy = sm["gpsLocationExternal"].getGpsLocationExternal().getHorizontalAccuracy();
  const bool gps_valid = accuracy >= 0.01f && accuracy <= 20.f;
  rows.push_back({&ic_gps, "GPS", gps_valid ? QString::number(accuracy, 'f', 1) + "m" : QString("-"),
                  gps_valid ? kInk : kMuted, {}, {}});

  if (isNpilotOS()) {
    static uint64_t read_ns = 0;
    static QString capacity;
    static bool charging = false;
    if (read_ns == 0 || nanos_since_boot() - read_ns >= 1e9) {
      read_ns = nanos_since_boot();
      capacity = readPowerSupply("battery/present") == "0" ? QString() : readPowerSupply("battery/capacity");
      charging = readPowerSupply("battery/current_avg").toInt() > 0;
    }
    if (!capacity.isEmpty()) {
      rows.push_back({&ic_battery, tr("Battery"), capacity + "%", charging ? kInk : kWarn,
                      charging ? "↑" : "↓", charging ? kGood : kWarn});
    }
  }

  const float free_space = device_state.getFreeSpacePercent();
  rows.push_back({&ic_storage, tr("Storage"), QString::number((int)std::round(free_space)) + "%",
                  free_space < 10 ? kBadText : (free_space < 20 ? kWarn : kInk), {}, {}});

  const auto cpu_temps = device_state.getCpuTempC();
  float cpu_temp = 0.f;
  for (int i = 0; i < std::size(cpu_temps); i++) {
    cpu_temp += cpu_temps[i];
  }
  if (std::size(cpu_temps) > 0) {
    cpu_temp /= (float)std::size(cpu_temps);
  }
  rows.push_back({&ic_cpu, "CPU", QString::number((int)std::round(cpu_temp)) + "°C",
                  cpu_temp >= 85 ? kBadText : (cpu_temp >= 70 ? kWarn : kInk), {}, {}});

  if (isNpilotOS()) {
    static uint64_t model_read_ns = 0;
    static bool external_model = false;
    static std::string model_status;
    if (model_read_ns == 0 || nanos_since_boot() - model_read_ns >= 1e9) {
      model_read_ns = nanos_since_boot();
      Params params;
      external_model = !params.get("JetlinkAddress").empty();
      model_status = params.get("JetlinkStatus");
    }
    if (external_model) {
      const auto model = sm["modelV2"].getModelV2();
      QString value = "-";
      QColor color = kMuted;
      const bool alive = sm.alive("modelV2");
      if (alive && model.getBig()) {
        const int ms = std::round(model.getModelExecutionTime() * 1000);
        value = QString::number(ms) + "ms";
        color = ms > 50 ? kWarn : kGood;
      } else if (alive && (model_status == "ready" || model_status == "running")) {
        value = tr("Ready");
        color = kInk;
      } else if (alive && (model_status == "reconnecting" || model_status == "not connected")) {
        value = tr("Lost");
        color = kWarn;
      } else if (alive && !model_status.empty()) {
        value = tr("Error");
        color = kBadText;
      }
      rows.push_back({&ic_model, tr("Ext. model"), value, color, {}, {}});
    }
  }

  const int w = 410, x = rect.width() - 40 - w, y = top, row_h = 55, gap = 16, pad = 24;
  const int n = rows.size();
  const int h = pad * 2 + n * row_h + (n - 1) * gap;
  glassRect(p, QRectF(x, y, w, h), 34);

  const QFont lf = InterFont(37, QFont::DemiBold), vf = monoFont(48, QFont::Bold);
  for (int i = 0; i < n; i++) {
    const Row &r = rows[i];
    const int ry = y + pad + i * (row_h + gap);
    p.drawPixmap(QPointF(x + 28, ry + 7), *r.icon);
    textAt(p, lf, kMuted, x + 28 + 44 + 12, ry + 41, r.label);
    int right = x + w - 28;
    if (!r.suffix.isEmpty()) {
      textRight(p, vf, r.suffix_color, right, ry + 44, r.suffix);
      right -= textWidth(vf, r.suffix) + 4;
    }
    textRight(p, vf, r.color, right, ry + 44, r.value);
  }
  return y + h;
}

void CustomHudRenderer::drawSteer(QPainter &p, const QRect &rect, int top) {
  const SubMaster &sm = *(uiState()->sm);
  const float steer_angle = sm["carState"].getCarState().getSteeringAngleDeg();
  const float desire_angle = sm["carControl"].getCarControl().getActuators().getSteeringAngleDeg();

  const int w = 410, h = 170, x = rect.width() - 40 - w;
  glassRect(p, QRectF(x, top, w, h), 34);

  p.save();
  p.translate(x + 30 + 48, top + h / 2);
  p.rotate(-steer_angle);
  p.drawPixmap(QPointF(-48, -48), ic_wheel);
  p.restore();

  const int tx = x + 30 + 96 + 22;
  textAt(p, monoFont(57, QFont::Bold), kInk, tx, top + 76, QString::number((int)std::round(steer_angle)) + "°");
  const QFont lf = InterFont(37, QFont::Medium);
  const QString label = tr("Target");
  textAt(p, lf, kMuted, tx, top + 138, label);
  textAt(p, monoFont(44), kTarget, tx + textWidth(lf, label) + 12, top + 138,
         QString::number((int)std::round(desire_angle)) + "°");
}

void CustomHudRenderer::drawBottomChips(QPainter &p, const QRect &rect) {
  const SubMaster &sm = *(uiState()->sm);
  const auto car_state = sm["carState"].getCarState();
  const auto ex_state = car_state.getExState();
  const auto car_params = sm["carParams"].getCarParams();
  const auto tpms = ex_state.getTpms();

  const int h = 156, y = rect.height() - 60 - h, label_base = y + 138;
  const QFont lf = InterFont(37, QFont::DemiBold);
  int x = 40;

  // cruise gap
  {
    const int gap = car_state.getCruiseState().getLeadDistanceBars();
    const int w = 190;
    glassRect(p, QRectF(x, y, w, h), 34);

    const int bar_heights[4] = {22, 33, 45, 56};
    const int bx = x + (w - (4 * 20 + 3 * 8)) / 2, bottom = y + 22 + 56;
    p.setPen(Qt::NoPen);
    for (int i = 0; i < 4; i++) {
      p.setBrush(i < gap ? kGood : QColor(255, 255, 255, 46));
      p.drawRoundedRect(QRectF(bx + i * 28, bottom - bar_heights[i], 20, bar_heights[i]), 5, 5);
    }

    textCentered(p, lf, kMuted, x + w / 2, label_base, tr("Gap"));
    x += w + 20;
  }

  {
    const bool on = car_state.getBrakeLights();
    const int w = 190;
    if (on) {
      glassRect(p, QRectF(x, y, w, h), 34, QColor(229, 72, 77, 71), QColor(229, 72, 77, 153));
    } else {
      glassRect(p, QRectF(x, y, w, h), 34);
    }
    p.setOpacity(on ? 1.0 : 0.25);
    p.drawPixmap(QPointF(x + (w - 70) / 2, y + 18), ic_brake);
    p.setOpacity(1.0);
    textCentered(p, lf, on ? kInk : kMuted, x + w / 2, label_base, tr("Brake"));
    x += w + 20;
  }

  // auto hold
  if (car_params.getExFlags() & 1) {
    const int autohold = ex_state.getAutoHold();
    if (autohold >= 0) {
      const int w = 190;
      const QColor color = autohold > 1 ? kWarn : QColor(127, 227, 154);
      if (autohold > 0) {
        const QColor base = autohold > 1 ? kWarn : kGood;
        glassRect(p, QRectF(x, y, w, h), 34, QColor(base.red(), base.green(), base.blue(), 56),
                  QColor(base.red(), base.green(), base.blue(), 140));
      } else {
        glassRect(p, QRectF(x, y, w, h), 34);
      }
      const QPointF c(x + w / 2, y + 18 + 35);
      p.setOpacity(autohold > 0 ? 1.0 : 0.25);
      p.setPen(QPen(color, 6));
      p.setBrush(Qt::NoBrush);
      p.drawEllipse(c, 23, 23);
      textCentered(p, InterFont(28, QFont::ExtraBold), color, c.x(), c.y() + 10, "A");
      p.setOpacity(1.0);
      textCentered(p, lf, autohold > 0 ? kInk : kMuted, x + w / 2, label_base, tr("Auto Hold"));
      x += w + 20;
    }
  }

  const float fl = tpms.getFl(), fr = tpms.getFr(), rl = tpms.getRl(), rr = tpms.getRr();
  if (tpms.getEnabled() && (tpmsValid(fl) || tpmsValid(fr) || tpmsValid(rl) || tpmsValid(rr))) {
    const QFont f = monoFont(44, QFont::Bold);
    const int nw = textWidth(f, "00"), w = 26 + nw + 14 + 40 + 14 + nw + 26;
    glassRect(p, QRectF(x, y, w, h), 34);
    const int car_x = x + 26 + nw + 14, right_x = car_x + 40 + 14;
    p.drawPixmap(QPointF(car_x, y + 30), ic_tire);
    textRight(p, f, tpmsColor(fl), car_x - 14, y + 72, tpmsText(fl));
    textAt(p, f, tpmsColor(fr), right_x, y + 72, tpmsText(fr));
    textRight(p, f, tpmsColor(rl), car_x - 14, y + 128, tpmsText(rl));
    textAt(p, f, tpmsColor(rr), right_x, y + 128, tpmsText(rr));
  }
}

void CustomHudRenderer::drawInfoText(QPainter &p, const QRect &rect) {
  const SubMaster &sm = *(uiState()->sm);
  const auto car_params = sm["carParams"].getCarParams();
  const auto live_params = sm["liveParameters"].getLiveParameters();
  const auto car_control = sm["carControl"].getCarControl();
  const auto live_torque_params = sm["liveTorqueParameters"].getLiveTorqueParameters();
  const auto torque_state = sm["controlsState"].getControlsState().getLateralControlState().getTorqueState();
  const auto ex_state = sm["carState"].getCarState().getExState();
  const auto live_delay = sm["liveDelay"].getLiveDelay();

  QString tp, ltp, ao, sr, sad, lad;
  tp.sprintf("%.2f/%.2f", torque_state.getLatAccelFactor(), torque_state.getFriction());
  ltp.sprintf("%.2f/%.2f/%.0f", live_torque_params.getLatAccelFactorRaw(), live_torque_params.getFrictionCoefficientRaw(),
              live_torque_params.getTotalBucketPoints());
  ao.sprintf("%.2f/%.2f", live_params.getAngleOffsetDeg(), live_params.getAngleOffsetAverageDeg());
  sr.sprintf("%.2f", car_control.getSteerRatio());
  sad.sprintf("%.2f", live_delay.getLateralDelay());
  lad.sprintf("%.2f", ex_state.getLongActuatorDelay());

  const std::pair<const char *, QString> items[] = {
    {"TP", tp}, {"LTP", ltp}, {"AO", ao}, {"SR", sr}, {"SAD", sad}, {"LAD", lad},
    {"SCC", QString::number(car_params.getSccBus())},
  };

  const QFont f = monoFont(35);
  static const qreal char_w = QFontMetricsF(f).horizontalAdvance('0');
  const QColor key_color(238, 241, 244, 217), value_color(238, 241, 244, 140);
  qreal x = 60;
  const int baseline = rect.height() - 14;
  for (const auto &[key, value] : items) {
    textAt(p, f, key_color, x, baseline, key);
    x += char_w * (strlen(key) + 1);
    textAt(p, f, value_color, x, baseline, value);
    x += char_w * (value.size() + 2);
  }
}

void CustomHudRenderer::drawLeadTag(QPainter &p, const QPointF &vd, float d_rel, float d_rel2, const QRect &surface_rect) {
  const float sz = std::clamp((25 * 30) / (d_rel / 3 + 30), 15.0f, 30.0f) * 2.35;
  const float x = std::clamp<float>(vd.x(), 0.f, surface_rect.width() - sz / 2);
  const float y = std::min<float>(vd.y(), surface_rect.height() - sz * 0.6);

  const QFont f1 = monoFont(48, QFont::Bold), f2 = InterFont(37, QFont::Medium);
  const QString t1 = QString::number(d_rel, 'f', 1) + "m";
  const QString t2 = d_rel2 > 0 ? QString("· %1 %2m").arg(tr("2nd")).arg((int)std::round(d_rel2)) : QString();
  const int w1 = textWidth(f1, t1), w2 = t2.isEmpty() ? 0 : textWidth(f2, t2) + 22;
  const int h = 72, w = 44 + w1 + w2;
  qreal left = x + sz * 1.6 + 24;
  if (left + w > surface_rect.width() - 20) {
    left = x - sz * 1.6 - 24 - w;
  }
  const QRectF r(left, std::min<qreal>(y + sz / 2 - h / 2, surface_rect.height() - 48 - h), w, h);

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  glassRect(p, r, h / 2.0);
  const qreal baseline = r.center().y() + 17;
  textAt(p, f1, kInk, r.left() + 22, baseline, t1);
  if (!t2.isEmpty()) {
    textAt(p, f2, kSoft, r.left() + 22 + w1 + 22, baseline, t2);
  }
  p.restore();
}

void CustomHudRenderer::drawTurnSignals(QPainter &p, const QRect &rect) {

  static int blink_index = 0;
  static int blink_wait = 0;
  static double prev_ts = 0.0;

  if(blink_wait > 0) {
    blink_wait--;
    blink_index = 0;
  }
  else {
    const SubMaster &sm = *(uiState()->sm);
    auto car_state = sm["carState"].getCarState();
    //const auto ex_state = car_state.getExState();
    bool left_on = car_state.getLeftBlinker();
    bool right_on = car_state.getRightBlinker();

    const float img_alpha = 0.8f;
    const int fb_w = rect.width() / 2 - 200;
    const int center_x = rect.width() / 2;
    const int w = fb_w / 25;
    const int h = 160;
    const int gap = fb_w / 25;
    const int margin = (int)(fb_w / 3.8f);
    const int base_y = (rect.height() - h) / 2;
    const int draw_count = 8;

    int x = center_x;
    int y = base_y;

    if(left_on) {
      for(int i = 0; i < draw_count; i++) {
        float alpha = img_alpha;
        int d = std::abs(blink_index - i);
        if(d > 0)
          alpha /= d*2;

        p.setOpacity(alpha);
        float factor = (float)draw_count / (i + draw_count);
        p.drawPixmap(x - w - margin, y + (h-h*factor)/2, w*factor, h*factor, ic_turn_signal_l);
        x -= gap + w;
      }
    }

    x = center_x;
    if(right_on) {
      for(int i = 0; i < draw_count; i++) {
        float alpha = img_alpha;
        int d = std::abs(blink_index - i);
        if(d > 0)
          alpha /= d*2;

        float factor = (float)draw_count / (i + draw_count);
        p.setOpacity(alpha);
        p.drawPixmap(x + margin, y + (h-h*factor)/2, w*factor, h*factor, ic_turn_signal_r);
        x += gap + w;
      }
    }

    if(left_on || right_on) {

      double now = millis_since_boot();
      if(now - prev_ts > 900/UI_FREQ) {
        prev_ts = now;
        blink_index++;
      }

      if(blink_index >= draw_count) {
        blink_index = draw_count - 1;
        blink_wait = UI_FREQ/4;
      }
    }
    else {
      blink_index = 0;
    }
  }
}
