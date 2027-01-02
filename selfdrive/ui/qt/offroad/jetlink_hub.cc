#include "selfdrive/ui/qt/offroad/jetlink_hub.h"

#include <algorithm>
#include <utility>

#include <QDir>
#include <QFile>
#include <QPainter>
#include <QPainterPath>
#include <QRegularExpression>
#include <QTransform>

#include "selfdrive/ui/qt/util.h"

namespace {

const int DRAWING_WIDTH = 1780;
const int DRAWING_HEIGHT = 436;
const int TOP_MARGIN = 24;

const QColor INK("#eef1f4"), MUTED("#9aa4b0"), OFF("#7f8994"), DARK("#111417"), CARD("#1d2126"), FACE("#262b31");
const QColor YELLOW("#f4c21b"), BLUE("#6fb1ff"), GREEN("#5fcf80"), RED("#ff7a5c");

QString readFile(const QString &path) {
  QFile f(path);
  return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()).trimmed() : QString();
}

bool hubConnected() {
  const QString root = "/sys/bus/usb/devices/";
  for (const QString &name : QDir(root).entryList(QDir::AllEntries | QDir::System | QDir::NoDotAndDotDot)) {
    if (!name.startsWith("usb") && readFile(root + name + "/bDeviceClass") == "09") return true;
  }
  return false;
}

// An iPhone, or an Android phone with USB debugging on; empty without one
QString connectedPhone() {
  const QString root = "/sys/bus/usb/devices/";
  for (const QString &name : QDir(root).entryList(QDir::AllEntries | QDir::System | QDir::NoDotAndDotDot)) {
    const QString path = root + name;
    if (readFile(path + "/idVendor") == "05ac" && readFile(path + "/idProduct").startsWith("12a")) {
      return readFile(path + "/product") == "iPad" ? "iPad" : "iPhone";
    }
    if (readFile(path + "/bInterfaceClass") == "ff" && readFile(path + "/bInterfaceSubClass") == "42" &&
        readFile(path + "/bInterfaceProtocol") == "01") return "Android";
  }
  return "";
}

// The kernel calls an Ethernet adapter eth, and a computer on a USB cable usb; empty without one
QString connectedNetwork(const QString &kind) {
  const QRegularExpression wired("^" + kind + "\\d+$");
  const QString root = "/sys/class/net/";
  for (const QString &name : QDir(root).entryList(QDir::AllEntries | QDir::System | QDir::NoDotAndDotDot)) {
    if (wired.match(name).hasMatch() && readFile(root + name + "/carrier") == "1") return name;
  }
  return "";
}

// The computer a processor is in; empty for a phone's. An iPad may have a Mac's processor.
QString computerWith(const QString &processor, const QString &phone) {
  if (processor.contains("Orin") || processor.contains("Jetson")) return "Jetson";
  if (processor.contains("Apple_M") && phone != "iPad") return "Mac";
  for (const char *maker : {"NVIDIA", "AMD", "Intel"}) {
    if (processor.contains(maker)) return "PC";
  }
  return "";
}

QPen roundPen(const QColor &color, qreal width) {
  return QPen(color, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
}

void box(QPainter &p, const QRectF &r, qreal radius, const QBrush &fill, const QColor &line, qreal width) {
  p.setPen(QPen(line, width));
  p.setBrush(fill);
  p.drawRoundedRect(r, radius, radius);
}

void solid(QPainter &p, const QRectF &r, qreal radius, const QColor &color) {
  p.setPen(Qt::NoPen);
  p.setBrush(color);
  p.drawRoundedRect(r, radius, radius);
}

void dot(QPainter &p, const QPointF &center, qreal radius, const QColor &color) {
  p.setPen(Qt::NoPen);
  p.setBrush(color);
  p.drawEllipse(center, radius, radius);
}

// y is the baseline; text wider than max_width is drawn smaller
void text(QPainter &p, qreal x, qreal y, const QString &s, int size, const QColor &color, QFont::Weight weight,
          Qt::Alignment align = Qt::AlignLeft, int max_width = 0) {
  InterFont font(size, weight);
  int width = QFontMetrics(font).horizontalAdvance(s);
  if (max_width > 0 && width > max_width) {
    font.setPixelSize(size * max_width / width);
    width = QFontMetrics(font).horizontalAdvance(s);
  }
  p.setFont(font);
  p.setPen(color);
  p.drawText(QPointF(align == Qt::AlignHCenter ? x - width / 2.0 : x, y), s);
}

void cable(QPainter &p, const QPointF &a, const QPointF &c1, const QPointF &c2, const QPointF &b, QColor color, bool connected) {
  QPainterPath path(a);
  path.cubicTo(c1, c2, b);
  QPen pen = roundPen(color, 11);
  if (!connected) {
    color.setAlphaF(0.55);
    pen = roundPen(color, 9);
    pen.setDashPattern({0.1, 2.3});
  }
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);
  p.drawPath(path);
}

void state(QPainter &p, qreal x, qreal y, const QString &s, bool connected, Qt::Alignment align = Qt::AlignLeft, const QColor &on_color = GREEN) {
  const QColor color = connected ? on_color : OFF;
  if (align == Qt::AlignHCenter) x -= (QFontMetrics(InterFont(31, QFont::DemiBold)).horizontalAdvance(s) + 30) / 2.0;
  p.setPen(QPen(color, 3));
  p.setBrush(connected ? QBrush(color) : QBrush(Qt::NoBrush));
  p.drawEllipse(QPointF(x + 9, y - 11), 9, 9);
  text(p, x + 30, y, s, 31, color, QFont::DemiBold);
}

// device icons in a 120x100 box

void drawPhone(QPainter &p) {
  box(p, {4, 22, 112, 58}, 10, FACE, INK, 5);
  dot(p, {18, 51}, 4, INK);
  p.setPen(roundPen(YELLOW, 5));
  p.drawLine(44, 68, 56, 40);
  p.drawLine(76, 68, 64, 40);
}

void drawCharger(QPainter &p) {
  box(p, {30, 14, 60, 52}, 12, FACE, INK, 5);
  box(p, {42, 66, 36, 24}, 6, FACE, INK, 5);
  p.setPen(Qt::NoPen);
  p.setBrush(YELLOW);
  p.drawPolygon(QPolygonF({{63, 22}, {50, 43}, {59, 43}, {56, 58}, {70, 36}, {61, 36}}));
}

// draws on a w x h rectangle laid over the quad (top left, top right, bottom right, bottom left)
template <typename Draw>
void onFace(QPainter &p, const QPolygonF &quad, qreal w, qreal h, Draw draw) {
  QTransform face;
  if (!QTransform::quadToQuad(QPolygonF({{0, 0}, {w, 0}, {w, h}, {0, h}}), quad, face)) return;
  p.save();
  p.setTransform(face, true);
  draw();
  p.restore();
}

void drawPanda(QPainter &p) {
  p.translate(60, 51);
  p.scale(0.83, 0.83);
  p.translate(-60, -51);
  const QPolygonF top({{2, 32}, {74, 15}, {118, 29}, {42, 46}});
  const QPolygonF front({{2, 32}, {42, 46}, {43, 87}, {4, 71}});
  const QPolygonF side({{42, 46}, {118, 29}, {117, 67}, {43, 87}});
  const QColor edge("#a8341a");
  const std::pair<const QPolygonF &, QColor> faces[] = {{top, "#f47a4d"}, {front, "#d94a28"}, {side, "#ea5a33"}};
  for (const auto &[quad, color] : faces) {
    p.setPen(roundPen(color, 3));
    p.setBrush(color);
    p.drawPolygon(quad);
  }
  p.setPen(roundPen(edge, 1.5));
  p.drawPolyline(QPolygonF({{29, 25.6}, {71, 39.5}, {71, 45}, {118, 34.5}}));
  onFace(p, front, 40, 40, [&]() {
    box(p, {4, 14, 11, 12}, 5, DARK, edge, 1.5);
    box(p, {19, 9, 17, 22}, 2, DARK, edge, 1.5);
    solid(p, {22, 12, 4, 16}, 1, INK);
  });
  onFace(p, side, 78, 40, [&]() {
    text(p, 41, 30, "panda", 21, edge, QFont::Bold, Qt::AlignHCenter);
  });
}

void drawChip(QPainter &p) {
  box(p, {28, 18, 64, 64}, 10, FACE, INK, 5);
  box(p, {46, 36, 28, 28}, 4, Qt::NoBrush, YELLOW, 4);
  p.setPen(roundPen(INK, 5));
  for (int y : {36, 50, 64}) {
    p.drawLine(14, y, 25, y);
    p.drawLine(95, y, 106, y);
  }
  for (int x : {46, 60, 74}) {
    p.drawLine(x, 5, x, 15);
    p.drawLine(x, 85, x, 95);
  }
}

// a crossed-out bolt centered on the origin
void drawNoPower(QPainter &p) {
  p.setPen(Qt::NoPen);
  p.setBrush(CARD);
  p.drawEllipse(QPointF(0, 0), 36, 36);
  p.setBrush(YELLOW);
  p.drawPolygon(QPolygonF({{3, -20}, {-12, 4}, {-2, 4}, {-5, 20}, {12, -5}, {2, -5}}));
  p.setPen(roundPen(RED, 5));
  p.setBrush(Qt::NoBrush);
  p.drawEllipse(QPointF(0, 0), 27, 27);
  p.drawLine(QPointF(-19, -19), QPointF(19, 19));
}

// ports centered on the origin

void drawUsbC(QPainter &p, const QColor &color) {
  box(p, {-24, -10, 48, 20}, 10, DARK, color, 4);
  solid(p, {-12, -2.5, 24, 5}, 2, color);
}

void drawUsbA(QPainter &p, const QColor &color) {
  box(p, {-28, -13, 56, 26}, 4, DARK, color, 4);
  solid(p, {-20, -6, 40, 8}, 1, color);
}

void drawLan(QPainter &p, const QColor &color) {
  p.setPen(QPen(color, 4, Qt::SolidLine, Qt::SquareCap, Qt::RoundJoin));
  p.setBrush(DARK);
  p.drawPolygon(QPolygonF({{-26, -20}, {26, -20}, {26, 14}, {12, 14}, {12, 22}, {-12, 22}, {-12, 14}, {-26, 14}}));
  for (int i = 0; i < 5; i++) p.fillRect(QRectF(-18 + i * 8, -14, 4, 10), color);
}

}  // namespace

JetlinkCable jetlinkCable(const QString &processor) {
  const QString phone = connectedPhone();
  if (!phone.isEmpty() && computerWith(processor, phone).isEmpty()) return JetlinkCable::Usb;
  if (!connectedNetwork("eth").isEmpty()) return JetlinkCable::Ethernet;
  return !connectedNetwork("usb").isEmpty() ? JetlinkCable::Usb : JetlinkCable::None;
}

QString jetlinkDevice(const QString &processor) {
  const QString phone = connectedPhone(), computer = computerWith(processor, phone);
  if (!computer.isEmpty()) return computer;
  if (!phone.isEmpty()) return phone;
  if (connectedNetwork("eth").isEmpty()) {
    const QString network = connectedNetwork("usb");
    if (network == "usb9") return "Mac";  // system/npilot/mac_link.cc
    if (!network.isEmpty() && readFile("/sys/class/net/" + network + "/device/../idVendor") == "0955") return "Jetson";
  }
  return "";
}

JetlinkHub::JetlinkHub(QWidget *parent) : QWidget(parent) {
  setFixedHeight(TOP_MARGIN + DRAWING_HEIGHT);
}

void JetlinkHub::refresh(bool panda_connected, bool model_connected, const QString &processor) {
  const QString power = "/sys/class/power_supply/";
  Links now = {};
  now.hub = hubConnected();
  now.charger = now.hub && (readFile(power + "ac/online") == "1" || readFile(power + "usb/online") == "1");
  now.panda = panda_connected;
  const QString connected_processor = model_connected ? processor : "";
  const JetlinkCable inference = jetlinkCable(connected_processor);
  now.lan = inference == JetlinkCable::Ethernet;
  now.usb = inference == JetlinkCable::Usb;
  now.model = (now.lan || now.usb) && model_connected;
  if (now.lan || now.usb) now.device = jetlinkDevice(connected_processor);
  if (now == links) return;
  links = now;
  update();
}

void JetlinkHub::paintEvent(QPaintEvent *event) {
  struct Device {
    QString name, cable, port;
    QColor color;
    bool connected;
    qreal port_x, x;
    int text_width;
    void (*icon)(QPainter &);
    void (*socket)(QPainter &, const QColor &);
  };
  const Device devices[] = {
    {tr("Car charger"), tr("USB-C cable"), "PD", YELLOW, links.charger, 1010, 665, 215, drawCharger, drawUsbC},
    {tr("Panda"), tr("USB A-A cable"), "USB-A", BLUE, links.panda, 1250, 1092, 272, drawPanda, drawUsbA},
    {links.device.isEmpty() ? tr("Inference device") : links.device, links.lan ? tr("Ethernet cable") : tr("USB cable"), links.lan ? "LAN" : "USB", GREEN,
     links.lan || links.usb, 1490, 1580, 196, drawChip, links.lan ? drawLan : drawUsbA},
  };
  const QString on = tr("connected"), off = tr("not connected");

  QPainter p(this);
  p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
  p.translate(0, TOP_MARGIN);
  const qreal scale = std::min(1.0, width() / (qreal)DRAWING_WIDTH);
  p.scale(scale, scale);

  for (const Device &d : devices) {
    const qreal end = d.x - 85;
    cable(p, {d.port_x, 142}, {d.port_x, 215}, {end, 165}, {end, 252}, d.color, d.connected);
  }
  cable(p, {402, 118}, {500, 118}, {540, 80}, {640, 80}, INK, links.hub);

  p.save();
  p.translate(1128, 192);
  drawNoPower(p);
  p.restore();
  text(p, 1170, 226, tr("Cable without 5V power"), 27, RED, QFont::Bold, Qt::AlignLeft, 300);

  box(p, {640, 14, 1000, 128}, 30, QColor("#2f353c"), QColor("#59626d"), 4);
  text(p, 690, 91, tr("USB hub"), 38, INK, QFont::Bold, Qt::AlignLeft, 240);

  int number = 1;
  for (const Device &d : devices) {
    text(p, d.port_x, 60, d.port, 30, MUTED, QFont::DemiBold, Qt::AlignHCenter);
    p.save();
    p.translate(d.port_x, 98);
    d.socket(p, d.color);
    p.restore();

    p.save();
    p.translate(d.x - 154, 266);
    p.scale(1.15, 1.15);
    d.icon(p);
    p.restore();

    dot(p, {d.x - 180, 290}, 25, d.color);
    text(p, d.x - 180, 302, QString::number(number++), 34, CARD, QFont::Bold, Qt::AlignHCenter);
    text(p, d.x + 4, 306, d.name, 40, INK, QFont::DemiBold, Qt::AlignLeft, d.text_width);
    text(p, d.x + 4, 346, d.cable, 29, MUTED, QFont::Medium, Qt::AlignLeft, d.text_width);
    const bool standby = d.icon == drawChip && d.connected && !links.model;
    state(p, d.x + 4, 390, standby ? tr("standby") : d.connected ? on : off, d.connected, Qt::AlignLeft, standby ? YELLOW : GREEN);
    if (standby) text(p, d.x + 34, 425, tr("when driving"), 27, MUTED, QFont::Medium, Qt::AlignLeft, d.text_width - 34);
  }

  p.save();
  p.translate(60, -14);
  p.scale(2.85, 2.85);
  drawPhone(p);
  p.restore();
  text(p, 230, 280, tr("Phone"), 42, INK, QFont::DemiBold, Qt::AlignHCenter);
  text(p, 230, 322, tr("the hub's own USB-C cable"), 30, MUTED, QFont::Medium, Qt::AlignHCenter, 400);
  state(p, 230, 366, links.hub ? on : off, links.hub, Qt::AlignHCenter);
}
