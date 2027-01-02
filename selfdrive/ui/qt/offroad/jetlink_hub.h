#pragma once

#include <QWidget>

// the cable an inference device is plugged in with; processor is the JetlinkDevice param while it is connected
enum class JetlinkCable { None, Usb, Ethernet };
JetlinkCable jetlinkCable(const QString &processor = "");
// what it is, e.g. "Jetson", or empty when unknown
QString jetlinkDevice(const QString &processor = "");

// nPilotOS: how the phone, charger, panda and inference device plug into the USB hub, and which of them are connected.
class JetlinkHub : public QWidget {
  Q_OBJECT

public:
  explicit JetlinkHub(QWidget *parent = nullptr);
  void refresh(bool panda_connected, bool model_connected, const QString &processor);

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  struct Links {
    bool hub, charger, panda, lan, usb, model;
    QString device;
    bool operator==(const Links &o) const { return hub == o.hub && charger == o.charger && panda == o.panda && lan == o.lan && usb == o.usb && model == o.model && device == o.device; }
  };
  Links links = {};
};
