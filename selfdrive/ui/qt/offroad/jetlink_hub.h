#pragma once

#include <QWidget>

// the cable an inference device is plugged in with
enum class JetlinkCable { None, Usb, Ethernet };
JetlinkCable jetlinkCable();

// nPilotOS: how the phone, charger, panda and inference device plug into the USB hub, and which of them are connected.
class JetlinkHub : public QWidget {
  Q_OBJECT

public:
  explicit JetlinkHub(QWidget *parent = nullptr);
  void refresh(bool panda_connected, bool model_connected);

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  struct Links {
    bool hub, charger, panda, lan, usb, model;
    bool operator==(const Links &o) const { return hub == o.hub && charger == o.charger && panda == o.panda && lan == o.lan && usb == o.usb && model == o.model; }
  };
  Links links = {};
};
