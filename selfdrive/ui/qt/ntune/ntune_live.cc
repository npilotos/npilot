#include "selfdrive/ui/qt/ntune/ntunewidget.h"

#include <functional>

#include "common/params.h"
#include "selfdrive/ui/ui.h"

TorqueLearnState readTorqueLearnState() {
  TorqueLearnState s;
  auto fill = [&](const cereal::LiveTorqueParametersData::Reader &t) {
    s.known = true;
    s.percent = t.getCalPerc();
    s.valid = t.getLiveValid();
    s.latAccelFactor = t.getLatAccelFactorFiltered();
    s.friction = t.getFrictionCoefficientFiltered();
  };

  UIState *ui = uiState();
  if (ui->scene.started && ui->sm->alive("liveTorqueParameters")) {
    fill((*ui->sm)["liveTorqueParameters"].getLiveTorqueParameters());
    return s;
  }

  std::string bytes = Params().get("LiveTorqueParameters");
  if (!bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
      fill(cmsg.getRoot<cereal::Event>().getLiveTorqueParameters());
    } catch (kj::Exception) {
      s = TorqueLearnState();
    }
  }
  return s;
}

bool readCarTorqueDefaults(float *latAccelFactor, float *friction) {
  std::string bytes = Params().get("CarParamsPersistent");
  if (bytes.empty()) return false;
  try {
    AlignedBuffer aligned_buf;
    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
    auto CP = cmsg.getRoot<cereal::CarParams>();
    if (!CP.getLateralTuning().isTorque()) return false;
    *latAccelFactor = CP.getLateralTuning().getTorque().getLatAccelFactor();
    *friction = CP.getLateralTuning().getTorque().getFriction();
    return true;
  } catch (kj::Exception) {
    return false;
  }
}

static bool readCarParams(const std::function<void(const cereal::CarParams::Reader &)> &fn) {
  std::string bytes = Params().get("CarParamsPersistent");
  if (bytes.empty()) return false;
  try {
    AlignedBuffer aligned_buf;
    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
    fn(cmsg.getRoot<cereal::CarParams>());
    return true;
  } catch (kj::Exception) {
    return false;
  }
}

CarLateralKind readCarLateralKind() {
  CarLateralKind kind = CarLateralKind::Unknown;
  readCarParams([&](const cereal::CarParams::Reader &CP) {
    const bool torque = CP.getSteerControlType() == cereal::CarParams::SteerControlType::TORQUE &&
                        CP.getLateralTuning().isTorque();
    kind = torque ? CarLateralKind::Torque : CarLateralKind::Other;
  });
  return kind;
}

bool readCarSteerRatio(float *steerRatio) {
  float sr = 0.f;
  if (!readCarParams([&](const cereal::CarParams::Reader &CP) { sr = CP.getSteerRatio(); }) || sr <= 0.f) return false;
  *steerRatio = sr;
  return true;
}

SteerRatioLearnState readSteerRatioLearnState() {
  SteerRatioLearnState s;
  UIState *ui = uiState();
  if (ui->scene.started && ui->sm->alive("liveParameters")) {
    s.known = true;
    s.steerRatio = (*ui->sm)["liveParameters"].getLiveParameters().getSteerRatio();
    return s;
  }

  std::string bytes = Params().get("LiveParametersV2");
  if (!bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(bytes.data(), bytes.size()));
      s.steerRatio = cmsg.getRoot<cereal::Event>().getLiveParameters().getSteerRatio();
      s.known = s.steerRatio > 0.f;
    } catch (kj::Exception) {
      s = SteerRatioLearnState();
    }
  }
  return s;
}
