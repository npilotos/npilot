import os
import operator
import platform

from cereal import car
from openpilot.common.params import Params
from openpilot.system.micd import CABIN_NOISE_VOLUME
from openpilot.system.hardware import PC, TICI, NPILOT
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess

WEBCAM = os.getenv("USE_WEBCAM") is not None

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def npilot_onroad_test(params: Params) -> bool:
  # nPilotOS onroad test from the home screen (no car or panda): never logs or records, whatever the toggles
  return NPILOT and params.get_bool("NpilotOnroadTest")

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  if NPILOT:
    run = run and (params.get_bool("NpilotLogging") or params.get_bool("NpilotRecordVideo"))
  return started and run and not npilot_onroad_test(params)

def video(started: bool, params: Params, CP: car.CarParams) -> bool:
  # nPilotOS records road + wide video (hardware HEVC, ~300 MB a minute) only on request, never in the onroad test
  return started and (not NPILOT or params.get_bool("NpilotRecordVideo")) and not npilot_onroad_test(params)

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox)
  return started and use_ublox

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

def microphone(started: bool, params: Params, CP: car.CarParams) -> bool:
  # without CABIN_NOISE_VOLUME only audio recording (loggerd, feedbackd) needs micd
  return iscar(started, params, CP) and (CABIN_NOISE_VOLUME or params.get_bool("RecordAudio") or params.get_bool("RecordAudioFeedback"))

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def wired_model(started: bool, params: Params, CP: car.CarParams) -> bool:
  return (params.get("JetlinkAddress") or "").partition(":")[0].strip().lower() == "auto"

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def not_engaged(started: bool, params: Params, CP: car.CarParams) -> bool:
  # Run while disengaged, even onroad. hardwared sets IsEngaged from selfdriveState. Stop on engagement.
  if params.get_bool("DisableUpdates"):
    return False
  return not started or not params.get_bool("IsEngaged")

def or_(*fns):
  return lambda *args: operator.or_(*(fn(*args) for fn in fns))

def and_(*fns):
  return lambda *args: operator.and_(*(fn(*args) for fn in fns))

procs = [
  DaemonProcess("manage_athenad", "system.athena.manage_athenad", "AthenadPid"),

  # nPilotOS: rlog/qlog (community toggle NpilotLogging) and swaglog; video only with NpilotRecordVideo
  NativeProcess("loggerd", "system/loggerd", ["./loggerd"], logging),
  # its stderr also in ~/.comma/encoderd.log: it aborted once at the start of a drive (2026-10-28, exit -6) with the
  # message lost from the tmux scrollback
  NativeProcess("encoderd", "system/loggerd", ["./encoderd"], video, stderr_log=os.path.expanduser("~/.comma/encoderd.log")),
  NativeProcess("stream_encoderd", "system/loggerd", ["./encoderd", "--stream"], notcar),
  PythonProcess("logmessaged", "system.logmessaged", always_run, enabled=NPILOT),

  NativeProcess("camerad", "system/camerad", ["./camerad"], driverview, enabled=not WEBCAM and not NPILOT),
  PythonProcess("npilot_camerad", "system.npilot.camerad", driverview, enabled=NPILOT),
  PythonProcess("webcamerad", "tools.webcam.camerad", driverview, enabled=WEBCAM),
  #NativeProcess("logcatd", "system/logcatd", ["./logcatd"], only_onroad, platform.system() != "Darwin"),
  NativeProcess("proclogd", "system/proclogd", ["./proclogd"], only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "system.micd", microphone),
  PythonProcess("timed", "system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "selfdrive.modeld.modeld", only_onroad),
  PythonProcess("dmonitoringmodeld", "selfdrive.modeld.dmonitoringmodeld", driverview, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("npilot_sensord", "system.npilot.sensord", only_onroad, enabled=NPILOT),
  # always: the sidebar GPS metric shows the fix before driving (NPilotGnss keeps GPS on while connected)
  PythonProcess("npilot_gpsd", "system.npilot.gpsd", always_run, enabled=NPILOT),
  PythonProcess("npilot_wired_link", "system.npilot.wired_link", wired_model, enabled=NPILOT),
  NativeProcess("npilot_iphone_link", "system/npilot", ["./iphone_link"], and_(only_onroad, wired_model), enabled=NPILOT),
  NativeProcess("npilot_mac_link", "system/npilot", ["./mac_link"], wired_model, enabled=NPILOT),
  # the UI exits to apply a language change and relies on the watchdog to come back (also on nPilotOS)
  NativeProcess("ui", "selfdrive/ui", ["./ui"], always_run, watchdog_max_dt=(5 if not PC or NPILOT else None)),
  PythonProcess("raylib_ui", "selfdrive.ui.ui", always_run, enabled=False, watchdog_max_dt=(5 if not PC else None)),
  PythonProcess("soundd", "selfdrive.ui.soundd", only_onroad),
  PythonProcess("locationd", "selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  #PythonProcess("joystickd", "tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "selfdrive.car.card", only_onroad),
  PythonProcess("deleter", "system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "selfdrive.monitoring.dmonitoringd", driverview, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "system.qcomgpsd.qcomgpsd", qcomgps, enabled=TICI),
  PythonProcess("pandad", "selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "selfdrive.locationd.lagd", only_onroad),
  NativeProcess("ubloxd", "system/ubloxd", ["./ubloxd"], ublox, enabled=TICI),
  PythonProcess("pigeond", "system.ubloxd.pigeond", ublox, enabled=TICI),
  PythonProcess("plannerd", "selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("radard", "selfdrive.controls.radard", only_onroad),
  PythonProcess("hardwared", "system.hardware.hardwared", always_run),
  #PythonProcess("tombstoned", "system.tombstoned", always_run, enabled=not PC),
  # Allow manual update checks, downloads and installation while disengaged onroad. updated.py skips new automatic checks onroad.
  PythonProcess("updated", "system.updated.updated", not_engaged, enabled=not PC or NPILOT),
  #PythonProcess("uploader", "system.loggerd.uploader", always_run),
  #PythonProcess("statsd", "system.statsd", always_run),
  #PythonProcess("feedbackd", "selfdrive.ui.feedback.feedbackd", only_onroad),

  # debug procs
  #NativeProcess("bridge", "cereal/messaging", ["./bridge"], notcar),
  #PythonProcess("webrtcd", "system.webrtc.webrtcd", notcar),
  #PythonProcess("webjoystick", "tools.bodyteleop.web", notcar),
  #PythonProcess("joystick", "tools.joystick.joystick_control", and_(joystick, iscar)),

  # neokii
  PythonProcess("navi_controller", "selfdrive.controls.neokii.navi_controller", always_run),
  #PythonProcess("navi_route", "selfdrive.controls.neokii.navi_route", only_onroad, enabled=Params().get_bool('UseExternalNaviRoutes')),
]

managed_processes = {p.name: p for p in procs}
