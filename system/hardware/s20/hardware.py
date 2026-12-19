"""nPilotOS (Galaxy S20): openpilot runs in an Ubuntu chroot on Android and
otherwise behaves as PC. Only what has to go through Android lives here."""
import os
import re
import subprocess

from cereal import log
from openpilot.system.hardware.base import ThermalConfig, ThermalZone
from openpilot.system.hardware.pc.hardware import Pc

NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength


def android(*args: str) -> None:
  # the chroot's npilot user has passwordless sudo; Android's root is /proc/1/root
  subprocess.run(["sudo", "-n", "chroot", "/proc/1/root", *args], check=False)


def android_output(*args: str) -> str:
  try:
    return subprocess.run(["sudo", "-n", "chroot", "/proc/1/root", *args], check=False,
                          capture_output=True, text=True, timeout=5).stdout
  except (OSError, subprocess.TimeoutExpired):
    return ""


class S20(Pc):
  _wifi_rssi: int | None = None
  _wifi_metered = False

  # the phone's own serial (Settings > About phone, `adb devices`): the chroot can't read Android's properties itself
  def get_serial(self):
    return android_output("/system/bin/getprop", "ro.serialno").strip() or super().get_serial()

  # /system/bin/reboot sets sys.powerctl like `adb reboot`, and init shuts
  # Android down in order. (svc power needs Android's environment, which sudo drops.)
  def reboot(self, reason=None):
    android("/system/bin/reboot", *([reason] if reason else []))

  def shutdown(self):
    android("/system/bin/reboot", "-p")

  def uninstall(self):
    from openpilot.common.params import Params
    os.chdir("/")
    route_count = Params().get("RouteCount")
    comma = os.path.expanduser("~/.comma")
    data = [os.path.join(comma, f) for f in os.listdir(comma) if f != "media"]
    data += [os.path.expanduser(f) for f in ("~/.git-credentials", "~/.cache")]
    data += [f"/data/{f}" for f in ("ntune", "npilot_camera.json", "safe_staging", "scons_cache", "pythonpath", "continue.sh")]
    subprocess.run(["sudo", "-n", "umount", "-l", "/data/safe_staging/merged"], check=False)
    subprocess.run(["sudo", "-n", "rm", "-rf", *data, "/data/openpilot/launch_openpilot.sh"], check=False)
    if route_count is not None:
      Params().put("RouteCount", route_count)
    subprocess.run(["sudo", "-n", "rm", "-rf", "/data/openpilot"], check=False)
    os.sync()
    self.reboot()

  # Snapdragon 865 sensors, as TICI lists its Snapdragon 845 ones: cpu-0-* the little
  # cluster, cpu-1-* the big and prime cores. They feed deviceState and the thermal bands.
  def get_thermal_config(self):
    return ThermalConfig(cpu=[ThermalZone(f"cpu-0-{i}-usr") for i in range(4)] +
                             [ThermalZone(f"cpu-1-{i}-usr") for i in range(8)],
                         gpu=[ThermalZone("gpuss-0-usr"), ThermalZone("gpuss-1-usr")],
                         dsp=ThermalZone("q6-hvx-usr"),
                         memory=ThermalZone("ddr-usr"),
                         pmic=[ThermalZone("pm8150_tz"), ThermalZone("pm8150l_tz")])

  # Android owns Wi-Fi; the chroot has no NetworkManager and the kernel has no
  # /proc/net/wireless. hardwared and athenad read the type and then the strength
  # and metered state, so one `cmd wifi status` serves all three.
  def get_network_type(self):
    out = android_output("/system/bin/cmd", "wifi", "status")
    if "Wifi is connected" not in out:
      self._wifi_rssi = None
      self._wifi_metered = False
      return NetworkType.none
    rssi = re.search(r"RSSI: (-?\d+)", out)
    self._wifi_rssi = int(rssi.group(1)) if rssi else None
    # Android's verdict (the access point's hint, e.g. a phone hotspot, or the user's
    # per-network setting), as NetworkManager's Metered property on TICI
    caps = re.search(r"NetworkCapabilities: .*", out)
    self._wifi_metered = "NOT_METERED" not in caps.group(0) if caps else "Metered hint: true" in out
    return NetworkType.wifi

  def get_network_strength(self, network_type):
    rssi = self._wifi_rssi
    if network_type != NetworkType.wifi or rssi is None:
      return NetworkStrength.unknown
    # Android's Wi-Fi signal level steps (-77, -66, -55 dBm)
    if rssi >= -55:
      return NetworkStrength.great
    if rssi >= -66:
      return NetworkStrength.good
    if rssi >= -77:
      return NetworkStrength.moderate
    return NetworkStrength.poor

  def get_network_metered(self, network_type) -> bool:
    if network_type == NetworkType.wifi:
      return self._wifi_metered
    return super().get_network_metered(network_type)
