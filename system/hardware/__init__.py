import os
from typing import cast

from openpilot.system.hardware.base import HardwareBase
from openpilot.system.hardware.tici.hardware import Tici
from openpilot.system.hardware.pc.hardware import Pc

TICI = os.path.isfile('/TICI')
AGNOS = os.path.isfile('/AGNOS')
PC = not TICI
# nPilotOS (Galaxy S20 rootfs): runs as PC, but with the TICI core layout (0-3 little, 4-7 big)
NPILOT = os.path.isfile('/etc/npilot-rootfs-version')


if TICI:
  HARDWARE = cast(HardwareBase, Tici())
elif NPILOT:
  from openpilot.system.hardware.s20.hardware import S20
  HARDWARE = cast(HardwareBase, S20())
else:
  HARDWARE = cast(HardwareBase, Pc())
