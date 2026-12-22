"""nPilotOS 4/0 protocol. The ROM checks for this module before showing the update warning."""
import os
import struct

DUAL_SOCKET = b'\0npilot-camera-40'
ROM_MARKER = '/run/npilot-camera-40'
MAGIC, VERSION = 0x6e70636d, 4
HEADER = struct.Struct('<IIIIIIIIIfI')      # magic version width height stride uv_offset size num_buffers max_held focal fps
FRAME = struct.Struct('<IIQQqii')          # buffer frame_id timestamp_sof timestamp_eof exposure_ns sensitivity night (0-1000)
MAX_BUFFERS = 64               # the most buffer fds a bridge sends


def rom_supports_camera40() -> bool:
  return os.path.isfile(ROM_MARKER)
