#!/usr/bin/env python3
"""nPilotOS camerad: road and wide road camera frames from the Android camera bridges into VisionIPC.

The ROM's npilot-camera daemons (bionic, NDK Camera2) own the S20 rear cameras:
the main camera on @npilot-camera and the ultra-wide on @npilot-camera-wide.
This process connects to their abstract sockets; each bridge answers with the
camera's own buffers (dmabuf fds, NV12 with the gralloc stride and chroma
offset), which become the VisionIPC buffers, so no frame is copied. Each main
frame is published on VisionIPC "camerad" VISION_STREAM_ROAD and as
roadCameraState. A published buffer goes back to its bridge (one byte, its
index), and from there to the camera, only after BRIDGE_KEEP newer ones, so
VisionIPC readers keep it about as long as camerad's round robin would. A bridge
that reconnects brings a new buffer set: the VisionIPC server is then created
again, and its clients reconnect to it.
Protocol: device/phh/treble/npilotos/camera/npilot_camera.cpp.

The two sensors are not synchronized in hardware, and modeld pairs road and
wide frames by timestamp. Each main frame is therefore published together with
the ultra-wide frame nearest in time (within half a frame period; the main
frame waits up to PAIR_WAIT_S for it, and is published by PAIR_DEADLINE_NS after its start of exposure
whatever came) on VISION_STREAM_WIDE_ROAD
(wideRoadCameraState), both under the main frame's id and timestamps. An
ultra-wide frame is reused until the next one arrives. Without a ROM wide bridge only the road stream
exists and modeld uses the road frame for its wide input. If the wide bridge
stops after the streams were created, the main frame fills the wide stream
until it is back.
"""
import collections
import contextlib
import fcntl
import json
import os
import selectors
import socket
import struct
import time

import cereal.messaging as messaging
from msgq.visionipc import VisionIpcServer, VisionStreamType
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import NPILOT_CAMERA_PATH, NPILOT_ROAD_FOCAL_SCALE

SOCKET = b'\0npilot-camera'
WIDE_SOCKET = b'\0npilot-camera-wide'
MAGIC, VERSION = 0x6e70636d, 4
HEADER = struct.Struct('<IIIIIIIIIfI')      # magic version width height stride uv_offset size num_buffers max_held focal fps
FRAME = struct.Struct('<IIQQqii')          # buffer frame_id timestamp_sof timestamp_eof exposure_ns sensitivity night (0-1000)
MAX_BUFFERS = 64               # the most buffer fds a bridge sends
BRIDGE_KEEP = 32               # published buffers kept from the camera; a bridge lends max_held at most
FILL_BUFFERS = 4               # extra wide stream buffers for the main frame when the ultra-wide is missing
DMA_BUF_IOCTL_SYNC = 0x40086200  # _IOW('b', 0, struct dma_buf_sync)
DMA_BUF_SYNC_READ, DMA_BUF_SYNC_START, DMA_BUF_SYNC_END = 1, 0, 4
WIDE_MAX_AGE_NS = 100_000_000  # an older ultra-wide frame is treated as missing
PAIR_WINDOW_NS = 25_000_000    # half a frame period: no other ultra-wide frame is nearer
PAIR_WAIT_S = 0.04             # longest wait for the main frame's ultra-wide frame
# A main frame that arrived late must not wait into the next one: published together, modeld drops one
# (cameraOdometry invalid -> locationdTemporaryError; seen 2026-10-27, a frame waiting for a late ultra-wide
# frame went out with the next one). The pairing ultra-wide frame comes by about 69 ms after the main sof
# (sof up to +25 ms, delivered 32-44 ms after its own sof); the next main frame about 97 ms.
PAIR_DEADLINE_NS = 75_000_000
WIDE_RETRY_S = 1.0
STALL_GAP_NS = 75_000_000      # a road publish gap this long (1.5 frames) logs the recent frame trace
CLOCK_LOG_NS = 60_000_000_000  # how often the frame clock (BOOTTIME) to log clock (MONOTONIC) offset is logged


class Bridge:
  """One connected camera bridge: its socket, its camera buffers and the published buffers it gets back later."""
  def __init__(self, sock: socket.socket):
    self.sock = sock
    self.fds: list[int] = []
    # the bridge opens the camera first: the header comes with the camera's buffers
    header, self.fds, flags, _ = socket.recv_fds(sock, HEADER.size, MAX_BUFFERS)
    try:
      self._check_header(header, flags)
    except BaseException:
      self.close()
      raise

  def _check_header(self, header: bytes, flags: int) -> None:
    assert not flags & socket.MSG_CTRUNC, 'too many camera buffers'
    if len(header) < HEADER.size:
      header += self._recv(HEADER.size - len(header))
    (magic, version, width, height, self.stride, self.uv_offset, self.size, num_buffers, max_held,
     focal_length, fps) = HEADER.unpack(header)
    assert magic == MAGIC and version == VERSION, f'bad camera bridge header {magic:#x} v{version}'
    assert len(self.fds) == num_buffers > max_held, f'{len(self.fds)} camera buffers for {num_buffers}'
    # a published frame waiting for its pair and the held ultra-wide frame come on top of BRIDGE_KEEP
    assert BRIDGE_KEEP + 2 <= max_held, f'bridge lends {max_held} buffers'
    assert self.stride >= width and self.uv_offset >= self.stride * height, 'unexpected frame layout'
    self.width, self.height, self.focal_length, self.fps = width, height, focal_length, fps
    self.published: collections.deque[int] = collections.deque()

  @property
  def layout(self) -> tuple:
    return self.width, self.height, self.size, self.stride, self.uv_offset

  def dup_fds(self) -> list[int]:
    """Copies of the buffer fds for a VisionIPC server, which takes them over."""
    return [os.dup(fd) for fd in self.fds]

  def _recv(self, size: int) -> bytes:
    data = b''
    while len(data) < size:
      chunk = self.sock.recv(size - len(data))
      if not chunk:
        raise ConnectionError('camera bridge closed')
      data += chunk
    return data

  def recv_frame(self) -> tuple:
    return FRAME.unpack(self._recv(FRAME.size))

  def retire(self, buf: int) -> None:
    """buf is done here (published or superseded); it goes back to the camera after BRIDGE_KEEP newer ones."""
    self.published.append(buf)
    while len(self.published) > BRIDGE_KEEP:
      self.sock.sendall(bytes((self.published.popleft(),)))

  def close(self) -> None:
    self.sock.close()
    for fd in self.fds:
      os.close(fd)
    self.fds = []


def connect(path: bytes, wait: bool) -> Bridge | None:
  while True:
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
      sock.connect(path)
      return Bridge(sock)
    except (OSError, struct.error, AssertionError) as e:
      sock.close()
      if not wait:
        cloudlog.warning(f'npilot camerad: {path[1:].decode()} unavailable: {e}')
        return None
      time.sleep(0.5)


def write_focal_length(focal_length: float) -> None:
  # common/transformations/camera.py and the UI read this at start; keep it current. The wide
  # camera is not written: its intrinsics there are matched to the comma wide camera, not its Camera2 values.
  try:
    with open(NPILOT_CAMERA_PATH) as f:
      if abs(float(json.load(f)['road_focal_length']) - focal_length) < 0.01:
        return
  except (OSError, ValueError, KeyError, TypeError):
    pass
  tmp = NPILOT_CAMERA_PATH + '.tmp'
  with open(tmp, 'w') as f:
    json.dump({'road_focal_length': focal_length}, f)
  os.replace(tmp, NPILOT_CAMERA_PATH)


def camera_state(service: str, frame_id: int, sof: int, eof: int, exposure_ns: int, sensitivity: int, night: int):
  msg = messaging.new_message(service, valid=True)
  state = getattr(msg, service)
  state.frameId = frame_id
  state.timestampSof = sof
  state.timestampEof = eof
  # the camera's auto exposure (0 from a bridge that does not report it): exposure time in microseconds as
  # integLines and the sensitivity as gain (ISO / 100), and how dark the scene is (the bridge's night, 0 day to
  # 1000 night: it sets the camera's exposure compensation by it, modeld its brightness curve) as
  # measuredGreyFraction 0..1. Not exposureValPercent: the UI sets the screen brightness from that one.
  state.integLines = int(exposure_ns // 1000)
  state.gain = sensitivity / 100.0
  state.measuredGreyFraction = night / 1000.0
  return msg


@contextlib.contextmanager
def dmabuf_read(fd: int):
  """CPU reads of a camera buffer: the camera writes it without the CPU cache."""
  fcntl.ioctl(fd, DMA_BUF_IOCTL_SYNC, struct.pack('<Q', DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ))
  try:
    yield
  finally:
    fcntl.ioctl(fd, DMA_BUF_IOCTL_SYNC, struct.pack('<Q', DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ))


def create_server(road: Bridge, wide: Bridge | None, has_wide_stream: bool) -> VisionIpcServer:
  """A VisionIPC server on the bridges' camera buffers. The previous server must be gone first: this one
  takes its name and endpoints."""
  vipc = VisionIpcServer('camerad')
  width, height, size, stride, uv_offset = road.layout
  vipc.create_buffers_from_fds(VisionStreamType.VISION_STREAM_ROAD, road.dup_fds(), 0, width, height, size, stride, uv_offset)
  if has_wide_stream:
    # the wide bridge's buffers, then FILL_BUFFERS for the main frame while there is no ultra-wide frame
    vipc.create_buffers_from_fds(VisionStreamType.VISION_STREAM_WIDE_ROAD, wide.dup_fds() if wide else [], FILL_BUFFERS,
                                 width, height, size, stride, uv_offset)
  vipc.start_listener()
  return vipc


def usable_wide(wide: Bridge | None, road: Bridge) -> Bridge | None:
  # the main frame fills the wide stream when needed, and modeld warps both with one layout
  if wide is not None and wide.layout != road.layout:
    cloudlog.warning(f'npilot camerad: wide camera unusable: layout {wide.layout} differs from {road.layout}')
    wide.close()
    return None
  return wide


def main() -> None:
  set_core_affinity([6])  # like the comma camerad: core 6, no RT priority (controls run RT on 4-5)
  pm = messaging.PubMaster(['roadCameraState', 'wideRoadCameraState'])
  vipc = None
  last_night = {'road': 0, 'wide': 0}  # the bridges' night, 0 day .. 1000, across reconnects
  has_wide_stream = None  # decided with the first server and kept: modeld picks its inputs once

  while True:
    road = connect(SOCKET, wait=True)
    # the wide stream exists only if the ROM has the wide bridge when the first server is created
    wide = connect(WIDE_SOCKET, wait=False) if has_wide_stream is not False else None
    sel = selectors.DefaultSelector()
    held = None  # latest ultra-wide frame (buffer, timestamp_sof), returned when a newer one arrives
    wide_retry = time.monotonic() + WIDE_RETRY_S
    filled, fill_idx = False, 0
    # stall diagnosis: recent (event, frame id or buffer, ms since sof on CLOCK_BOOTTIME like the bridge)
    trace: collections.deque = collections.deque(maxlen=12)
    last_pub, last_clock_log = 0, 0
    try:
      write_focal_length(road.focal_length * NPILOT_ROAD_FOCAL_SCALE)
      if has_wide_stream is None:
        has_wide_stream = wide is not None
      wide = usable_wide(wide, road)
      vipc = None  # a reconnected bridge brings new buffers
      vipc = create_server(road, wide, has_wide_stream)
      fill_base = len(wide.fds) if wide else 0
      cloudlog.warning(f'npilot camerad: {road.width}x{road.height} @ {road.fps} Hz, stride {road.stride}, ' +
                       f'focal {road.focal_length:.1f} (used {road.focal_length * NPILOT_ROAD_FOCAL_SCALE:.1f}), ' +
                       f'{len(road.fds)} buffers, ' + ('with' if wide else 'no') + ' wide camera')
      sel.register(road.sock, selectors.EVENT_READ, 'road')
      if wide:
        sel.register(wide.sock, selectors.EVENT_READ, 'wide')

      def night_of(stream: str, exposure_ns: int, night: int) -> int:
        # only a frame with its exposure has a night (an older bridge leaves the field unset: any value), and a
        # frame before the first result of a camera session keeps the last one (no jump on a reconnect)
        if exposure_ns > 0:
          last_night[stream] = min(max(night, 0), 1000)
        return last_night[stream]

      def publish(frame) -> None:
        nonlocal filled, fill_idx, last_pub, last_clock_log
        buf, frame_id, sof, eof, exposure_ns, sensitivity, night = frame
        night = night_of('road', exposure_ns, night)
        now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        if now - last_clock_log > CLOCK_LOG_NS:
          # frame timestamps are BOOTTIME, logMonoTime is MONOTONIC: this offset lines them up for latency analysis
          cloudlog.warning(f'npilot camerad: boottime - monotonic {now - time.clock_gettime_ns(time.CLOCK_MONOTONIC)} ns')
          last_clock_log = now
        trace.append(('pub', frame_id, round((now - sof) / 1e6, 1)))
        if last_pub and now - last_pub > STALL_GAP_NS:
          cloudlog.warning(f'npilot camerad: road publish gap {(now - last_pub) / 1e6:.0f} ms, trace {list(trace)}')
        last_pub = now
        vipc.send_buffer(VisionStreamType.VISION_STREAM_ROAD, buf, frame_id, sof, eof)
        if has_wide_stream:
          wide_exposure = (exposure_ns, sensitivity, night)
          if held is not None and abs(sof - held[1]) < WIDE_MAX_AGE_NS:
            vipc.send_buffer(VisionStreamType.VISION_STREAM_WIDE_ROAD, held[0], frame_id, sof, eof)
            wide_exposure = (held[2], held[3], night_of('wide', held[2], held[4]))
            filled = False
          else:
            # keep modeld running on the main frame until an ultra-wide frame is available again
            if not filled:
              cloudlog.warning('npilot camerad: no ultra-wide frame, main frame on the wide stream')
              filled = True
            fill = fill_base + fill_idx
            fill_idx = (fill_idx + 1) % FILL_BUFFERS
            src = vipc.get_buffer(VisionStreamType.VISION_STREAM_ROAD, buf)
            with dmabuf_read(src.fd):
              vipc.get_buffer(VisionStreamType.VISION_STREAM_WIDE_ROAD, fill).data[:] = src.data
            vipc.send_buffer(VisionStreamType.VISION_STREAM_WIDE_ROAD, fill, frame_id, sof, eof)
          pm.send('wideRoadCameraState', camera_state('wideRoadCameraState', frame_id, sof, eof, *wide_exposure))
        road.retire(buf)
        pm.send('roadCameraState', camera_state('roadCameraState', frame_id, sof, eof, exposure_ns, sensitivity, night))

      def paired(sof: int) -> bool:
        # the held ultra-wide frame is the nearest one: the next is a frame period after it
        return held is not None and abs(sof - held[1]) <= PAIR_WINDOW_NS

      pending, pending_deadline = None, 0.  # main frame waiting for its ultra-wide frame
      while True:
        if has_wide_stream and wide is None and time.monotonic() > wide_retry:
          wide = usable_wide(connect(WIDE_SOCKET, wait=False), road)
          wide_retry = time.monotonic() + WIDE_RETRY_S
          if wide:
            # its buffers are new: the clients reconnect to a server with them
            vipc = None
            vipc = create_server(road, wide, has_wide_stream)
            fill_base = len(wide.fds)
            sel.register(wide.sock, selectors.EVENT_READ, 'wide')
            cloudlog.warning('npilot camerad: wide camera back')
        timeout = max(0., pending_deadline - time.monotonic()) if pending else WIDE_RETRY_S
        events = sel.select(timeout=timeout)
        if pending and not events:
          trace.append(('wait_timeout', pending[1], round((time.monotonic() - pending_deadline) * 1e3, 1)))
          publish(pending)  # no nearer ultra-wide frame in time: the held one or the main frame
          pending = None
        for key, _ in events:
          if key.data == 'wide':
            try:
              buf, _, sof, _, w_exposure_ns, w_sensitivity, w_night = wide.recv_frame()
              trace.append(('wide_recv', buf, round((time.clock_gettime_ns(time.CLOCK_BOOTTIME) - sof) / 1e6, 1)))
              if held is not None:
                wide.retire(held[0])
              held = (buf, sof, w_exposure_ns, w_sensitivity, w_night)
            except (ConnectionError, OSError) as e:
              cloudlog.exception(f'npilot camerad: wide camera lost: {e}')
              sel.unregister(wide.sock)
              wide.close()
              wide, held = None, None
            if pending and (wide is None or paired(pending[2])):
              publish(pending)
              pending = None
            continue

          buf, frame_id, sof, eof, exposure_ns, sensitivity, night = road.recv_frame()
          trace.append(('road_recv', frame_id, round((time.clock_gettime_ns(time.CLOCK_BOOTTIME) - sof) / 1e6, 1)))
          if pending:
            publish(pending)
          pending = (buf, frame_id, sof, eof, exposure_ns, sensitivity, night)
          if not has_wide_stream or wide is None or paired(sof):
            publish(pending)
            pending = None
          else:
            wait = min(PAIR_WAIT_S, (sof + PAIR_DEADLINE_NS - time.clock_gettime_ns(time.CLOCK_BOOTTIME)) / 1e9)
            if wait <= 0:
              publish(pending)  # already late: with the held ultra-wide frame (or the main frame) now
              pending = None
            else:
              pending_deadline = time.monotonic() + wait
    except (ConnectionError, OSError, AssertionError) as e:
      cloudlog.exception(f'npilot camerad: {e}')
    finally:
      sel.close()
      road.close()
      if wide:
        wide.close()


if __name__ == '__main__':
  main()
