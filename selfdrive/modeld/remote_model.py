"""Driving model inference on a jetlink server (a Mac, Jetson or PC) over TCP.

The warp, the image filter, the parser and everything after them stay on the device. The device's own model keeps
running next to the remote one, so its temporal state is always current and it takes over within the frame when an
answer is missing.
"""
import json
import math
import re
import socket
import subprocess
import threading
import time
from collections import deque

import numpy as np

from jetlink.client import EngineMissing, JetlinkClient
from jetlink.protocol import NotFinite
from jetlink.transport.priority import background_thread
from jetlink.transport.tcp import DEFAULT_PORT, TcpTransport
from openpilot.common.swaglog import cloudlog

FRAME_DEADLINE = 0.046  # from the start of the frame; a later answer is not waited for
SEND_TIMEOUT = 0.02
SETTLING_FRAMES = 3  # the first frames after a history reset are slow on some servers
PROVING_FRAMES = 20  # answered in time in a row, while nothing is in control, before the remote model drives
PROVING_LIMIT = 200
HOLDS_IN_A_ROW = 5
HOLD_WINDOW = 10.0
HOLDS_IN_WINDOW = 20
RETRY_DELAY = 5.0
RETRY_DELAY_MAX = 60.0
STABLE_SECONDS = 60.0
CONNECT_TIMEOUT = 3.0
# loading a model can take minutes without a word from the server, so the kernel tells when it is gone
KEEPALIVE = {socket.TCP_KEEPIDLE: 3, socket.TCP_KEEPINTVL: 1, socket.TCP_KEEPCNT: 4}
LOCAL_ONLY_OUTPUTS = {'hidden_state', 'pad'}
AUTO_ADDRESS = 'auto'
PHONE_ADDRESS = ('127.0.0.1', 5598)  # system/npilot/{iphone,android}_link.cc, while a phone is on a USB cable
WIRED_INTERFACE = re.compile(r'(eth|usb)\d+')
WIRED_RULE_PRIORITY = '9000'  # ahead of Android's own rules


class UnsupportedModel(Exception):
  pass


class PhoneTransport(TcpTransport):
  def link_info(self) -> dict:
    return {'kind': 'cable'}


def parse_address(address: str) -> tuple[str, int] | None:
  host, _, port = address.strip().partition(':')
  if not host or (port and not port.isdigit()):
    return None
  return host, int(port) if port else DEFAULT_PORT


def wired_route() -> dict | None:
  # Android keeps each network's default route in a table of its own
  routes = json.loads(subprocess.check_output(['ip', '-4', '-j', 'route', 'show', 'default', 'table', 'all'], timeout=2) or '[]')
  return next((r for r in routes if 'gateway' in r and WIRED_INTERFACE.fullmatch(r.get('dev', ''))), None)


def prefer_wired(route: dict) -> None:
  # Android sends everything through the network with internet access, so the wired peer needs a rule of its own
  if 'table' not in route:
    return
  rule = ['to', route['gateway'], 'lookup', route['table']]
  current = subprocess.check_output(['ip', '-4', 'rule', 'show', 'priority', WIRED_RULE_PRIORITY], text=True, timeout=2).splitlines()
  if len(current) == 1 and current[0].split()[-4:] == rule:
    return
  commands = [['del', 'priority', WIRED_RULE_PRIORITY]] * len(current) + [['add', *rule, 'priority', WIRED_RULE_PRIORITY]]
  for command in commands:
    subprocess.run(['sudo', '-n', 'ip', '-4', 'rule', *command], stdin=subprocess.DEVNULL, capture_output=True, timeout=2)


def check_spec(spec, input_shapes: dict, output_slices: dict) -> None:
  if tuple(spec.warped_shape) != tuple(input_shapes['new_img'][0]):
    raise UnsupportedModel(f'the remote model takes images shaped {spec.warped_shape}')
  if spec.extra_input_names:
    raise UnsupportedModel(f'the remote model takes inputs this device does not have: {spec.extra_input_names}')
  for name, shape in spec.packed_shapes.items():
    if math.prod(shape) != math.prod(input_shapes[name][0]):
      raise UnsupportedModel(f'the remote model takes {name} shaped {shape}')
  for name in output_slices.keys() - LOCAL_ONLY_OUTPUTS:
    if name not in spec.output_slices:
      raise UnsupportedModel(f'the remote model has no {name} output')
    size = len(range(*spec.output_slices[name].indices(spec.output_nelem)))
    if size != output_slices[name].stop - output_slices[name].start:
      raise UnsupportedModel(f'the remote model has {size} {name} outputs')


class RemoteModel:
  def __init__(self, address: str, input_shapes: dict, output_slices: dict, report=None):
    self.host, self.port = parse_address(address) or (None, None)
    self.input_shapes, self.output_slices = input_shapes, output_slices
    self.report = report or (lambda status, device: None)
    self.active = False
    self.history_valid = False
    # set by the link thread while it is None, taken away by the frame thread only
    self.link: tuple | None = None
    self.retry_at = 0.0
    self.failures = 0
    self.active_since = 0.0
    self.status = ''
    self.device = ''  # what the server calls its processor
    self.sent: tuple | None = None
    self.frame_id = 0
    self.reset_counters()
    self.wake = threading.Event()
    if self.host is None:
      cloudlog.error(f"remote model: invalid address {address!r}")
      self.report('invalid address', '')
      return
    threading.Thread(target=self.link_loop, daemon=True).start()

  def reset_counters(self) -> None:
    self.frames = self.in_time = self.holds_in_a_row = 0
    self.holds: deque[float] = deque()

  # link thread

  def link_loop(self) -> None:
    background_thread()
    reported = None
    while True:
      if self.link is None and time.monotonic() >= self.retry_at:
        try:
          self.link = self.connect()
        except Exception as e:
          self.status = 'no model on the server' if isinstance(e, EngineMissing) else \
                        'unsupported model' if isinstance(e, UnsupportedModel) else 'not connected'
          self.retry_at = time.monotonic() + RETRY_DELAY
          cloudlog.warning(f"remote model: {self.host}:{self.port}: {e}")
      status = ('running' if self.active else 'ready') if self.link is not None else self.status
      if status != reported:
        self.report(status, self.device)
        reported = status
      self.wake.wait(1.0)
      self.wake.clear()

  def connect(self) -> tuple:
    if self.host.lower() == AUTO_ADDRESS:
      try:
        return self.open(*PHONE_ADDRESS, transport=PhoneTransport)
      except EngineMissing:
        raise
      except OSError:
        pass
    host, wired = self.host, wired_route()
    if host.lower() == AUTO_ADDRESS:
      if wired is None:
        raise ConnectionError('no wired network with a gateway')
      host = wired['gateway']
    if wired is not None and host == wired['gateway']:
      prefer_wired(wired)
    return self.open(host, self.port)

  def open(self, host: str, port: int, transport=TcpTransport) -> tuple:
    client = JetlinkClient(transport.connect(host, port, timeout=CONNECT_TIMEOUT), name='modeld')
    try:
      for option, value in KEEPALIVE.items():
        client.t.sock.setsockopt(socket.IPPROTO_TCP, option, value)
      hello = client.hello()
      self.device = str(hello.get('device') or '')
      # the server's choice of model, or without one the model it has loaded
      pick = hello.get('pick') or {}
      sha256, nbytes = (pick['sha256'], pick.get('nbytes') or 0) if pick.get('sha256') else (hello.get('loaded'), 0)
      if not sha256:
        raise EngineMissing('no model is selected or loaded on the server')
      spec = client.ensure_engine(sha256, nbytes)
      check_spec(spec, self.input_shapes, self.output_slices)
    except BaseException:
      client.close()
      raise
    cloudlog.event("remoteModelConnected", host=host, device=hello.get('device'), sha256=sha256, checkpoint=spec.checkpoint)
    return client, spec, np.zeros(spec.packed_nelem, dtype=np.float32)

  # frame thread

  def reset(self) -> None:
    """Start the history over; the remote model proves itself again before it drives."""
    if self.active:
      cloudlog.event("remoteModelReset", frame_id=self.frame_id)
      self.active = False
      self.wake.set()
    self.history_valid = False
    self.reset_counters()

  def wants_frame(self, in_control: bool) -> bool:
    if self.link is None:
      return False
    if self.active or not in_control:
      return True
    # connected but not proven when control started: idle until it ends
    self.reset()
    return False

  def send(self, image: np.ndarray, inputs: dict, started: float) -> None:
    client, spec, packed = self.link
    for name, (section, _) in spec.packed_layout.items():
      packed[section] = inputs[name].reshape(-1)
    self.frame_id += 1
    self.sent = None
    try:
      client.drain()
      seq = client.infer_begin(image, packed, self.frame_id, reset=not self.history_valid, deadline=SEND_TIMEOUT)
    except Exception as e:
      self.drop(f'send failed: {e!r}')
      return
    self.history_valid = True
    self.sent = (seq, started)

  def receive(self) -> tuple[np.ndarray, dict] | None:
    """The output to drive on and its slices, or None when the device's own output is to be used."""
    if self.sent is None:
      return None
    seq, started = self.sent
    self.sent = None
    client, spec, _ = self.link
    try:
      output = client.infer_end(seq, hold=max(0.0, FRAME_DEADLINE - (time.perf_counter() - started)))
      # a late answer read since then is not checked yet either
      newest = client.last_output if output is None else output
      if newest is not None and not np.isfinite(newest).all():
        raise NotFinite('non-finite output')
    except Exception as e:
      self.drop(repr(e))
      return None

    self.frames += 1
    if output is None:
      if not self.note_hold():
        return None
      output = client.last_output
    else:
      self.in_time += 1
      self.holds_in_a_row = 0
    if self.active:
      return output, spec.output_slices
    if self.in_time >= PROVING_FRAMES:
      self.active = True
      self.active_since = time.monotonic()
      self.wake.set()
      cloudlog.event("remoteModelActive", frame_id=self.frame_id)
    elif self.frames >= PROVING_LIMIT:
      self.drop(f'not {PROVING_FRAMES} answers in time in a row within {PROVING_LIMIT} frames')
    return None

  def note_hold(self) -> bool:
    """Count a late answer; whether the previous output may stand in for it."""
    if not self.active:
      if self.frames > SETTLING_FRAMES:
        self.in_time = 0
      return False
    now = time.monotonic()
    self.holds_in_a_row += 1
    self.holds.append(now)
    while now - self.holds[0] > HOLD_WINDOW:
      self.holds.popleft()
    if self.holds_in_a_row >= HOLDS_IN_A_ROW or len(self.holds) > HOLDS_IN_WINDOW:
      self.drop(f'{self.holds_in_a_row} late answers in a row, {len(self.holds)} in {HOLD_WINDOW:.0f} s')
      return False
    return True

  def drop(self, reason: str) -> None:
    client = self.link[0]
    was_active, now = self.active, time.monotonic()
    stable = was_active and now - self.active_since > STABLE_SECONDS
    self.failures = 1 if stable else self.failures + 1
    self.retry_at = now + min(RETRY_DELAY * 2 ** (self.failures - 1), RETRY_DELAY_MAX)
    self.active = self.history_valid = False
    self.sent = None
    self.reset_counters()
    self.status = 'reconnecting'
    client.close()
    self.link = None
    self.wake.set()
    cloudlog.event("remoteModelDropped", error=was_active, reason=reason, frame_id=self.frame_id)
