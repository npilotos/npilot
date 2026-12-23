#!/usr/bin/env python3
"""Address for an inference device on a direct Ethernet or USB cable.

A Mac, an iPhone or a Jetson hands out no address by default, and neither does Android. When nothing gives this device
an address on the cable, it takes 192.168.60.1 and gives 192.168.60.2 to the other end over DHCP. The default route in a
table of its own is what selfdrive/modeld/remote_model.py looks for with the address "auto".

Over USB a Jetson does give an address, which Android takes. When no gateway comes with it, the other end is looked for.

The manager runs main() as the npilot user; the work needs root, so it runs in a child that ends with its stdin.
"""
import json
import os
import re
import select
import socket
import struct
import subprocess
import sys
import time

NET = '/sys/class/net'
WIRED_INTERFACE = re.compile(r'(eth|usb)\d+')
OWN, PEER = '192.168.60.1', '192.168.60.2'
PREFIX, MASK = 24, '255.255.255.0'
TABLE = '2012'
GRACE = 10.0  # for a DHCP server on the other end, e.g. a router or internet sharing, to answer first
LEASE_TIME = 3600
GATEWAY_WAIT = 2.0  # Android sets the address first, the gateway that came with it later
SEARCH_INTERVAL = 5.0
DISCARD_PORT = 9

DISCOVER, OFFER, REQUEST, ACK, NAK = 1, 2, 3, 5, 6
MAGIC = b'\x63\x82\x53\x63'
SO_BINDTODEVICE = 25


def ip(*args) -> bool:
  return subprocess.run(['ip', '-4', *args], stdin=subprocess.DEVNULL, capture_output=True, timeout=5).returncode == 0


def read(path: str) -> str:
  try:
    with open(path) as f:
      return f.read().strip()
  except OSError:  # carrier cannot be read while the interface is down
    return ''


def wired_interface() -> str | None:
  names = [n for n in sorted(os.listdir(NET)) if WIRED_INTERFACE.fullmatch(n)]
  return next((n for n in names if read(f'{NET}/{n}/carrier') == '1'), None)


def has_gateway(name: str) -> bool:
  output = subprocess.check_output(['ip', '-4', '-j', 'route', 'show', 'default', 'table', 'all'], timeout=5)
  return any(r.get('dev') == name and 'gateway' in r and r.get('table') != TABLE for r in json.loads(output or '[]'))


def find_peer(name: str, own: str) -> str | None:
  """Who else is on the cable: sending to an address has the kernel ask for its MAC, and only a device answers that."""
  network = own.rpartition('.')[0]
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.setblocking(False)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    sock.setsockopt(socket.SOL_SOCKET, SO_BINDTODEVICE, name.encode() + b'\0')
    for host in range(1, 255):
      if (address := f'{network}.{host}') != own:
        try:
          sock.sendto(b'', (address, DISCARD_PORT))
        except OSError:
          pass
  time.sleep(0.3)
  neighbors = json.loads(subprocess.check_output(['ip', '-4', '-j', 'neigh', 'show', 'dev', name], timeout=5) or '[]')
  found = [n['dst'] for n in neighbors if 'lladdr' in n and n['dst'].startswith(network + '.')]
  return min(found, key=socket.inet_aton, default=None)


def addresses(name: str) -> list[str]:
  links = json.loads(subprocess.check_output(['ip', '-4', '-j', 'addr', 'show', 'dev', name], timeout=5) or '[]')
  return [a['local'] for link in links for a in link.get('addr_info', []) if 'local' in a]


def reply(packet: bytes, own_mac: str, client: bytes | None) -> tuple[bytes | None, bytes | None]:
  """The answer to a DHCP packet, if any, and the MAC the address belongs to."""
  if len(packet) < 241 or packet[0] != 1 or packet[236:240] != MAGIC:
    return None, client
  mac = packet[28:34]
  if mac.hex(':') == own_mac or client not in (None, mac):
    return None, client

  options, i = {}, 240
  while i + 1 < len(packet) and packet[i] != 255:
    if packet[i] == 0:
      i += 1
      continue
    options[packet[i]] = packet[i + 2:i + 2 + packet[i + 1]]
    i += 2 + packet[i + 1]

  own, peer = socket.inet_aton(OWN), socket.inet_aton(PEER)
  kind = options.get(53, b'\0')[:1]
  if kind == bytes([DISCOVER]):
    answer = OFFER
  elif kind == bytes([REQUEST]) and options.get(54, own) == own:
    wanted = options.get(50) or packet[12:16]
    answer = ACK if wanted == peer else NAK
  else:
    return None, client

  given = b'\0' * 4 if answer == NAK else peer
  out = struct.pack('!BBBB4sHH4s4s4s4s', 2, 1, 6, 0, packet[4:8], 0, 0x8000, b'\0' * 4, given, own, b'\0' * 4)
  out += packet[28:44] + b'\0' * 192 + MAGIC + bytes([53, 1, answer, 54, 4]) + own
  if answer != NAK:
    out += bytes([51, 4]) + struct.pack('!I', LEASE_TIME) + bytes([1, 4]) + socket.inet_aton(MASK)
  return (out + b'\xff').ljust(300, b'\0'), mac  # the smallest BOOTP packet


def open_server(name: str) -> socket.socket:
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.setsockopt(socket.SOL_SOCKET, SO_BINDTODEVICE, name.encode() + b'\0')
    sock.bind(('', 67))
  except OSError:
    sock.close()
    raise
  return sock


def claim(name: str) -> None:
  ip('addr', 'replace', f'{OWN}/{PREFIX}', 'dev', name)
  route(name, OWN, PEER)


def route(name: str, own: str, peer: str) -> None:
  ip('route', 'replace', f"{own.rpartition('.')[0]}.0/{PREFIX}", 'dev', name, 'src', own, 'table', TABLE)
  ip('route', 'replace', 'default', 'via', peer, 'dev', name, 'src', own, 'table', TABLE)


def release(name: str) -> None:
  ip('addr', 'del', f'{OWN}/{PREFIX}', 'dev', name)
  ip('route', 'flush', 'table', TABLE)


def serve() -> None:
  name: str | None = None
  index = ''  # another one when the same name comes back
  since = 0.0
  own_mac = ''
  server: socket.socket | None = None
  client: bytes | None = None
  known: tuple[str, bytes] | None = None  # the MACs of both ends where this one last gave an address
  returning = False  # on that link again: no need to wait, but only the same device is answered
  given: str | None = None  # the address from the other end
  routed = False  # by this process, for want of a gateway
  search_at = 0.0

  def stop() -> None:
    nonlocal server, client, given, routed, returning
    if server is not None:
      server.close()
    if server is not None or routed:
      release(name)
    server = client = given = None
    routed = returning = False

  try:
    while True:
      try:
        found = wired_interface()
        found_index = read(f'{NET}/{found}/ifindex') if found else ''
        if (found, found_index) != (name, index):
          if client is not None:
            known = (own_mac, client)
          stop()
          name, index, since = found, found_index, time.monotonic()
          own_mac = read(f'{NET}/{name}/address') if name else ''
          if known is not None and known[0] == own_mac:
            returning, client = True, known[1]
        if name is not None:
          current = addresses(name)
          if (other := next((a for a in current if a != OWN), None)) is not None:
            since = time.monotonic()
            if other != given:
              stop()
              given, search_at = other, since + GATEWAY_WAIT
            elif has_gateway(name):
              if routed:
                release(name)
                routed = False
            elif not routed and since >= search_at:
              search_at = since + SEARCH_INTERVAL
              if (peer := find_peer(name, other)) is not None:
                route(name, other, peer)
                routed = True
          elif given is not None:
            stop()
            since = time.monotonic()
          elif server is not None or returning or time.monotonic() - since >= GRACE:
            if returning and time.monotonic() - since >= GRACE:
              returning, client = False, None
            if server is None:
              server = open_server(name)
              claim(name)
            elif OWN not in current:
              claim(name)
      except (OSError, ValueError, subprocess.SubprocessError) as e:
        print(f'wired link: {e!r}', file=sys.stderr, flush=True)

      end = time.monotonic() + 1.0
      while (left := end - time.monotonic()) > 0:
        ready, _, _ = select.select([sys.stdin] + ([server] if server is not None else []), [], [], left)
        if sys.stdin in ready and not os.read(sys.stdin.fileno(), 64):
          return
        if server is not None and server in ready:
          try:
            answer, client = reply(server.recv(2048), own_mac, client)
            if answer is not None:
              returning = False
              server.sendto(answer, ('255.255.255.255', 68))
          except OSError:
            break
  finally:
    stop()


def main() -> None:
  from openpilot.common.swaglog import cloudlog
  while True:
    try:
      child = subprocess.Popen(['sudo', '-n', sys.executable, os.path.abspath(__file__)], stdin=subprocess.PIPE)
      cloudlog.warning(f"wired link ended: {child.wait()}")
    except OSError as e:
      cloudlog.warning(f"wired link: {e!r}")
    time.sleep(5)


if __name__ == '__main__':
  serve()
