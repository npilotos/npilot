#!/usr/bin/env python3
"""nPilotOS gpsd: S20 GNSS fixes from the Android GNSS bridge as gpsLocation.

The ROM's NPilotGnss app (LocationManager GPS_PROVIDER) streams each fix over the
abstract socket @npilot-gnss and keeps GPS on only while this process is
connected. Protocol: device/phh/treble/npilotos/gnss/src/com/npilot/gnss/GnssApp.java.

The fix is published as gpsLocation, the internal-GNSS service that openpilot
reads on a device without a u-blox (common/gps.py), and also as
gpsLocationExternal, which forks read for navigation and the onroad HUD.
"""
import math
import socket
import struct
import time

import cereal.messaging as messaging
from cereal import log
from openpilot.common.swaglog import cloudlog

SOCKET = b'\0npilot-gnss'
MAGIC, VERSION = 0x6e70676e, 1
HEADER = struct.Struct('<II')
FIX = struct.Struct('<qq3d6fii')
FLAG_ALTITUDE, FLAG_SPEED, FLAG_BEARING = 1, 2, 4
FLAG_VERTICAL_ACCURACY, FLAG_SPEED_ACCURACY, FLAG_BEARING_ACCURACY = 8, 16, 32
SOURCE = log.GpsLocationData.SensorSource.android
SERVICES = ('gpsLocation', 'gpsLocationExternal')


def connect() -> socket.socket:
  while True:
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
      sock.connect(SOCKET)
      return sock
    except OSError:
      sock.close()
      time.sleep(0.5)


def recv_exact(sock: socket.socket, n: int) -> bytes:
  data = b''
  while len(data) < n:
    chunk = sock.recv(n - len(data))
    if not chunk:
      raise ConnectionError('GNSS bridge closed')
    data += chunk
  return data


def fill(gps, fix: tuple) -> None:
  _, unix_ms, lat, lon, alt, speed, bearing, h_acc, v_acc, speed_acc, bearing_acc, flags, satellites = fix
  gps.latitude, gps.longitude = lat, lon
  gps.altitude = alt if flags & FLAG_ALTITUDE else 0.
  gps.speed = speed if flags & FLAG_SPEED else 0.
  gps.bearingDeg = bearing if flags & FLAG_BEARING else 0.
  gps.horizontalAccuracy = h_acc
  gps.unixTimestampMillis = unix_ms
  gps.source = SOURCE
  # Android reports ground speed and bearing only: no vertical velocity
  b = math.radians(gps.bearingDeg)
  gps.vNED = [gps.speed * math.cos(b), gps.speed * math.sin(b), 0.]
  # unknown accuracies as qcomgpsd marks them (vertical 500 m, bearing 180 deg)
  gps.verticalAccuracy = v_acc if flags & FLAG_VERTICAL_ACCURACY else 500.
  gps.speedAccuracy = speed_acc if flags & FLAG_SPEED_ACCURACY else 0.
  gps.bearingAccuracyDeg = bearing_acc if flags & FLAG_BEARING_ACCURACY else 180.
  # Android's GPS provider reports fixes only
  gps.hasFix = True
  if satellites >= 0:
    gps.satelliteCount = min(satellites, 127)


def main() -> None:
  pm = messaging.PubMaster(list(SERVICES))
  while True:
    sock = connect()
    try:
      magic, version = HEADER.unpack(recv_exact(sock, HEADER.size))
      assert magic == MAGIC and version == VERSION, f'bad GNSS bridge header {magic:#x} v{version}'
      cloudlog.warning('npilot gpsd: connected')
      while True:
        fix = FIX.unpack(recv_exact(sock, FIX.size))
        for service in SERVICES:
          msg = messaging.new_message(service, valid=True)
          fill(getattr(msg, service), fix)
          pm.send(service, msg)
    except (ConnectionError, OSError, AssertionError) as e:
      cloudlog.exception(f'npilot gpsd: {e}')
    finally:
      sock.close()


if __name__ == '__main__':
  main()
