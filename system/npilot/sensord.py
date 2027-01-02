#!/usr/bin/env python3
"""nPilotOS sensord: S20 IMU from the Android sensor bridge as accelerometer/gyroscope.

The ROM's npilot-sensors daemon (bionic, NDK ASensorManager) streams the
accelerometer and uncalibrated gyroscope at 104 Hz over the abstract socket
@npilot-sensors. Android's device frame and CLOCK_BOOTTIME timestamps are what
openpilot's sensor messages use (locationd maps v to the car frame).
Protocol: device/phh/treble/npilotos/sensors/npilot_sensors.cpp.
"""
import socket
import struct
import time

import cereal.messaging as messaging
from cereal import log
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog

SOCKET = b'\0npilot-sensors'
MAGIC, VERSION = 0x6e707365, 1
HEADER = struct.Struct('<II')
EVENT = struct.Struct('<iiq3f3f')  # type reserved timestamp v[3] bias[3]
TYPE_ACCELEROMETER, TYPE_GYROSCOPE_UNCALIBRATED = 1, 16
SOURCE = log.SensorEventData.SensorSource.android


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
      raise ConnectionError('sensor bridge closed')
    data += chunk
  return data


def main() -> None:
  config_realtime_process([1], 1)
  pm = messaging.PubMaster(['accelerometer', 'gyroscope'])
  while True:
    sock = connect()
    try:
      magic, version = HEADER.unpack(recv_exact(sock, HEADER.size))
      assert magic == MAGIC and version == VERSION, f'bad sensor bridge header {magic:#x} v{version}'
      cloudlog.warning('npilot sensord: connected')
      while True:
        typ, _, ts, x, y, z, *_bias = EVENT.unpack(recv_exact(sock, EVENT.size))
        if typ == TYPE_ACCELEROMETER:
          msg = messaging.new_message('accelerometer', valid=True)
          event = msg.accelerometer
          event.sensor, event.type = 1, 1  # SENSOR_ACCELEROMETER, SENSOR_TYPE_ACCELEROMETER
          event.init('acceleration').v = [x, y, z]
          service = 'accelerometer'
        elif typ == TYPE_GYROSCOPE_UNCALIBRATED:
          msg = messaging.new_message('gyroscope', valid=True)
          event = msg.gyroscope
          event.sensor, event.type = 5, 16  # SENSOR_GYRO_UNCALIBRATED, SENSOR_TYPE_GYROSCOPE_UNCALIBRATED
          event.init('gyroUncalibrated').v = [x, y, z]
          service = 'gyroscope'
        else:
          continue
        event.version, event.timestamp, event.source = 1, ts, SOURCE
        pm.send(service, msg)
    except (ConnectionError, OSError, AssertionError) as e:
      cloudlog.exception(f'npilot sensord: {e}')
    finally:
      sock.close()


if __name__ == '__main__':
  main()
