#!/usr/bin/env python3
import signal
import time
import numpy as np

import cereal.messaging as messaging
from msgq.visionipc import VisionIpcClient, VisionStreamType
from openpilot.common.transformations.camera import _ar_ox_fisheye
from openpilot.common.transformations.model import dmonitoringmodel_intrinsics
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.driver_msg import fill_driver_msg, parse_driver_output

from openpilot.selfdrive.modeld.runners.driver_model import DriverModel


class StopRequested:
  def __init__(self):
    self.stopped = False
  def __call__(self, signum, frame):
    self.stopped = True

def connect_clients(clients, stop):
  for client in clients:
    while not stop.stopped and not client.connect(False):
      time.sleep(.1)
  return not stop.stopped


def main():
  stop = StopRequested()
  signal.signal(signal.SIGTERM, stop)
  signal.signal(signal.SIGINT, stop)
  model = DriverModel()
  model.warmup()
  config_realtime_process(7, 5)
  client = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_DRIVER, True)
  sm = messaging.SubMaster(['liveCalibration'])
  pm = messaging.PubMaster(['driverStateV2'])
  calib = np.zeros(3, dtype=np.float32)
  # Official 1440x960 luma model for the 1928x1208 AR0231/OS04C10
  # camera. Its intrinsics make the same centered/bottom crop as upstream.
  model_intrinsics = dmonitoringmodel_intrinsics
  transform = (_ar_ox_fisheye.intrinsics @ np.linalg.inv(model_intrinsics)).astype(np.float32)
  while not stop.stopped:
    if not connect_clients([client], stop):
      break
    cloudlog.warning('latest driver model connected to comma 3 camera')
    while not stop.stopped and client.is_connected():
      frame = client.recv()
      if frame is None or stop.stopped:
        continue
      model.validate_camera(client)
      sm.update(0)
      if sm.updated['liveCalibration']:
        calib[:] = sm['liveCalibration'].rpyCalib
        if not np.isfinite(calib).all():
          raise ValueError('Invalid driver calibration rotation')
      start = time.perf_counter()
      raw = model.run(frame.data, calib, transform)
      gpu_time = time.perf_counter() - start
      values = parse_driver_output(raw, model.output_slices)
      msg = messaging.new_message('driverStateV2', valid=True)
      fill_driver_msg(msg, values, raw, client.frame_id, time.perf_counter() - start, gpu_time)
      pm.send('driverStateV2', msg)


if __name__ == '__main__':
  main()
