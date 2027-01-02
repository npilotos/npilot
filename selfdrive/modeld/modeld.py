#!/usr/bin/env python3
import os
import time
import numpy as np
import cereal.messaging as messaging
from cereal import car, log
from cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS, npilot_road_camera_shift
from openpilot.common.transformations.model import get_warp_matrix, get_road_shift
from openpilot.system.hardware import NPILOT
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, should_stop, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.runners.driving_model import DrivingModel
from openpilot.selfdrive.modeld.remote_model import RemoteModel
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan

from openpilot.selfdrive.controls.ntune import ntune_common_get, ntune_scc_get
PROCESS_NAME = "selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3
# Action curvature (lateral acceleration / v^2) fluctuates more at low speeds than in the previous model, independent of vehicle state.
# Replaying the same footage at 3-20 km/h gave 0.352 vs. 0.278 at 0.5-1.5 Hz. A ~1 Hz low-pass filter (time constant 0.16 s)
# gave 0.284 with unchanged lane recovery gain and 0.05 s extra delay. Blend linearly from full filtering at 5 m/s to none at 8 m/s.
ACTION_LAT_SMOOTH_SPEEDS = [5., 8.]
ACTION_LAT_SMOOTH_SECONDS = 0.16


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float) -> log.ModelDataV2.Action:
    if 'action' not in model_output:
      plan = model_output['plan'][0]
      desired_accel = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                          plan[:,Plan.ACCELERATION][:,0],
                                          ModelConstants.T_IDXS,
                                          action_t=long_action_t)
      desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                  plan[:,Plan.ORIENTATION_RATE][:,2],
                                                  ModelConstants.T_IDXS,
                                                  v_ego,
                                                  lat_action_t)
    else:
      # Use the model action at action_t directly. Index 0 is lateral acceleration (curvature * v^2) and index 1 is acceleration.
      desired_accel = model_output['action'][0,1]
      desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2
    stop = should_stop(v_ego, desired_accel)
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)

    if v_ego > MIN_LAT_CONTROL_SPEED:
      lat_smooth = LAT_SMOOTH_SECONDS
      if 'action' in model_output:
        lat_smooth += float(np.interp(v_ego, ACTION_LAT_SMOOTH_SPEEDS, [ACTION_LAT_SMOOTH_SECONDS, 0.]))
      desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth)
    else:
      desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                  desiredAcceleration=float(desired_accel),
                                  shouldStop=bool(stop))

class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof

def main(demo=False):
  cloudlog.warning("modeld init")

  config_realtime_process(7, 54)
  model = DrivingModel()
  model.warmup()
  params = Params()
  if remote_address := params.get("JetlinkAddress"):
    def report(status, device):
      params.put("JetlinkDevice", device)
      params.put("JetlinkStatus", status)
    model.remote = RemoteModel(remote_address, model.input_shapes, model.output_slices, report)
  # nothing can be in control in the onroad test: controlsd does not run
  onroad_test = params.get_bool("NpilotOnroadTest")

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({vipc_client_main.width} x {vipc_client_main.height})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "wideRoadCameraState", "liveCalibration", "driverMonitoringState", "carControl",
                  "controlsState", "liveDelay"])

  publish_state = PublishState()

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((model.transform_rows, 3), dtype=np.float32)
  model_transform_extra = np.zeros((model.transform_rows, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()

  # nPilotOS: where the S20 main camera sits, from nTune cameraOffset (cm left of the car's centre line, 0: no shift).
  # nTune reloads its file when it changes (SIGIO), so a new value reaches the next frame's warp
  camera_offset_applied = None
  road_height = 1.22

  while True:
    if not vipc_client_main.is_connected() or (use_extra_client and not vipc_client_extra.is_connected()):
      while not vipc_client_main.connect(False):
        time.sleep(.1)
      while use_extra_client and not vipc_client_extra.connect(False):
        time.sleep(.1)
      model.reset()
      publish_state = PublishState()
      DH = DesireHelper()
      prev_action = log.ModelDataV2.Action()
      last_vipc_frame_id = 0
      run_count = 0
      frame_dropped_filter.x = 0.
      meta_main, meta_extra = FrameMeta(), FrameMeta()
    buf_main = vipc_client_main.recv()
    if buf_main is not None:
      meta_main = FrameMeta(vipc_client_main)
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while buf_main is not None and meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                         extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["roadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    lat_delay = sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    calib_updated = sm.updated["liveCalibration"] and sm.seen['roadCameraState'] and sm.seen['deviceState']
    if calib_updated:
      device_from_calib_euler = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
      model_transform_main[:3] = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False)
      road_height = sm["liveCalibration"].height[0] if len(sm["liveCalibration"].height) else 1.22
      # without a wide stream the road frame is the wide input (nPilotOS without its wide bridge)
      model_transform_extra[:3] = get_warp_matrix(device_from_calib_euler, (dc.ecam if use_extra_client else dc.fcam).intrinsics, True)
      live_calib_seen = True
    camera_offset = float(ntune_common_get('cameraOffset')) if NPILOT else 0.
    if live_calib_seen and (calib_updated or camera_offset != camera_offset_applied):
      camera_offset_applied = camera_offset
      if camera_offset != 0. and model.transform_rows == 5:
        # both inputs seen from where the comma 4's road camera sits (common/transformations/camera.py)
        road_camera_shift = np.array(npilot_road_camera_shift(camera_offset))
        model_transform_main[3:] = get_road_shift(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False,
                                                  road_camera_shift, road_height)
        model_transform_extra[3:] = get_road_shift(device_from_calib_euler, (dc.ecam if use_extra_client else dc.fcam).intrinsics, True,
                                                   road_camera_shift, road_height)
      else:
        model_transform_main[3:] = 0
        model_transform_extra[3:] = 0

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    if last_vipc_frame_id and meta_main.frame_id <= last_vipc_frame_id:
      model.reset()
      publish_state = PublishState()
      DH = DesireHelper()
      prev_action = log.ModelDataV2.Action()
      vipc_dropped_frames = 0
      frame_drop_ratio = 0.
      frame_dropped_filter.x = 0.
    model.validate_camera(vipc_client_main)
    if use_extra_client:
      model.validate_camera(vipc_client_extra)

    # Like comma's modeld, add the frame delay (DT_MDL) and half the output interval (DT_MDL / 2) to action_t and the curvature and acceleration timestamps.
    # Keep the nTune longActuatorDelay setting for longitudinal delay.
    long_delay = ntune_scc_get('longActuatorDelay') + LONG_SMOOTH_SECONDS
    frame_delay = DT_MDL  # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2  # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay

    CC = sm['carControl']
    in_control = not onroad_test and (not sm.seen['carControl'] or CC.enabled or CC.latActive or CC.longActive)

    mt1 = time.perf_counter()
    model_output = model.run([buf_main.data, buf_extra.data], np.stack([model_transform_main, model_transform_extra]),
                             vec_desire, traffic_convention, np.array([lat_action_t, long_action_t], dtype=np.float32), vision_buffers=True,
                             night=(sm["roadCameraState"].measuredGreyFraction,
                                    (sm["wideRoadCameraState"] if use_extra_client else sm["roadCameraState"]).measuredGreyFraction),
                             in_control=in_control)
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen)

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob)
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      modelv2_send.modelV2.big = model.remote_active
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
    last_vipc_frame_id = meta_main.frame_id


if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
