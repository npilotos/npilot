import hashlib
import inspect
import json
import os
import random
import subprocess
import threading
import time

import numpy as np

from common.numpy_fast import clip, interp
from cereal import car, messaging, log
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import can_fingerprint
from openpilot.selfdrive.car.cruise import V_CRUISE_MIN, V_CRUISE_MAX, V_CRUISE_ENABLE_MIN, \
  V_CRUISE_UNSET, V_CRUISE_INITIAL
from openpilot.selfdrive.controls.neokii.cruise_state_manager import CruiseStateManager, V_CRUISE_DELTA_KM, V_CRUISE_DELTA_MI, \
  V_CRUISE_MIN_CRUISE_STATE
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.values import Buttons, HyundaiExFlags
from openpilot.common.params import Params
from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
from openpilot.selfdrive.controls.ntune import ntune_scc_get
from selfdrive.modeld.constants import ModelConstants

TRAJECTORY_SIZE = 33
SYNC_MARGIN = 3.
CREEP_SPEED = 2.3

CURVE_MIN_LOOKAHEAD_T = 1.0
CURVE_MAX_LOOKAHEAD_T = 5.0

CURVE_VALID_IDXS = [i for i, t in enumerate(ModelConstants.T_IDXS) if CURVE_MIN_LOOKAHEAD_T <= t <= CURVE_MAX_LOOKAHEAD_T]
MIN_CURVE_SPEED = 32. * CV.KPH_TO_MS

DRIVER_BTN_FRAMES = 30
ECAN_ERROR_LIMIT = 10

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type


class SpeedController:

  def __init__(self, CP, CI):

    self.CP = CP
    self.CI = CI

    self.long_control = CP.openpilotLongitudinalControl
    # Only Hyundai/Kia supports button transmission, the cruise_buttons deque and CruiseStateManager.
    self.hyundai = CP.brand == 'hyundai'

    self.ecan_spoof = self.hyundai and bool(CP.exFlags & HyundaiExFlags.CCNC_LKA_STEERING)
    self.buttons_0x10b = self.hyundai and bool(CP.exFlags & HyundaiExFlags.CANFD_BUTTONS_0x10B)
    self.ecan_error_base = 0
    self.driver_btn_timer = 0
    self.follow_set_speed = True
    self.btn_sent = False

    self.params = Params()
    self.read_param()

    self.target_speed = 0.

    self.wait_timer = 0
    self.alive_timer = 0
    self.btn = Buttons.NONE

    self.alive_index = 0
    self.wait_index = 0
    self.alive_count = 0

    self.wait_count_list, self.alive_count_list = CI.get_params_adjust_set_speed(CP)
    random.shuffle(self.wait_count_list)
    random.shuffle(self.alive_count_list)

    self.slowing_down = False
    self.slowing_down_alert = False
    self.slowing_down_sound_alert = False
    self.active_cam = False

    self.max_speed_clu = 0.
    self.curve_speed_ms = 0.

    self.cruise_speed_kph = 0.
    self.real_set_speed_kph = 0.

    self.prev_cruise_enabled = False

    self.prev_button = ButtonType.unknown
    self.button_count = 0
    self.long_pressed = False

    self.limited_lead = False

    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.v_cruise_kph_resume = 0
    self.set_speed_clu_resume = 0

    #if self.params.get_bool('SendCarParamLogs'):
    #  threading.Thread(target=self._upload_log_thread, daemon=True).start()

  def kph_to_clu(self, kph):
    return int(round(kph * CV.KPH_TO_MS * self.speed_conv_to_clu, 2) + 0.5)

  def get_alive_count(self):
    count = self.alive_count_list[self.alive_index]
    self.alive_index += 1
    if self.alive_index >= len(self.alive_count_list):
      self.alive_index = 0
    return count

  def get_wait_count(self):
    count = self.wait_count_list[self.wait_index]
    self.wait_index += 1
    if self.wait_index >= len(self.wait_count_list):
      self.wait_index = 0
    return count

  def read_param(self):
    # openpilot longitudinal slows for curves with the e2e plan (Autospeed); with the Autospeed option off the set speed does it
    self.autospeed = self.params.get("Autospeed", return_default=True)
    self.slow_on_curves = not self.CP.openpilotLongitudinalControl or not self.autospeed
    self.sync_set_speed_while_gas_pressed = self.params.get_bool('SyncSetSpeedWhileGas')

    self.is_metric = self.params.get_bool('IsMetric')

    self.speed_conv_to_ms = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS
    self.speed_conv_to_clu = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    self.min_set_speed_stock = 30
    self.min_set_speed_clu = self.kph_to_clu(V_CRUISE_MIN) if CruiseStateManager.instance().is_cruise_enabled else self.kph_to_clu(self.min_set_speed_stock)
    self.max_set_speed_clu = self.kph_to_clu(V_CRUISE_MAX)

  def reset(self):

    self.wait_timer = 0
    self.alive_timer = 0
    self.btn = Buttons.NONE
    self.target_speed = 0.

    self.max_speed_clu = 0.
    self.curve_speed_ms = 0.

    self.slowing_down = False
    self.slowing_down_alert = False
    self.slowing_down_sound_alert = False

  def should_play_slowing_down(self, CS):
    if CS.cruiseState.enabled:
      if self.slowing_down_sound_alert:
        self.slowing_down_sound_alert = False
        return True
    return False

  def inject_events(self, CS, events):

    if CS.cruiseState.enabled:
      if self.slowing_down_sound_alert:
        self.slowing_down_sound_alert = False
        events.add(EventName.slowingDownSpeed)

  def _cal_max_speed(self, CS, sm, clu_speed, v_cruise_kph):

    # kph
    apply_limit_speed, road_limit_speed, left_dist, first_started, cam_type, max_speed_log = \
      SpeedLimiter.instance().get_max_speed(clu_speed, self.is_metric)

    curv_limit = 0
    self._cal_curve_speed(sm, CS.vEgo, sm.frame)
    if self.slow_on_curves and self.curve_speed_ms >= MIN_CURVE_SPEED:
      max_speed_clu = min(self.kph_to_clu(v_cruise_kph), self.curve_speed_ms * self.speed_conv_to_clu)
      curv_limit = int(max_speed_clu)
    else:
      max_speed_clu = self.kph_to_clu(v_cruise_kph)

    self.active_cam = road_limit_speed > 0 and left_dist > 0

    if apply_limit_speed >= self.kph_to_clu(10):

      if first_started:
        self.max_speed_clu = clu_speed

      max_speed_clu = min(max_speed_clu, apply_limit_speed)

      if clu_speed > apply_limit_speed:

        if not self.slowing_down_alert and not self.slowing_down:
          self.slowing_down_sound_alert = True
          self.slowing_down = True

        self.slowing_down_alert = True

      else:
        self.slowing_down_alert = False

    else:
      self.slowing_down_alert = False
      self.slowing_down = False

    lead_speed = self._get_long_lead_speed(clu_speed, sm)
    if lead_speed >= self.min_set_speed_clu:
      if lead_speed < max_speed_clu:
        max_speed_clu = lead_speed

        if not self.limited_lead:
          self.max_speed_clu = clu_speed + 3.
          self.limited_lead = True
    else:
      self.limited_lead = False

    self._update_max_speed(int(round(max_speed_clu)), curv_limit != 0 and curv_limit == int(max_speed_clu))
    return max_speed_clu

  def get_lead(self, sm):

    radar = sm['radarState']
    if radar.leadOne.status:
      return radar.leadOne

    return None

  def _get_long_lead_speed(self, clu11_speed, sm):
    if self.long_control:
      lead = self.get_lead(sm)
      if lead is not None:
        d = lead.dRel - 5.
        if 0. < d < -lead.vRel * 11. * 2. and lead.vRel < -1.:
          t = d / lead.vRel
          accel = -(lead.vRel / t) * self.speed_conv_to_clu
          accel *= 1.2

          if accel < 0.:
            target_speed = clu11_speed + accel
            target_speed = max(target_speed, self.min_set_speed_clu)
            return target_speed

    return 0

  def _cal_curve_speed(self, sm, v_ego, frame):
    if frame % 20 == 0:
      md = sm['modelV2']
      if len(md.position.x) == TRAJECTORY_SIZE and len(md.position.y) == TRAJECTORY_SIZE:
        x = md.position.x
        y = md.position.y
        dy = np.gradient(y, x)
        d2y = np.gradient(dy, x)
        curv = d2y / (1 + dy ** 2) ** 1.5

        if CURVE_VALID_IDXS:
          curv = curv[CURVE_VALID_IDXS[0]:CURVE_VALID_IDXS[-1] + 1]

        a_y_max = 2.975 - v_ego * 0.0375  # ~1.85 @ 75mph, ~2.6 @ 25mph
        v_curvature = np.sqrt(a_y_max / np.clip(np.abs(curv), 1e-4, None))
        model_speed = np.mean(v_curvature) * 0.83

        if model_speed < v_ego:
          self.curve_speed_ms = float(max(model_speed, MIN_CURVE_SPEED))
        else:
          self.curve_speed_ms = 255.

        if np.isnan(self.curve_speed_ms):
          self.curve_speed_ms = 255.
      else:
        self.curve_speed_ms = 255.

  def _cal_target_speed(self, CS, clu_speed, v_cruise_kph, cruise_btn_pressed):

    override_speed = -1

    if not self.long_control:
      if CS.gasPressed and self.sync_set_speed_while_gas_pressed and not cruise_btn_pressed:
        if clu_speed + SYNC_MARGIN > self.kph_to_clu(v_cruise_kph):
          set_speed = clip(clu_speed + SYNC_MARGIN, self.min_set_speed_stock, self.max_set_speed_clu)
          v_cruise_kph = int(round(set_speed * self.speed_conv_to_ms * CV.MS_TO_KPH))
          override_speed = v_cruise_kph

      self.target_speed = self.kph_to_clu(v_cruise_kph)
      if self.max_speed_clu > self.min_set_speed_stock:
        self.target_speed = clip(self.target_speed, self.min_set_speed_stock, self.max_speed_clu)

    elif CS.cruiseState.enabled:
      if CS.gasPressed and self.sync_set_speed_while_gas_pressed and not cruise_btn_pressed:
        if clu_speed + SYNC_MARGIN > self.kph_to_clu(v_cruise_kph):
          set_speed = clip(clu_speed + SYNC_MARGIN, self.min_set_speed_clu, self.max_set_speed_clu)
          self.target_speed = set_speed
          if self.hyundai:
            CruiseStateManager.instance().speed = set_speed * self.speed_conv_to_ms

    return override_speed

  def _update_max_speed(self, max_speed, limited_curv):

    if not self.long_control or self.max_speed_clu <= 0:
      self.max_speed_clu = max_speed
    else:
      kp = 0.01 #if limited_curv else 0.01
      error = max_speed - self.max_speed_clu
      self.max_speed_clu = self.max_speed_clu + error * kp

  def _get_button(self, current_set_speed):
    if self.target_speed < self.min_set_speed_stock:
      return Buttons.NONE
    error = self.target_speed - current_set_speed
    if abs(error) < 0.9:
      return Buttons.NONE
    return Buttons.RES_ACCEL if error > 0 else Buttons.SET_DECEL

  def _initialize_v_cruise(self, CS):
    # 250kph or above probably means we never had a set speed
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in
           CS.buttonEvents) and self.v_cruise_kph_last < 250:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(clip(CS.vEgo * CV.MS_TO_KPH, V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
    return self.v_cruise_kph

  def _check_ecan(self, sm):
    if len(sm['pandaStates']):
      errors = sm['pandaStates'][-1].canState1.totalErrorCnt
      if not self.CI.CS.ecan_tx:
        self.ecan_error_base = errors
      elif errors - self.ecan_error_base >= ECAN_ERROR_LIMIT and not self.CI.CS.ecan_fault:
        self.CI.CS.ecan_fault = True
        self.btn_sent = False
        carlog.error(f"E-CAN errors, stopped sending 0x161, 0x1ea and 0x10b: {self.ecan_error_base} -> {errors}")

  def _follow_driver_set_speed(self, CS, v_cruise_kph):
    set_speed_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    # The driver adjusts the set speed shown by the car, only short presses during a limit adjust the one to return to.
    pressed = any(b.pressed and b.type in (ButtonType.accelCruise, ButtonType.decelCruise) for b in CS.buttonEvents)
    if self.long_pressed or (pressed and self.cruise_speed_kph >= v_cruise_kph):
      self.follow_set_speed = True
    if self.CI.CS.cruise_buttons[-1] != Buttons.NONE:
      self.driver_btn_timer = DRIVER_BTN_FRAMES
    elif self.driver_btn_timer > 0:
      self.driver_btn_timer -= 1
    else:
      self.follow_set_speed = self.kph_to_clu(v_cruise_kph) == self.kph_to_clu(set_speed_kph)
    return round(set_speed_kph if self.driver_btn_timer > 0 and self.follow_set_speed else v_cruise_kph, 2)

  def update_v_cruise(self, CS, sm, enabled):

    if self.ecan_spoof:
      self._check_ecan(sm)

    # npilot: the Autospeed option can change while driving, plannerd reads it once a second too (card runs at 100 Hz)
    if sm.frame % 100 == 0:
      self.autospeed = self.params.get("Autospeed", return_default=True)
      self.slow_on_curves = not self.CP.openpilotLongitudinalControl or not self.autospeed

    self.v_cruise_kph_last = self.v_cruise_kph
    v_cruise_kph = self.v_cruise_kph

    manage_button = not self.CP.openpilotLongitudinalControl or not self.CP.pcmCruise

    if CS.cruiseState.enabled:
      if manage_button:
        v_cruise_kph = self._update_cruise_button(v_cruise_kph, CS.buttonEvents, enabled, self.is_metric)
        if self.buttons_0x10b:
          v_cruise_kph = self._follow_driver_set_speed(CS, v_cruise_kph)
      else:
        v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    else:
      # A resumed stock cruise continues with the set speed lowered here, so keep the driver's own until SET is pressed.
      if self.prev_cruise_enabled:
        self.v_cruise_kph_resume = v_cruise_kph if self.btn_sent else 0
        self.set_speed_clu_resume = self.kph_to_clu(CS.cruiseState.speed * CV.MS_TO_KPH)
      if self.hyundai and Buttons.SET_DECEL in self.CI.CS.cruise_buttons:
        self.v_cruise_kph_resume = 0
      v_cruise_kph = V_CRUISE_UNSET
      self.button_count = 0
      self.long_pressed = False
      self.driver_btn_timer = 0
      self.follow_set_speed = True

    # A different set speed means a newly set cruise, not a resumed one. The last button press may still change it by one.
    if (not CS.cruiseState.enabled or not self.prev_cruise_enabled) and \
       abs(self.kph_to_clu(CS.cruiseState.speed * CV.MS_TO_KPH) - self.set_speed_clu_resume) > 1:
      self.v_cruise_kph_resume = 0

    if self.prev_cruise_enabled != CS.cruiseState.enabled:
      self.prev_cruise_enabled = CS.cruiseState.enabled

      if CS.cruiseState.enabled:
        if not self.CP.pcmCruise:
          v_cruise_kph = self._initialize_v_cruise(CS)
        else:
          v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
          if self.hyundai and not self.long_control and self.kph_to_clu(v_cruise_kph) < self.kph_to_clu(self.v_cruise_kph_resume):
            v_cruise_kph = self.v_cruise_kph_resume
            self.follow_set_speed = False

    self.real_set_speed_kph = v_cruise_kph

    if CS.cruiseState.enabled:
      clu_speed = CS.vEgoCluster * self.speed_conv_to_clu

      self._cal_max_speed(CS, sm, clu_speed, v_cruise_kph)
      self.cruise_speed_kph = float(clip(v_cruise_kph, V_CRUISE_MIN,
                                         self.max_speed_clu * self.speed_conv_to_ms * CV.MS_TO_KPH))

      if self.hyundai and CruiseStateManager.instance().cruise_state_control:
        self.cruise_speed_kph = min(self.cruise_speed_kph, max(self.real_set_speed_kph, V_CRUISE_MIN_CRUISE_STATE))

      # Only Hyundai uses a deque for cruise_buttons. Other brands use an integer.
      cruise_btn_pressed = self.hyundai and self.CI.CS.cruise_buttons[-1] != Buttons.NONE
      override_speed = self._cal_target_speed(CS, clu_speed, self.real_set_speed_kph, cruise_btn_pressed)
      if override_speed > 0:
        v_cruise_kph = override_speed

    else:
      self.reset()

    self.v_cruise_kph = v_cruise_kph
    self._update_message(CS)

  def spam_message(self, CS, can_sends):
    # Only Hyundai supports create_buttons and a cruise_buttons deque. Treating another brand's integer as a deque crashes card.
    if not self.hyundai:
      return

    ascc_enabled = CS.cruiseState.enabled and 1 < CS.cruiseState.speed < 255 and not CS.brakePressed
    btn_pressed = self.CI.CS.cruise_buttons[-1] != Buttons.NONE

    if not self.long_control:
      if not ascc_enabled or btn_pressed or not CruiseStateManager.instance().is_set_speed_spam_allowed(self.CP): # or CS.cruiseState.standstill:
        self.reset()
        self.wait_timer = max(self.alive_count_list) + max(self.wait_count_list)
        return

    if not ascc_enabled:
      self.reset()

    if self.wait_timer > 0:
      self.wait_timer -= 1
    elif ascc_enabled and CS.vEgo > 0.1:
      if self.alive_timer == 0:
        current_set_speed_clu = int(round(CS.cruiseState.speed * self.speed_conv_to_clu))
        self.btn = self._get_button(current_set_speed_clu)
        self.alive_count = self.get_alive_count()

      if self.btn != Buttons.NONE:
        can = self.CI.create_buttons(self.btn)
        if can is not None:
          can_sends.append(can)
          self.btn_sent = True

        self.alive_timer += 1

        # The car's own released messages are in between, so it can count several 0x10b messages as several presses.
        if self.alive_timer >= self.alive_count or (self.buttons_0x10b and can is not None):
          self.alive_timer = 0
          self.wait_timer = self.get_wait_count()
          self.btn = Buttons.NONE
      else:
        if self.long_control and self.target_speed >= self.min_set_speed_stock:
          self.target_speed = 0.
    else:
      if self.long_control:
        self.target_speed = 0.

  def _update_cruise_button(self, v_cruise_kph, buttonEvents, enabled, metric):

    if enabled:
      if self.button_count:
        self.button_count += 1
      for b in buttonEvents:
        if b.pressed and not self.button_count and (b.type == ButtonType.accelCruise or b.type == ButtonType.decelCruise):
          self.button_count = 1
          self.prev_button = b.type
        elif not b.pressed and self.button_count:
          if not self.long_pressed and b.type == ButtonType.accelCruise:
            v_cruise_kph += 1 if metric else 1 * CV.MPH_TO_KPH
          elif not self.long_pressed and b.type == ButtonType.decelCruise:
            v_cruise_kph -= 1 if metric else 1 * CV.MPH_TO_KPH
          self.long_pressed = False
          self.button_count = 0
      if self.button_count > 70:
        self.long_pressed = True
        V_CRUISE_DELTA = V_CRUISE_DELTA_KM if metric else V_CRUISE_DELTA_MI
        if self.prev_button == ButtonType.accelCruise:
          v_cruise_kph += V_CRUISE_DELTA - v_cruise_kph % V_CRUISE_DELTA
        elif self.prev_button == ButtonType.decelCruise:
          v_cruise_kph -= V_CRUISE_DELTA - -v_cruise_kph % V_CRUISE_DELTA
        self.button_count %= 70
      v_cruise_kph = clip(v_cruise_kph, V_CRUISE_ENABLE_MIN, V_CRUISE_MAX)

    return v_cruise_kph

  def _update_message(self, CS):
    exState = CS.exState
    exState.vCruiseKph = self.v_cruise_kph
    exState.cruiseMaxSpeed = self.real_set_speed_kph
    exState.applyMaxSpeed = self.cruise_speed_kph
    exState.longActuatorDelay = ntune_scc_get('longActuatorDelay')
    exState.slowingDownAlert = self.should_play_slowing_down(CS)

  def bytes_to_str(self, obj):
    if isinstance(obj, bytes):
      return repr(obj)[2:-1]
    elif isinstance(obj, dict):
      return {k: self.bytes_to_str(v) for k, v in obj.items() if not k.endswith("DEPRECATED")}
    elif isinstance(obj, list):
      return [self.bytes_to_str(v) for v in obj]
    else:
      return obj

  def _upload_log_thread(self):

    time.sleep(5)
    can_sock = messaging.sub_sock('can', timeout=5)

    def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
      ret = []
      for can in messaging.drain_sock(can_sock, wait_for_one=wait_for_one):
        ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
      return ret

    _, finger = can_fingerprint(can_recv)

    try:
      car_param = self.params.get("CarParamsPersistent")
      if car_param is not None:
        with car.CarParams.from_bytes(car_param) as car_param:
          if car_param.brand != "mock":
            car_params_dict = car_param.to_dict()
            dongle_id = self.params.get("DongleId").decode('utf-8')
            hashed_dongle_id = hashlib.sha256(dongle_id.encode('utf-8')).hexdigest()
            car_params_dict['hashed_dongle_id'] = hashed_dongle_id
            car_params_dict['fingerprints'] = self.params.get("CarFingerprints").decode('utf-8')
            car_params_dict['fingerprints_later'] = json.dumps(finger)
            cleaned_dict = {k: v for k, v in car_params_dict.items() if not k.endswith("DEPRECATED")}
            serializable_dict = self.bytes_to_str(cleaned_dict)
            del serializable_dict['carVin']

            with open('/data/log/car_params', 'w') as f:
              f.write(json.dumps(serializable_dict))

            subprocess.Popen([os.path.join(os.path.dirname(inspect.getfile(self.__class__)), 'nlog')])

    except Exception as e:
      print(f"An error occurred: {e}")
