import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, rate_limit, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_steer_angle_limits_vm, common_fault_avoidance
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican, hyundaican_community
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExFlags, Buttons, CarControllerParams, CANFD_CAR, CAR, CAN_GEARS
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from openpilot.selfdrive.controls.neokii.cruise_state_manager import CruiseStateManager, is_radar_disabler
from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
from openpilot.common.params import Params


VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# After the two-frame cut above, some MDPS units keep ToiActive off until the requested torque magnitude drops to 0-3.
# In Seltos SP2 logs (MDPS C 1.00 1.04 56300Q5), this happened in all 9 recoveries, with up to 17 s without steering.
# The Grandeur restored ToiActive on the next frame even at torque requests of 140-384.
# If ToiActive drops just after a cut and stays off, request zero torque until it recovers, then ramp up at the usual rate.
MDPS_REARM_START_FRAMES = 6     # Only count drops in ToiActive within this many frames of the start of a cut.
MDPS_REARM_DETECT_FRAMES = 3    # Request zero torque after this many consecutive frames with ToiActive off.
MDPS_REARM_TIMEOUT_FRAMES = 100  # Stop requesting zero after this many frames and retry on the next cut.
MDPS_REARM_ON_START_CARS = {CAR.KIA_SELTOS}

LEAD_HYSTERESIS_FRAMES = 50
LEAD_FILTER_RC = 0.5

CCNC_CURVATURE_SCALE = 2700.
CCNC_CURVATURE_MIN_SPEED = 30 * CV.KPH_TO_MS
CCNC_LCA_MIN_SPEED = 20 * CV.MPH_TO_MS
CCNC_LCA_BLINK_FRAMES = 100
CCNC_LCA_BLINK_ON_FRAMES = 40


def hysteresis_update(current, new_value, counter):
  if new_value == current:
    return current, 0
  counter += 1
  return (new_value, 0) if counter >= LEAD_HYSTERESIS_FRAMES else (current, counter)


def lead_obj_gap(lead_distance):
  if lead_distance <= 0:
    return 0
  if lead_distance < 20:
    return 2
  if lead_distance < 25:
    return 3
  if lead_distance < 30:
    return 4
  return 5


def compute_torque_reduction_gain(steering_torque, v_ego, lat_accel, lat_active, last_gain):
  # CAN-FD angle steering: how much the MDPS gives in to the driver, lower while the driver steers (from sunnypilot)
  if lat_active:
    straight = np.interp(v_ego, [2, 8, 25], [0.85, 0.6, 0.7])
    hands_off = np.interp(abs(lat_accel), [0.2, 0.8], [straight, 1.0])
    target = np.interp(abs(steering_torque), [60, 200], [hands_off, 0.1])
  else:
    target = 0.0
  gain = rate_limit(target, last_gain, -0.014, 0.004)
  return round(gain / 0.004) * 0.004


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


def apply_driver_steer_torque_limits_float(apply_torque: float, apply_torque_last: float, driver_torque: float, LIMITS) -> float:
  # Apply the limits from opendbc.car.lateral.apply_driver_steer_torque_limits in floating point.
  # Keep fractional steps such as 5.5 between frames and round only when sending the CAN message.
  steer_max = LIMITS.STEER_MAX
  driver_max_torque = steer_max + (LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  driver_min_torque = -steer_max + (-LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  max_steer_allowed = max(min(steer_max, driver_max_torque), 0)
  min_steer_allowed = min(max(-steer_max, driver_min_torque), 0)
  apply_torque = float(np.clip(apply_torque, min_steer_allowed, max_steer_allowed))

  if apply_torque_last > 0:
    apply_torque = float(np.clip(apply_torque, max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
                                 apply_torque_last + LIMITS.STEER_DELTA_UP))
  else:
    apply_torque = float(np.clip(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_UP,
                                 min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP)))
  return apply_torque


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0
    self.steer_req_last = False
    self.cut_frame = -1000
    self.toi_off_frames = 0
    self.toi_off_start = -1000
    self.mdps_rearm_frames = 0
    self.lat_active_last = False
    self.lat_start_frame = -1000
    self.mdps_rearm_on_start = CP.carFingerprint in MDPS_REARM_ON_START_CARS

    # CAN-FD angle steering
    self.VM = VehicleModel(CP)
    self.angle_filter = FirstOrderFilter(0.0, 0.2, DT_CTRL)
    self.apply_angle_last = 0.
    self.angle_torque_gain_last = 0.

    self.accel_last = 0
    self.obj_gap = 0
    self.obj_gap_counter = 0
    self.lead_visible = False
    self.cc_enabled_last = False
    self.lead_visible_counter = 0
    self.ccnc_lead_distance_filter = FirstOrderFilter(hyundaicanfd.CCNC_TARGET_DISTANCE_MAX, LEAD_FILTER_RC, 5 * DT_CTRL, initialized=False)
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0

    self.param = Params()
    self.ldws_opt = self.param.get_bool('IsLdwsCar')

    self.stock_accel_weight = 0.0

    # Track when the following distance changed to time the ccNC cluster notification.
    self.ccnc_curvature_filter = FirstOrderFilter(0.0, 0.3, 5 * DT_CTRL)
    self.ccnc_curvature = 0
    self.ccnc_dashed = None
    self.ccnc_distance_bars_last = None
    self.ccnc_distance_bar_frame = 0

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl

    self.lead_visible, self.lead_visible_counter = hysteresis_update(self.lead_visible, hud_control.leadDistance > 0,
                                                                     self.lead_visible_counter)
    self.obj_gap, self.obj_gap_counter = hysteresis_update(self.obj_gap, lead_obj_gap(hud_control.leadDistance), self.obj_gap_counter)

    # steering torque
    new_torque = actuators.torque * self.params.STEER_MAX
    apply_torque = apply_driver_steer_torque_limits_float(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    lat_active = CC.latActive and not CS.stock_steering

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, lat_active,
                                                                       self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    if not lat_active:
      apply_torque = 0

    apply_angle = 0.
    angle_torque_gain = 0.
    if self.CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      apply_torque = 0
      steer_angle_max = self.params.ANGLE_LIMITS.STEER_ANGLE_MAX
      desired_angle = float(np.clip(actuators.steeringAngleDeg, -steer_angle_max, steer_angle_max))
      self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5, 10, 20], [0.2, 0.1, 0.0])))
      desired_angle = self.angle_filter.update(desired_angle)

      apply_angle = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                lat_active, self.params, self.VM)
      angle_torque_gain = compute_torque_reduction_gain(CS.out.steeringTorque, CS.out.vEgoRaw, actuators.curvature * CS.out.vEgoRaw ** 2,
                                                        lat_active, self.angle_torque_gain_last)
      apply_steer_req = lat_active and angle_torque_gain != 0

      self.apply_angle_last = apply_angle
      self.angle_torque_gain_last = angle_torque_gain
      if not lat_active:
        self.apply_angle_last = float(np.clip(CS.out.steeringAngleDeg, -steer_angle_max, steer_angle_max))
        self.angle_filter.x = self.apply_angle_last

    if not (self.CP.flags & HyundaiFlags.CANFD):
      apply_torque = self.mdps_rearm_torque(apply_torque, apply_steer_req, CC.latActive, bool(CS.steer_state))

    # Hold torque with induced temporary fault when cutting the actuation bit
    torque_fault = CC.latActive and not apply_steer_req

    self.apply_torque_last = apply_torque
    # Use floor(x + 0.5) to avoid ties-to-even rounding and keep transmitted torque steps within panda's rate limit.
    apply_torque = int(np.floor(apply_torque + 0.5))

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, ACCEL_MIN, ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and is_radar_disabler(self.CP):
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # CAN-FD platforms
    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP.openpilotLongitudinalControl:
        if not CS.out.exState.latMain or not CS.out.canValid:
          CS.long_enabled = False
          CS.long_press_nanos = None
        elif not CC.enabled and (self.CP.sccBus == 0 or self.cc_enabled_last):
          CS.long_enabled = False
        elif CS.long_press_nanos is not None and CS.cruise_buttons[-1] == Buttons.NONE:
          CS.long_enabled = True
          CS.long_press_nanos = None
        self.cc_enabled_last = CC.enabled
        # Discard the previous cycle's acceleration and stop commands on disengagement.
        if not CS.long_enabled or not CS.out.cruiseState.enabled or not CC.longActive or CS.out.gasPressed or CS.cruise_info.get("ACCMode") == 2:
          accel = self.accel_last = 0.
          stopping = False
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC, apply_angle, angle_torque_gain))
    else:
      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      new_actuators.steeringAngleDeg = apply_angle
    new_actuators.accel = float(accel)

    self.frame += 1
    return new_actuators, can_sends


  def mdps_rearm_torque(self, apply_torque: float, apply_steer_req: bool, lat_active: bool, toi_active: bool) -> float:
    # Request zero torque if ToiActive stays off after the 85-degree cut. See MDPS_REARM_* above.
    if not lat_active:
      self.steer_req_last = False
      self.toi_off_frames = 0
      self.mdps_rearm_frames = 0
      self.lat_active_last = False
      return apply_torque

    if not self.lat_active_last:
      self.lat_start_frame = self.frame
    self.lat_active_last = True

    if not apply_steer_req and self.steer_req_last:
      self.cut_frame = self.frame
      if self.mdps_rearm_frames > MDPS_REARM_TIMEOUT_FRAMES:
        # After a timeout, start monitoring again on the next cut.
        self.mdps_rearm_frames = 0
        self.toi_off_frames = 0
    self.steer_req_last = apply_steer_req

    if toi_active:
      self.toi_off_frames = 0
      self.mdps_rearm_frames = 0
      return apply_torque

    if self.toi_off_frames == 0:
      self.toi_off_start = self.frame
    self.toi_off_frames += 1

    after_cut = (self.toi_off_frames >= MDPS_REARM_DETECT_FRAMES and
                 0 <= self.toi_off_start - self.cut_frame <= MDPS_REARM_START_FRAMES)
    on_start = self.mdps_rearm_on_start and self.toi_off_start == self.lat_start_frame
    if self.mdps_rearm_frames == 0 and apply_steer_req and (after_cut or on_start):
      self.mdps_rearm_frames = 1

    if 0 < self.mdps_rearm_frames <= MDPS_REARM_TIMEOUT_FRAMES:
      self.mdps_rearm_frames += 1
      return 0.
    return apply_torque

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    obj_dist_stat = 0 if hud_control.leadDistance <= 0 else 2 if hud_control.leadRelSpeed < -0.2 else 1

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)
    left_lane_warning = right_lane_warning = SpeedLimiter.instance().get_cam_alert()

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning, self.ldws_opt, self.CP))

    if not self.CP.openpilotLongitudinalControl or CruiseStateManager.instance().is_resume_spam_allowed(self.CP):
      if CC.cruiseControl.cancel:
        can_sends.append(hyundaican.create_clu11(self.packer, CS.clu11, Buttons.CANCEL, self.CP.sccBus))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, CS.clu11, Buttons.RES_ACCEL, self.CP.sccBus)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.CP.carFingerprint in CAN_GEARS["send_mdps12"]:  # send mdps12 to LKAS to prevent LKAS error
      can_sends.append(hyundaican_community.create_mdps12(self.packer, self.frame, CS.mdps12))

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0

      stock_cam = False
      if self.CP.sccBus == 2:
        aReqValue = CS.scc12["aReqValue"]
        if not SpeedLimiter.instance().get_active() and ACCEL_MIN <= aReqValue <= ACCEL_MAX:
          accel, stock_cam = self.get_stock_cam_accel(accel, aReqValue, CS.scc11)

      if self.CP.sccBus == 0:
        use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
        can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                        hud_control, set_speed_in_units, stopping,
                                                        CC.cruiseControl.override, use_fca, self.CP, CS, stock_cam,
                                                        self.obj_gap, obj_dist_stat))
      else:
        can_sends.extend(hyundaican_community.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                   hud_control, set_speed_in_units, stopping,
                                                   CC.cruiseControl.override, CS, stock_cam))

      self.accel_last = accel

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled, SpeedLimiter.instance().get_active()))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      if self.CP.sccBus == 0:
        can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))
      elif CS.scc13 is not None:
        can_sends.append(hyundaican_community.create_acc_opt(self.packer, CS))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and self.CP.sccBus == 0:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC,
                        apply_angle, angle_torque_gain):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl
    ccnc = bool(self.CP.exFlags & HyundaiExFlags.CCNC)

    # steering control
    can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, apply_steer_req, apply_torque,
                                                           apply_angle, angle_torque_gain))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING_ALT))

    # LFA and HDA icons
    # ccNC clusters use 0x161 and 0x162 in place of LFAHDA_CLUSTER.
    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long) and not ccnc:
      can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled))

    if ccnc:
      can_sends.extend(self.create_ccnc_msgs(set_speed_in_units, hud_control, CS, CC))

    # steering also pauses at a crawl, just before the car reports a standstill and after it moves off
    lka_display = CC.latActive or (CC.enabled and not CS.out.steerFaultTemporary and not CS.out.steerFaultPermanent)
    if CS.stock_0x161 is not None and not CS.ecan_fault and lka_display:
      if not 11 <= CS.stock_0x161["ALERTS_1"] <= 26:
        can_sends.append(self.create_ccnc_lka_msg(CS, CC))
        CS.ecan_tx = True
    elif not lka_display:
      self.ccnc_dashed = None

    # keep the blinker on until the lane change is done, like the ADAS ECU does for its own lane changes
    CS.lca_blinker = self.CP.exFlags & HyundaiExFlags.CCNC_LKA_STEERING and not CS.ecan_fault and CC.latActive and CC.laneChanging and \
                     not (CS.out.rightBlinker if CC.leftBlinker else CS.out.leftBlinker)
    if CS.lca_blinker and CS.stock_0x1ea_updated:
      can_sends.append(hyundaicanfd.create_lca_blinker(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))
      CS.ecan_tx = True

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    if self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not ccnc:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        enabled = CS.long_enabled and CS.out.cruiseState.enabled
        override = CC.cruiseControl.override or CS.out.gasPressed or CS.cruise_info.get("ACCMode") == 2
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, enabled, self.accel_last, accel, stopping, override,
                                                         set_speed_in_units, hud_control, self.lead_visible))
        self.accel_last = accel

    if not self.CP.openpilotLongitudinalControl or (self.CP.sccBus == 2 and not (self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS)):
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        stock_scc_on = self.CP.sccBus == 2 and not CS.long_enabled and CS.cruise_info.get("ACCMode") in (1, 2)
        if CC.cruiseControl.cancel or stock_scc_on:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif not self.CP.openpilotLongitudinalControl and CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends

  def create_ccnc_lka_msg(self, CS, CC):
    # line type in BYTE5 of CAM_0x362: 0 dashed, left in bits 0-2 and right in bits 4-6
    lines = int(CS.lfa_block_msg["BYTE5"]) if self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING_ALT else 0x11
    if self.ccnc_dashed is None or not CS.out.standstill:
      self.ccnc_dashed = (not lines & 0x7, not lines & 0x70)

    curvature = np.clip(-CC.actuators.curvature * CCNC_CURVATURE_SCALE, -15, 15) if CS.out.vEgo >= CCNC_CURVATURE_MIN_SPEED else 0.0
    error = self.ccnc_curvature_filter.update(curvature) - self.ccnc_curvature
    if abs(error) > 0.7:
      self.ccnc_curvature += 1 if error > 0 else -1

    if CS.stock_0x161["HDA_ICON"] == 2 and CS.stock_0x161["LCA_LEFT_ICON"] == 2:
      lca_available = [state != 3 for state in CS.stock_lca_states]
    else:
      lca_available = [CS.out.vEgo >= CCNC_LCA_MIN_SPEED] * 2
    blindspots = (CS.out.leftBlindspot, CS.out.rightBlindspot)
    lca_available = [a and not b for a, b in zip(lca_available, blindspots, strict=True)]
    lca_left = CC.leftBlinker and (CC.laneChanging or lca_available[0])
    lca_right = CC.rightBlinker and (CC.laneChanging or lca_available[1])
    blink_on = self.frame % CCNC_LCA_BLINK_FRAMES < CCNC_LCA_BLINK_ON_FRAMES
    return hyundaicanfd.create_ccnc_lka_0x161(self.packer, self.CAN, CS.stock_0x161, self.ccnc_dashed, self.ccnc_curvature, lca_available,
                                              lca_left, lca_right, blink_on)

  def create_ccnc_msgs(self, set_speed_in_units, hud_control, CS, CC):
    # Adapted from sunnypilot's CcncCarController.update for ccNC clusters with LFA steering and camera SCC.
    can_sends = []

    can_sends.append(hyundaicanfd.create_ccnc_mdps(self.packer, self.CAN, CS.ccnc_mdps))

    if self.CP.openpilotLongitudinalControl:
      if not CC.enabled or hud_control.leadDistanceBars != self.ccnc_distance_bars_last:
        self.ccnc_distance_bar_frame = self.frame
      self.ccnc_distance_bars_last = hud_control.leadDistanceBars

      if self.frame % 5 == 0:
        if not self.lead_visible:
          self.ccnc_lead_distance_filter.initialized = False
        elif hud_control.leadDistance > 0:
          self.ccnc_lead_distance_filter.update(hud_control.leadDistance)

    if self.frame % 5 == 0:
      # Display the minimum speed for out-of-range values such as 255 when cruise speed is unset.
      max_speed, min_speed = (145, 40) if CS.is_metric else (90, 25)
      set_speed = round(set_speed_in_units)
      if set_speed > max_speed:
        set_speed = min_speed

      override = CC.cruiseControl.override or CS.out.gasPressed or CS.cruise_info.get("ACCMode") == 2
      can_sends.append(hyundaicanfd.create_ccnc_0x161(self.packer, self.CAN, self.frame, CS.ccnc_161, CS.long_enabled, CC.latActive,
                                                      self.CP.openpilotLongitudinalControl, CS.out.cruiseState.available,
                                                      override, hud_control, set_speed, CS.out.vEgo,
                                                      self.lead_visible, self.frame - self.ccnc_distance_bar_frame < 400))
      can_sends.append(hyundaicanfd.create_ccnc_0x162(self.packer, self.CAN, CS.ccnc_162, CS.long_enabled,
                                                      self.CP.openpilotLongitudinalControl, CS.out.cruiseState.available,
                                                      override, self.lead_visible,
                                                      self.ccnc_lead_distance_filter.x))

    return can_sends

  def get_stock_cam_accel(self, apply_accel, stock_accel, scc11):
    stock_cam = scc11["Navi_SCC_Camera_Act"] == 2 and scc11["Navi_SCC_Camera_Status"] == 2
    if stock_cam:
      self.stock_accel_weight += DT_CTRL / 3.
    else:
      self.stock_accel_weight -= DT_CTRL / 3.
    self.stock_accel_weight = np.clip(self.stock_accel_weight, 0., 1.)
    accel = stock_accel * self.stock_accel_weight + apply_accel * (1. - self.stock_accel_weight)
    return min(accel, apply_accel), stock_cam

