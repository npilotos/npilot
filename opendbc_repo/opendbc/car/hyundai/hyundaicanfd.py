import copy
import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.crc import CRC16_XMODEM, CRC8J1850, mk_crc8_fun
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExFlags
import copy


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEERING.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque, apply_angle=0., angle_torque_gain=0.):
  common_values = {
    "LKA_MODE": 2,
    "LKA_ICON": 2 if enabled else 1,
    "TORQUE_REQUEST": apply_torque,
    "LKA_ASSIST": 0,
    "STEER_REQ": 1 if lat_active else 0,
    "STEER_MODE": 0,
    "HAS_LANE_SAFETY": 0,  # hide LKAS settings
    "NEW_SIGNAL_2": 0,
    "DAMP_FACTOR": 100,  # can potentially tuned for better perf [3, 200]
  }

  lkas_values = copy.copy(common_values)
  lkas_values["LKA_AVAILABLE"] = 0

  if CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
    # angle request instead of torque, as the stock camera does (from sunnypilot)
    lkas_values |= {
      "LKA_MODE": 0,
      "TORQUE_REQUEST": 0,
      "STEER_REQ": 0,
      "LKA_AVAILABLE": 3 if lat_active else 0,
      "ADAS_StrAnglReqVal": apply_angle,
      "LKAS_ANGLE_ACTIVE": 2 if lat_active else 1,
      "ADAS_ACIAnglTqRedcGainVal": angle_torque_gain if lat_active else 0,
    }

  lfa_values = copy.copy(common_values)
  lfa_values["NEW_SIGNAL_1"] = 0

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEERING:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEERING_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))
    ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, lkas_values))
  else:
    if CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      lfa_values.update(TORQUE_REQUEST=0, STEER_REQ=0)
      ret.append(packer.make_can_msg("LFA_ANGLE", CAN.ECAN, {
        "ADAS_ActvACISta": 1,
        "ADAS_ActvACILvl2Sta": 2 if lat_active else 1,
        "ADAS_StrAnglReqVal": apply_angle,
        "ADAS_ACIAnglTqRedcGainVal": angle_torque_gain if lat_active else 0,
      }))
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))

  return ret


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt % 15,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEERING else CAN.CAM
  if CP.exFlags & HyundaiExFlags.CCNC:
    dat = packer.make_can_msg("CRUISE_BUTTONS", bus, values)[1]
    values["_CHECKSUM"] = ccnc_cruise_buttons_checksum(dat[1:])
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)



def create_buttons_can_fd_alt(packer, CP, CAN, button, canfd_buttons):
  try:
    values = copy.copy(canfd_buttons)
    values["CRUISE_BUTTONS"] = button
    values["COUNTER"] = (values["COUNTER"] + 1) % 256
    bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEERING else CAN.CAM
    return packer.make_can_msg("CRUISE_BUTTONS_ALT", bus, values)
  except:
    return None


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # TODO: why do we copy different values here?
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled):
  values = {
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": 2 if enabled else 0,
  }
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, lead_visible):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk if enabled else 1,
    "JerkUpperLimit": 3.0,

    "ACC_ObjDist": 1,
    "ObjValid": 0,
    "SCC_ObjSta": 0 if not (enabled and lead_visible) else (1 if gas_override else 2),
    "OBJ_STATUS": 2,
    "SET_ME_2": 0x4,
    "SET_ME_TMP_64": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


def create_fca_warning_light(packer, CAN, frame):
  ret = []

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x0,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, values))

  ret.extend(create_fca_warning_light(packer, CAN, frame))

  if frame % 5 == 0:
    values = {
      'SET_ME_1C': 0x1c,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'SET_ME_3A': 0x3a,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    values = {
      'SET_ME_15': 0x15,
    }
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

  if frame % 100 == 0:
    values = {
      'SET_ME_22': 0x22,
      'SET_ME_41': 0x41,
    }
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc


# *** ccNC clusters with LFA steering and camera SCC, adapted from sunnypilot's opendbc/sunnypilot/car/hyundai/ccnc.py ***

ccnc_cruise_buttons_checksum = mk_crc8_fun(CRC8J1850, init_crc=0x97, xor_out=0x97)

CCNC_MAIN_PRESS_FRAMES = 12  # 120 ms
CCNC_OVERRIDE_BLINK_FRAMES = 100
CCNC_OVERRIDE_BLINK_ON_FRAMES = 60
CCNC_STOP_DISTANCE_BP = [0.0, 5.0]  # m/s
CCNC_STOP_DISTANCE_V = [3.5, 6.0]  # m
CCNC_T_FOLLOW = {1: 1.25, 2: 1.45, 3: 1.75}  # s
CCNC_TARGET_DISTANCE_MAX = 204.6  # m
CCNC_LANE_LINES = {(False, False): 2, (False, True): 6, (True, False): 8, (True, True): 10}  # (dashed, green)

# These legacy MDPS names in the npilot DBC share bits with the official signals. Send only the official values.
CCNC_MDPS_OVERLAPPED_SIGNALS = ("LKA_ACTIVE", "LKA_FAULT", "LKA_ANGLE_ACTIVE", "LKA_ANGLE_FAULT")


def create_ccnc_mdps(packer, CAN, mdps):
  # Replace the MDPS message to tell the camera that the LKA torque interface is off and unavailable.
  values = {k: v for k, v in mdps.items() if k not in ("COUNTER", "CHECKSUM") and k not in CCNC_MDPS_OVERLAPPED_SIGNALS}

  values.update({
    "MDPS_LkaToiActvSta": 0,
    "MDPS_LkaToiUnblSta": 1,
  })

  return packer.make_can_msg("MDPS", CAN.CAM, values)


def create_ccnc_0x161(packer, CAN, frame, msg_161, enabled, lat_active, long_enabled, main_cruise_enabled, gas_override,
                      hud_control, set_speed, v_ego, lead_visible, show_distance_bars):
  values = copy.copy(msg_161)

  values.update({
    "LKA_ICON": 4 if lat_active else 3,
    "LFA_ICON": 2 if lat_active else 0,
    "LANELINE_LEFT": 6 if lat_active else 0,
    "LANELINE_RIGHT": 6 if lat_active else 0,
    "CENTERLINE": 1 if lat_active else 0,
    "LCA_LEFT_ICON": 2 if lat_active else 0,
    "LCA_RIGHT_ICON": 2 if lat_active else 0,
    "DAW_ICON": 0,
  })

  # suppress consider taking a break and its chime
  if values["ALERTS_2"] == 5:
    values.update({
      "ALERTS_2": 0,
      "SOUNDS_2": 0,
    })

  if long_enabled:
    override_blink = gas_override and frame % CCNC_OVERRIDE_BLINK_FRAMES < CCNC_OVERRIDE_BLINK_ON_FRAMES
    long_active = enabled and not gas_override
    hud_state = 2 if long_active else (3 if override_blink else 0) if enabled else 1 if main_cruise_enabled else 0
    spacing_state = 1 if long_active or (enabled and override_blink) else 0

    t_follow = CCNC_T_FOLLOW.get(hud_control.leadDistanceBars, 1.45)
    stop_distance = float(np.interp(v_ego, CCNC_STOP_DISTANCE_BP, CCNC_STOP_DISTANCE_V))
    target_distance = min(CCNC_TARGET_DISTANCE_MAX, max(0.0, t_follow * v_ego + stop_distance))

    if enabled and show_distance_bars and not values["ALERTS_3"]:
      values["ALERTS_3"] = 6 + hud_control.leadDistanceBars

    values.update({
      "SETSPEED": hud_state,
      "SETSPEED_HUD": hud_state,
      "SETSPEED_SPEED": set_speed if main_cruise_enabled else 255,
      "DISTANCE": hud_control.leadDistanceBars if enabled else 4 if main_cruise_enabled else 0,
      "DISTANCE_SPACING": spacing_state,
      "DISTANCE_LEAD": (2 if long_active else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "DISTANCE_CAR": 2 if enabled else 1 if main_cruise_enabled else 0,
      "HDA_ICON": hud_state,
      "SLA_ICON": 0,
      "NAV_ICON": 0,
      "TARGET": spacing_state,
      "TARGET_DISTANCE": target_distance if enabled else CCNC_TARGET_DISTANCE_MAX,
    })

  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


def create_ccnc_lka_0x161(packer, CAN, msg_161, dashed, curvature, lca_available, lca_left, lca_right, blink_on):
  changing = lca_left or lca_right
  if changing:
    green = (blink_on, blink_on)
    icon = 2 if blink_on else 0
  else:
    green = [a and d for a, d in zip(lca_available, dashed, strict=True)]
    icon = 2 if any(lca_available) else 0
  left_line, right_line = (CCNC_LANE_LINES[line] for line in zip(dashed, green, strict=True))

  values = copy.copy(msg_161)
  values.update({
    "COUNTER": (msg_161["COUNTER"] + 2) % 256,  # the panda sends this right after the next stock message
    "LKA_ICON": 1 if msg_161["LKA_ICON"] == 1 else 4,  # keep the orange fault icon
    "LFA_ICON": 2,
    "ALERTS_2": 0 if msg_161["ALERTS_2"] == 1 else msg_161["ALERTS_2"],  # keep hands on the steering wheel
    "LANELINE_LEFT": left_line,
    "LANELINE_RIGHT": right_line,
    "CENTERLINE": 0 if changing else 1,
    "LANELINE_CURVATURE": 15 + curvature if curvature >= 0 else -curvature - 2,
    "LCA_LEFT_ICON": icon,
    "LCA_RIGHT_ICON": icon,
    "LCA_LEFT_ARROW": 2 if lca_left else 0,
    "LCA_RIGHT_ARROW": 2 if lca_right else 0,
    "LANE_LEFT": 1 if lca_left else 0,
    "LANE_RIGHT": 1 if lca_right else 0,
  })
  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


def create_lca_blinker(packer, CAN, left, right):
  # the panda adds this request to the next stock message
  values = {
    "LCA_LEFT_BLINKER": left,
    "LCA_RIGHT_BLINKER": right,
  }
  return packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values)


def create_buttons_0x10b(packer, CAN, msg, button):
  values = copy.copy(msg)
  values["COUNTER_ALT"] = (msg["COUNTER_ALT"] + 1) % 256
  values["CRUISE_BUTTONS"] = button
  return packer.make_can_msg("LFA_BUTTON_ALT", CAN.ECAN, values)


def create_ccnc_0x162(packer, CAN, msg_162, enabled, long_enabled, main_cruise_enabled, gas_override, lead_visible, lead_distance):
  values = copy.copy(msg_162)

  if long_enabled:
    values.update({
      "LEAD": (2 if enabled and not gas_override else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "LEAD_DISTANCE": min(CCNC_TARGET_DISTANCE_MAX, max(0.0, lead_distance)) if lead_visible else CCNC_TARGET_DISTANCE_MAX,
      "LEAD_LATERAL": 0,
    })

  return packer.make_can_msg("CCNC_0x162", CAN.ECAN, values)


def create_ccnc_buttons(packer, CAN, cruise_buttons_msg, main_btn):
  # During longitudinal control, replace the camera-bound cruise buttons. Change only the main button to keep camera SCC off.
  values = copy.copy(cruise_buttons_msg)

  values.update({
    "ADAPTIVE_CRUISE_MAIN_BTN": 1 if main_btn else 0,
    "NORMAL_CRUISE_MAIN_BTN": 0,
  })

  dat = packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)[1]
  values["_CHECKSUM"] = ccnc_cruise_buttons_checksum(dat[1:])

  return packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)
