from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.neokii.cruise_state_manager import CruiseStateManager
from opendbc.car.hyundai.values import HyundaiExFlags


ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125
LCA_BLINKER_END_FRAMES = 200

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)
    self.mdps_error_cnt = 0
    self.cruise_unavail_cnt = 0

    self.lfa_toggle_pressed = False
    self.long_enabled = False
    self.long_press_nanos = None

    # Cache the camera's cluster messages and the original MDPS message for ccNC.
    self.ccnc_161 = {}
    self.ccnc_162 = {}
    self.ccnc_mdps = {}
    self.stock_steering = False

    self.stock_0x161 = None
    self.stock_0x1ea_updated = False
    self.lca_blinker = False
    self.lca_blinker_frames = 0
    self.stock_0x10b = None
    self.ecan_tx = False
    self.ecan_fault = False

  def lat_main_inputs(self, ret: structs.CarState) -> tuple[bool | None, bool]:
    if self.CP.flags & HyundaiFlags.CANFD:
      # On CAN FD, only the LFA button toggles steering. There is no main signal.
      if self.CP.openpilotLongitudinalControl and self.lfa_toggle_pressed:
        ret.buttonEnable = not self.out.exState.latMain
      return None, self.lfa_toggle_pressed
    # On classic CAN, follow cruiseState.available from SCC11 main or TCS13 ACCEnable.
    # CruiseStateManager supplies it when CruiseStateControl is enabled.
    return super().lat_main_inputs(ret)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.sccBus == 2 else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    ######
    cluSpeed = cp.vl["CLU11"]["CF_Clu_Vanz"]
    decimal = cp.vl["CLU11"]["CF_Clu_VanzDecimal"]
    if 0. < decimal < 0.5:
      cluSpeed += decimal

    vEgoClu = cluSpeed * speed_conv
    ret.vEgoCluster, _ = self.update_clu_speed_kf(vEgoClu)

    ret.exState.vCluRatio = (ret.vEgo / ret.vEgoCluster) if (ret.vEgoCluster > 3. and ret.vEgo > 3.) else 1.0
    #####

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl and self.CP.sccBus == 0:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv
      ret.cruiseState.leadDistanceBars = cp_cruise.vl["SCC11"]["TauGapSet"]

    # TODO: Find brake pressure
    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.exState.aBasis = cp.vl["TCS13"]["aBasis"]
    ret.exState.aBasisValid = abs(ret.exState.aBasis) < 5.
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.sccBus == 2:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # ------------------------------------------------------------------------
    # custom

    ret.blockPcmEnable = False

    self.cruise_unavail_cnt += 1 if cp.vl["TCS13"]["CF_VSM_Avail"] != 1 and cp.vl["TCS13"]["ACCEnable"] != 0 else -self.cruise_unavail_cnt
    self.brake_error = self.cruise_unavail_cnt > 100

    self.mdps12 = copy.copy(cp.vl["MDPS12"])
    self.scc11 = copy.copy(cp_cruise.vl["SCC11"]) if "SCC11" in cp_cruise.vl else None
    self.scc12 = copy.copy(cp_cruise.vl["SCC12"]) if "SCC12" in cp_cruise.vl else None
    self.scc13 = copy.copy(cp_cruise.vl["SCC13"]) if self.CP.exFlags & HyundaiExFlags.SCC13 else None
    self.scc14 = copy.copy(cp_cruise.vl["SCC14"]) if self.CP.exFlags & HyundaiExFlags.SCC14 else None

    if not ret.standstill and cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0:
      self.mdps_error_cnt += 1
    else:
      self.mdps_error_cnt = 0

    ret.steerFaultTemporary = self.mdps_error_cnt > 50

    ret.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"] or ret.brakePressed)

    if self.scc11 is not None and "ACC_ObjDist" in self.scc11:
      self.lead_distance = self.scc11["ACC_ObjDist"]
    else:
      self.lead_distance = -1

    if self.scc12 is not None and "aReqValue" in self.scc12:
      ret.exState.aReqValue = self.scc12["aReqValue"]

    if self.CP.exFlags & HyundaiExFlags.TPMS:
      tpms = ret.exState.tpms
      tpms.enabled = True
      tpms_unit = cp.vl["TPMS11"]["UNIT"] * 0.725 if int(cp.vl["TPMS11"]["UNIT"]) > 0 else 1.
      tpms.fl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FL"]
      tpms.fr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FR"]
      tpms.rl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RL"]
      tpms.rr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RR"]

    if self.CP.exFlags & HyundaiExFlags.AUTOHOLD:
      ret.exState.autoHold = cp.vl["ESP11"]["AVH_STAT"]

    if self.CP.exFlags & HyundaiExFlags.NAVI:
      ret.exState.navSpeedLimit = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]

    if self.CP.openpilotLongitudinalControl and CruiseStateManager.instance().cruise_state_control:
      available = ret.cruiseState.available if self.CP.sccBus == 2 else -1
      CruiseStateManager.instance().update(ret, self.main_buttons, self.cruise_buttons, BUTTONS_DICT, available)

    return ret

  def update_buttons_0x10b(self, cp):
    msg, msgs = cp.vl["LFA_BUTTON_ALT"], cp.vl_all["LFA_BUTTON_ALT"]
    if any(msgs["CRUISE_BUTTONS"]) or any(msgs["ADAPTIVE_CRUISE_MAIN_BTN"]):
      self.cruise_btns_msg_canfd = "LFA_BUTTON_ALT"

    pressed = any(msg[s] for s in ("CRUISE_BUTTONS", "ADAPTIVE_CRUISE_MAIN_BTN", "NEW_SIGNAL_1", "LFA_BTN"))
    ready = self.cruise_btns_msg_canfd == "LFA_BUTTON_ALT" and msgs["COUNTER_ALT"] and not pressed
    self.stock_0x10b = copy.copy(msg) if ready else None

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    if self.CP.flags & HyundaiFlags.CANFD_ALT_DOORS_BLINKERS:
      ret.doorOpen = cp.vl["DOORS_ALT"]["DRIVER_DOOR_OPEN"] == 1
      ret.seatbeltUnlatched = cp.vl["SEATBELTS_ALT"]["DRIVER_SEATBELT_LATCHED"] == 0
    else:
      ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["STEERING_COL_TORQUE"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["STEERING_OUT_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["LKA_FAULT"] != 0
    if self.CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      # the panda limits the angle request against this angle
      ret.steeringAngleDeg = cp.vl["MDPS"]["STEERING_ANGLE_2"]
      ret.steerFaultTemporary = ret.steerFaultTemporary or cp.vl["MDPS"]["MDPS_ADAS_AciFltSig_Lv2"] != 0

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    blinkers_msg = "BLINKERS"
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.flags & HyundaiFlags.CANFD_ALT_DOORS_BLINKERS:
      blinkers_msg = "BLINKERS_ALT"
    elif self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN or self.CP.exFlags & (HyundaiExFlags.CCNC | HyundaiExFlags.CCNC_LKA_ALT_BUTTONS):
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl[blinkers_msg][left_blinker_sig],
                                                                      cp.vl[blinkers_msg][right_blinker_sig])
    # The lamp stays on for a moment after the blinker request ends. It isn't the driver asking for another lane change.
    if self.lca_blinker or (self.lca_blinker_frames and any(cp.vl["ADRV_0x1ea"][s] for s in ("LCA_LEFT_BLINKER", "LCA_RIGHT_BLINKER"))):
      self.lca_blinker_frames = LCA_BLINKER_END_FRAMES
    elif self.lca_blinker_frames:
      self.lca_blinker_frames = self.lca_blinker_frames - 1 if ret.leftBlinker or ret.rightBlinker else 0
    if self.lca_blinker_frames and not self.lca_blinker:
      ret.leftBlinker = ret.rightBlinker = False
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      bsm = cp.vl["BLINDSPOTS_REAR_CORNERS"]
      alt = self.CP.exFlags & HyundaiExFlags.CCNC_LKA_STEERING
      ret.leftBlindspot = bsm["FL_INDICATOR"] != 0 or bool(alt and bsm["FL_INDICATOR_ALT"])
      ret.rightBlindspot = bsm["FR_INDICATOR"] != 0 or bool(alt and bsm["FR_INDICATOR_ALT"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl and self.CP.sccBus == 0:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.standstill = False
    else:
      scc = (cp_cam if self.CP.sccBus == 2 else cp).vl["SCC_CONTROL"]
      ret.cruiseState.enabled = scc["ACCMode"] in (1, 2)
      if self.CP.sccBus == 2:
        ret.cruiseState.available = ret.cruiseState.available and scc["MainMode_ACC"] == 1
        # Wait for stock SCC to re-engage so a stale ACCMode cannot resume control after cancellation.
        prev_enabled = self.cruise_info.get("ACCMode") in (1, 2)
        for acc_mode in cp_cam.vl_all["SCC_CONTROL"]["ACCMode"]:
          enabled = acc_mode in (1, 2)
          if not enabled or not prev_enabled:
            self.long_enabled = enabled
          prev_enabled = enabled
      ret.cruiseState.standstill = scc["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = scc["VSetDis"] * speed_factor
      gap = int(scc["DISTANCE_SETTING"])
      if gap > 5:
        gap -= 5
      ret.cruiseState.leadDistanceBars = gap if ret.cruiseState.enabled and 1 <= gap <= 4 else 0
      self.cruise_info = copy.copy(scc)

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    if self.CP.exFlags & HyundaiExFlags.CANFD_BUTTONS_0x10B:
      self.update_buttons_0x10b(cp)
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    if self.CP.flags & HyundaiFlags.CANFD_ALT_LFA_BUTTON or self.cruise_btns_msg_canfd == "LFA_BUTTON_ALT":
      self.lda_button = cp.vl["LFA_BUTTON_ALT"]["LFA_BTN"]
    else:
      self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    if self.cruise_btns_msg_canfd != "LFA_BUTTON_ALT":
      self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    # On CAN FD, the LFA button toggles MADS steering independently of cruise main. See lat_main_inputs.
    self.lfa_toggle_pressed = prev_lda_button != 1 and self.lda_button == 1

    if self.CP.openpilotLongitudinalControl:
      # Ignore SET/RES releases after a receive gap beyond the one-second safety timeout.
      button_time = cp.ts_nanos[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]
      brake_time = cp.ts_nanos["TCS"]["DriverBraking"]
      oldest = min(button_time, brake_time)
      if self.long_press_nanos is not None:
        oldest = min(oldest, self.long_press_nanos)
      button = self.cruise_buttons[-1]
      if self.CP.sccBus == 0 and button != Buttons.NONE and (button != prev_cruise_buttons or self.long_press_nanos is not None):
        self.long_press_nanos = button_time if button in (Buttons.SET_DECEL, Buttons.RES_ACCEL) else None
      cancel = ((self.CP.sccBus == 0 and Buttons.CANCEL in cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]) or
                cp.last_nonempty_nanos - oldest > 1_000_000_000 or
                not ret.cruiseState.available or any(cp.vl_all["TCS"]["ACCEnable"]))
      prev_brake = self.out.brakePressed
      for brake in cp.vl_all["TCS"]["DriverBraking"] or (ret.brakePressed,):
        if brake and (not prev_brake or not ret.standstill):
          cancel = True
          break
        prev_brake = brake
      if self.CP.sccBus == 2 and (ret.brakePressed or cp_cam.bus_timeout or
                                  max(cp.last_nonempty_nanos, cp_cam.last_nonempty_nanos) - cp_cam.ts_nanos["SCC_CONTROL"]["ACCMode"] > 200_000_000):
        cancel = True
      if cancel or self.lfa_toggle_pressed:
        self.long_enabled = False
        self.long_press_nanos = None
      ret.cruiseState.enabled = self.long_enabled

    ret.blockPcmEnable = not self.recent_button_interaction()

    # Save the original ccNC cluster and camera-bound MDPS messages for replacement, as in sunnypilot.
    if self.CP.exFlags & HyundaiExFlags.CCNC:
      self.ccnc_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.ccnc_162 = copy.copy(cp_cam.vl["CCNC_0x162"])
      self.ccnc_mdps = copy.copy(cp.vl["MDPS"])

    if self.CP.exFlags & HyundaiExFlags.CCNC_LKA_STEERING:
      self.stock_0x161 = copy.copy(cp.vl["CCNC_0x161"]) if cp.vl_all["CCNC_0x161"]["COUNTER"] else None
      self.stock_0x1ea_updated = len(cp.vl_all["ADRV_0x1ea"]["COUNTER"]) > 0
      self.stock_lca_states = [cp.vl["ADRV_0x1ea"][s] for s in ("LCA_LEFT_STATE", "LCA_RIGHT_STATE")]

    self.stock_steering = False
    if self.CP.sccBus == 2 and self.CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      lfa_angle = cp_cam.vl["LFA_ANGLE"]
      self.stock_steering = not (lfa_angle["ADAS_ActvACISta"] <= 1 and lfa_angle["ADAS_ActvACILvl2Sta"] in (1, 2) and
                                 lfa_angle["FCA_ESA_ActvSta"] == 0 and lfa_angle["FCA_ESA_TqBstGainVal"] == 0)
    elif self.CP.exFlags & HyundaiExFlags.CCNC:
      self.stock_steering = 21 <= self.ccnc_161.get("ALERTS_1", 0) <= 26

    # ------------------------------------------------------------------------
    # custom messages

    ret.blockPcmEnable = False

    # neokii, kisapilot - it's not certain yet
    ret.brakeLights = ret.brakePressed or bool(cp.vl["TCS"]["BRAKE_LIGHT"]) or bool(cp.vl["BRAKE"]["BRAKE_LIGHT"]) or bool(cp.vl["ESP_STATUS"]["AUTO_HOLD"])

    # from kisapilot - NO TPMS messages on HDA2
    if self.CP.exFlags & HyundaiExFlags.TPMS:
      tpms = ret.exState.tpms
      tpms.enabled = True
      tpms_unit = cp.vl["TPMS"]["UNIT"] * 0.725 if int(cp.vl["TPMS"]["UNIT"]) > 0 else 1.
      tpms.fl = tpms_unit * cp.vl["TPMS"]["PRESSURE_FL"]
      tpms.fr = tpms_unit * cp.vl["TPMS"]["PRESSURE_FR"]
      tpms.rl = tpms_unit * cp.vl["TPMS"]["PRESSURE_RL"]
      tpms.rr = tpms_unit * cp.vl["TPMS"]["PRESSURE_RR"]

    ret.exState.autoHold = cp.vl["ESP_STATUS"]["AUTO_HOLD"] if not ret.cruiseState.enabled else 0
    ret.brakeHoldActive = ret.exState.autoHold == 1 or (ret.cruiseState.enabled and ret.cruiseState.standstill)
    if self.CP.sccBus == 2:
      ret.cruiseState.standstill = False  # On HDA1 bus 2, use SCC standstill only for brake hold.

    # TODO
    #CruiseStateManager.instance().update(ret, self.main_buttons, self.cruise_buttons, BUTTONS_DICT,
    #        cruise_state_control=self.CP.openpilotLongitudinalControl and CruiseStateManager.instance().cruise_state_control)

    return ret

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    msgs += [
      ("BRAKE", math.nan),
      ("ESP_STATUS", math.nan),
      ("TPMS", math.nan),
    ]
    if CP.exFlags & HyundaiExFlags.CCNC_LKA_STEERING:
      msgs += [("CCNC_0x161", math.nan), ("ADRV_0x1ea", math.nan)]
    if CP.exFlags & HyundaiExFlags.CANFD_BUTTONS_0x10B:
      msgs.append(("LFA_BUTTON_ALT", math.nan))
    counter_steps = {}
    if CP.flags & HyundaiFlags.CANFD_ACCEL_COUNTER_STEP_2:
      counter_steps = {"ACCELERATOR": 2, "MANUAL_SPEED_LIMIT_ASSIST": 2}
    cam_msgs = [("SCC_CONTROL", 50)] if CP.sccBus == 2 else []
    if CP.sccBus == 2 and CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING:
      cam_msgs.append(("LFA_ANGLE", 100))
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN, counter_steps),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CanBus(CP).CAM),
    }

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [("TPMS11", math.nan)], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
