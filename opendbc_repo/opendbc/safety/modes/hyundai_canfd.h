#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, bus, 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_LKA_STEERING_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  a_can, 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, a_can, 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEERING_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, a_can, 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, a_can, 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, e_can, 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, e_can, 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, e_can, 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
// accel_counter_step: ACCELERATOR's counter step, 2 on cars that send it at 50 Hz (Ioniq 6 facelift)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus, accel_counter_step)                                                      \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .counter_step = (accel_counter_step), .ignore_quality_flag = true}, \
           {0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                 \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},               \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus, accel_counter_step)                                                                        \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus, accel_counter_step)                                                                                   \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus, accel_counter_step)                                                                          \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus, accel_counter_step)                                                                                     \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_CCNC_ALERT_CHECK \
  {.msg = {{0x161, 2, 32, 20U, .max_counter = 0xffU, .ignore_quality_flag = true}}},

static bool hyundai_canfd_alt_buttons = false;
static bool hyundai_canfd_accel_counter_step_2 = false;
static bool hyundai_canfd_angle_steering = false;
static bool hyundai_canfd_angle_ready = false;
static uint32_t hyundai_canfd_angle_ts = 0U;
// ccNC cluster cars (from sunnypilot)
// with LFA steering and camera SCC: openpilot replaces the cluster messages (0x161, 0x162) and the MDPS message going to the camera
// CRUISE_BUTTONS_ALT (0x1aa) is never sent: the car's own 0x1aa is on the same bus, sending it put the Ioniq 6 facelift's E-CAN into bus-off
static bool hyundai_canfd_ccnc = false;
static int hyundai_canfd_stock_cmd = -1;
static int hyundai_canfd_alert_counter = -1;
static uint32_t hyundai_canfd_alert_ts = 0U;
static bool hyundai_canfd_lka_steering_alt = false;

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return hyundai_canfd_lka_steering_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = msg->data[0] | (msg->data[1] << 8);
  return chksum;
}

static HyundaiFwdRule hyundai_canfd_fwd_rules[] = {
  {.addr = 0xCB,  .from_bus = 2, .timeout_us = 200000U, .enabled = &hyundai_canfd_angle_steering},  // LFA_ANGLE
  {.addr = 0x12A, .from_bus = 2, .timeout_us = 200000U},  // LFA
  {.addr = 0x1E0, .from_bus = 2, .timeout_us = 200000U},  // LFAHDA_CLUSTER
  {.addr = 0x161, .from_bus = 2, .timeout_us = 200000U, .enabled = &hyundai_canfd_ccnc},
  {.addr = 0x162, .from_bus = 2, .timeout_us = 200000U, .enabled = &hyundai_canfd_ccnc},
  {.addr = 0x1A0, .from_bus = 2, .timeout_us = 400000U},  // SCC_CONTROL
  {.addr = 0x160, .from_bus = 2, .timeout_us = 400000U},  // ADRV_0x160
  {.addr = 0xEA,  .from_bus = 0, .timeout_us = 200000U},  // MDPS (ccNC)
};
static const unsigned int hyundai_canfd_fwd_count = sizeof(hyundai_canfd_fwd_rules) / sizeof(hyundai_canfd_fwd_rules[0]);

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {

  const unsigned pt_bus = hyundai_canfd_lka_steering ? 1U : 0U;
  const unsigned int scc_bus = hyundai_camera_scc ? 2U : pt_bus;

  if ((msg->bus == 2U) && (msg->addr == 0x161U)) {
    const uint8_t alert = msg->data[16] & 0x3FU;  // ALERTS_1
    const uint8_t counter = hyundai_canfd_get_counter(msg);
    const uint8_t delta = (uint8_t)(counter - hyundai_canfd_alert_counter);
    const uint32_t now = microsecond_timer_get();
    // Ignore duplicate or older alerts across counter wrap. Resync after the RX timeout.
    if ((hyundai_canfd_alert_counter != -1) && ((delta == 0U) || (delta >= 128U)) &&
        (safety_get_ts_elapsed(now, hyundai_canfd_alert_ts) <= 1000000U)) {
      return;
    }
    hyundai_canfd_alert_counter = counter;
    hyundai_canfd_alert_ts = now;
    if ((alert >= 11U) && (alert <= 15U)) {
      hyundai_canfd_stock_cmd = 0x1A0;  // emergency braking
    } else if ((alert >= 21U) && (alert <= 26U)) {
      hyundai_canfd_stock_cmd = 0x12A;  // emergency steering
    } else {
      hyundai_canfd_stock_cmd = -1;
    }
    if (hyundai_canfd_stock_cmd != -1) {
      hyundai_fwd_update(hyundai_canfd_fwd_rules, hyundai_canfd_fwd_count, hyundai_canfd_stock_cmd, false);
    }
  }

  if ((msg->bus == 2U) && (msg->addr == 0xCBU)) {
    // Leave the stock frame in charge during level 1 or emergency steering.
    const uint8_t level2 = msg->data[3] >> 4;
    hyundai_canfd_angle_ready = ((msg->data[3] & 0xFU) <= 1U) && ((level2 == 1U) || (level2 == 2U)) &&
                                ((msg->data[7] & 3U) == 0U) && (msg->data[8] == 0U);
    hyundai_canfd_angle_ts = microsecond_timer_get();
  }

  if (msg->bus == pt_bus) {
    // driver torque
    if (msg->addr == 0xeaU) {
      int torque_driver_new = ((msg->data[11] & 0x1fU) << 8U) | msg->data[10];
      torque_driver_new -= 4095;
      update_sample(&torque_driver, torque_driver_new);

      // MDPS estimated steering angle, the angle request is limited against it
      int angle_meas_new = (msg->data[17] << 8) | msg->data[16];
      angle_meas_new = to_signed(angle_meas_new, 16);
      update_sample(&angle_meas, angle_meas_new);
    }

    // cruise buttons
    const unsigned int button_addr = hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
    if (msg->addr == button_addr) {
      bool main_button = false;
      int cruise_button = 0;
      if (msg->addr == 0x1cfU) {
        cruise_button = msg->data[2] & 0x7U;
        main_button = GET_BIT(msg, 19U);
      } else {
        cruise_button = (msg->data[4] >> 4) & 0x7U;
        main_button = GET_BIT(msg, 34U);
      }
      hyundai_common_cruise_buttons_check(cruise_button, main_button);
    }

    // gas press, different for EV, hybrid, and ICE models
    if ((msg->addr == 0x35U) && hyundai_ev_gas_signal) {
      gas_pressed = msg->data[5] != 0U;
    } else if ((msg->addr == 0x105U) && hyundai_hybrid_gas_signal) {
      gas_pressed = GET_BIT(msg, 103U) || (msg->data[13] != 0U) || GET_BIT(msg, 112U);
    } else if ((msg->addr == 0x100U) && !hyundai_ev_gas_signal && !hyundai_hybrid_gas_signal) {
      gas_pressed = GET_BIT(msg, 176U);
    } else {
    }

    // brake press
    if (msg->addr == 0x175U) {
      brake_pressed = GET_BIT(msg, 81U);
    }

    // vehicle moving
    if (msg->addr == 0xa0U) {
      uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
      uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
      uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
      uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
      vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                       (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);

      // average of all 4 wheel speeds. Conversion: raw * 0.03125 / 3.6 = m/s
      UPDATE_VEHICLE_SPEED((fr + rr + rl + fl) / 4.0 * 0.03125 * KPH_TO_MS);
    }
  }

  if ((msg->bus == scc_bus) && (msg->addr == 0x1a0U)) {
    const int acc_mode = (msg->data[8] >> 4) & 0x7U;
    const bool engaged = (acc_mode == 1) || (acc_mode == 2);
    if (hyundai_longitudinal && hyundai_camera_scc) {
      cruise_engaged_prev = engaged && GET_BIT(msg, 66U);  // MainMode_ACC
    } else {
      hyundai_common_cruise_state_check(engaged);
    }
  }
}

static bool hyundai_canfd_bus2_long(void) {
  return hyundai_camera_scc && hyundai_longitudinal && !hyundai_canfd_lka_steering;
}

static bool hyundai_canfd_rx_before_fwd(const CANPacket_t *msg) {
  // Use the current LFA_ANGLE frame for stock emergency steering takeover.
  return hyundai_canfd_angle_steering && hyundai_canfd_bus2_long() && msg_matches(msg, 0xCBU, 2U, 24U);
}

// Repeat the car's message with only the masked bits taken from the host.
static void hyundai_canfd_repeat(CANPacket_t *tx, const CANPacket_t *rx, const uint8_t *mask) {
  const int len = GET_LEN(rx);
  for (int i = 3; i < len; i++) {
    tx->data[i] = (rx->data[i] & (uint8_t)(~mask[i])) | (tx->data[i] & mask[i]);
  }
  tx->data[2] = rx->data[2] + 1U;

  const uint32_t crc = hyundai_common_canfd_compute_checksum(tx);
  tx->data[0] = crc & 0xFFU;
  tx->data[1] = (crc >> 8) & 0xFFU;
}

static bool hyundai_canfd_tx_after_rx(CANPacket_t *tx, const CANPacket_t *rx) {
  // LKA and LFA icons, lane lines and lane change display
  static const uint8_t CLUSTER_MASK[32] = {[3] = 0xC0U, [4] = 0x01U, [7] = 0x7EU, [8] = 0x03U, [10] = 0x0FU, [11] = 0x3CU,
                                           [12] = 0xF0U, [13] = 0x01U, [15] = 0x3FU, [28] = 0xFFU, [29] = 0x0FU};
  // also the alert, only while it is the first hands on wheel one
  static const uint8_t CLUSTER_HANDS_ON_MASK[32] = {[3] = 0xC0U, [4] = 0x01U, [7] = 0x7EU, [8] = 0x03U, [10] = 0x0FU, [11] = 0x3CU,
                                                    [12] = 0xF0U, [13] = 0x01U, [15] = 0x3FU, [16] = 0xC0U, [17] = 0x07U,
                                                    [28] = 0xFFU, [29] = 0x0FU};
  static const uint8_t BLINKER_MASK[32] = {[3] = 0x60U};
  static const uint8_t BUTTON_MASK[16] = {[10] = 0x07U};
  static const uint8_t DRIVER_BUTTON_MASK[16] = {0U};

  bool ret = false;
  if (hyundai_canfd_lka_steering && hyundai_canfd_ccnc) {
    if (msg_matches(tx, 0x161U, 1U, 32U) && msg_matches(rx, 0x161U, 1U, 32U)) {
      const bool hands_on_alert = ((rx->data[16] & 0xC0U) == 0x40U) && ((rx->data[17] & 0x07U) == 0U);
      hyundai_canfd_repeat(tx, rx, hands_on_alert ? CLUSTER_HANDS_ON_MASK : CLUSTER_MASK);
      ret = true;
    } else if (!hyundai_longitudinal && msg_matches(tx, 0x1EAU, 1U, 32U) && msg_matches(rx, 0x1EAU, 1U, 32U)) {
      hyundai_canfd_repeat(tx, rx, BLINKER_MASK);
      ret = true;
    } else if (!hyundai_longitudinal && msg_matches(tx, 0x10BU, 1U, 16U) && msg_matches(rx, 0x10BU, 1U, 16U)) {
      // the driver's own press has priority
      hyundai_canfd_repeat(tx, rx, (rx->data[10] == 0U) ? BUTTON_MASK : DRIVER_BUTTON_MASK);
      ret = true;
    } else {
      ret = false;
    }
  }
  return ret;
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  const bool angle_bus2 = hyundai_canfd_angle_steering && hyundai_canfd_bus2_long();
  const AngleSteeringLimits HYUNDAI_CANFD_ANGLE_STEERING_LIMITS = {
    .max_angle = 1750,  // 0.1 deg
    .angle_deg_to_can = 10,
    .frequency = 100U,
  };

  // NOTE: based off HYUNDAI_IONIQ_6 to match openpilot
  const AngleSteeringParams HYUNDAI_CANFD_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0008688331243655239,  // calc_slip_factor(VM)
    .steer_ratio = 14.26,
    .wheelbase = 2.97,
  };

  bool tx = true;

  // steering
  const unsigned int steer_addr = (hyundai_canfd_lka_steering && !hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (angle_bus2 && (msg->addr == 0xCBU)) {
    const bool active = msg->data[3] == 0x21U;  // level 1 inactive, level 2 active
    const int angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
    const uint8_t gain = msg->data[6];
    const bool stock_steering = !hyundai_canfd_angle_ready ||
                                (safety_get_ts_elapsed(microsecond_timer_get(), hyundai_canfd_angle_ts) >= 100000U);
    tx = false;
    if (stock_steering) {
      desired_angle_last = SAFETY_CLAMP(angle_meas.values[0], -HYUNDAI_CANFD_ANGLE_STEERING_LIMITS.max_angle,
                                        HYUNDAI_CANFD_ANGLE_STEERING_LIMITS.max_angle);
    } else {
      const bool valid_fields = (active || (msg->data[3] == 0x11U)) && (gain <= 250U) && (active || (gain == 0U)) &&
                                (msg->data[7] == 0U) && (msg->data[8] == 0U) &&
                                (SAFETY_ABS(angle) <= HYUNDAI_CANFD_ANGLE_STEERING_LIMITS.max_angle);
      if (valid_fields) {
        tx = !steer_angle_cmd_checks_vm(angle, active, HYUNDAI_CANFD_ANGLE_STEERING_LIMITS, HYUNDAI_CANFD_ANGLE_STEERING_PARAMS);
      }
    }
  } else if (msg->addr == steer_addr) {
    if (angle_bus2) {
      // Companion LFA must never request torque.
      tx = ((GET_BYTES_LE(msg, 5, 2) >> 1) & 0xFFFU) == 1024U;
    } else if (hyundai_canfd_angle_steering) {
      // LKAS_ANGLE_ACTIVE: 1 is inactive, 2 is active
      const int lkas_angle_active = (msg->data[9] >> 4U) & 0x3U;
      const bool steer_angle_req = lkas_angle_active != 1;

      int desired_angle = (msg->data[11] << 6U) | (msg->data[10] >> 2U);
      desired_angle = to_signed(desired_angle, 14);

      // ADAS_ACIAnglTqRedcGainVal: raw 0-250 valid, 0 while inactive
      const uint8_t gain_raw = msg->data[12];
      bool gain_violation = gain_raw > 250U;
      if (!steer_angle_req && (gain_raw != 0U)) {
        gain_violation = true;
      }

      // the torque request must not be used
      int desired_torque = (((msg->data[6] & 0xFU) << 7U) | (msg->data[5] >> 1U)) - 1024U;
      bool torque_violation = (desired_torque != 0) || GET_BIT(msg, 52U);

      if ((SAFETY_ABS(desired_angle) > HYUNDAI_CANFD_ANGLE_STEERING_LIMITS.max_angle) ||
          steer_angle_cmd_checks_vm(desired_angle, steer_angle_req, HYUNDAI_CANFD_ANGLE_STEERING_LIMITS,
                                    HYUNDAI_CANFD_ANGLE_STEERING_PARAMS) || gain_violation || torque_violation) {
        tx = false;
      }
    } else if (hyundai_canfd_stock_cmd == (int)steer_addr) {
      tx = false;
      desired_torque_last = 0;
      rt_torque_last = 0;
      valid_steer_req_count = 0;
      invalid_steer_req_count = 0;
      ts_torque_check_last = microsecond_timer_get();
      ts_steer_req_mismatch_last = ts_torque_check_last;
    } else {
      int desired_torque = (((msg->data[6] & 0xFU) << 7U) | (msg->data[5] >> 1U)) - 1024U;
      bool steer_req = GET_BIT(msg, 52U);

      if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
        tx = false;
      }
    }
  }

  // cruise buttons check
  if (msg->addr == 0x1cfU) {
    int button = msg->data[2] & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);
    bool is_set = (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && cruise_engaged_prev) || (is_resume && controls_allowed) ||
                   (is_set && controls_allowed && !hyundai_longitudinal);
    if (!allowed) {
      tx = false;
    }
  }

  // blinker request, one side at a time
  if ((msg->addr == 0x1EAU) && hyundai_canfd_ccnc && !hyundai_longitudinal) {
    if (!controls_allowed || ((msg->data[3] & 0x60U) == 0x60U)) {
      tx = false;
    }
  }

  if (msg->addr == 0x10BU) {
    const int button = msg->data[10];
    const bool allowed = hyundai_canfd_alt_buttons && controls_allowed && cruise_engaged_prev && !hyundai_longitudinal &&
                         ((button == HYUNDAI_BTN_RESUME) || (button == HYUNDAI_BTN_SET));
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (((msg->addr == 0x730U) && hyundai_canfd_lka_steering) || ((msg->addr == 0x7D0U) && !hyundai_camera_scc)) {
    if ((GET_BYTES_LE(msg, 0, 4) != 0x00803E02U) || (GET_BYTES_LE(msg, 4, 4) != 0x0U)) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_val = (((msg->data[17] & 0x7U) << 8) | msg->data[16]) - 1023U;
    int desired_accel_raw = ((msg->data[18] << 4) | (msg->data[17] >> 4)) - 1023U;

    if (hyundai_longitudinal) {
      tx = !longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS) &&
           !longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
    } else {
      tx = (desired_accel_raw == 0) && (desired_accel_val == 0);
    }
  }

  if (msg->addr == hyundai_canfd_stock_cmd) {
    tx = false;
  }

  if (hyundai_canfd_bus2_long()) {
    hyundai_fwd_update(hyundai_canfd_fwd_rules, hyundai_canfd_fwd_count, msg->addr, tx);
  }
  return tx;
}

static bool hyundai_canfd_fwd_hook(int bus_num, int addr) {
  if (!hyundai_canfd_bus2_long()) {
    return false;
  }
  if ((bus_num == 2) && (addr == 0xCB) && hyundai_canfd_angle_steering && !hyundai_canfd_angle_ready) {
    // After stock takeover, only a new accepted command can block LFA_ANGLE again.
    hyundai_fwd_update(hyundai_canfd_fwd_rules, hyundai_canfd_fwd_count, addr, false);
    return false;
  }
  return hyundai_fwd_blocked(hyundai_canfd_fwd_rules, hyundai_canfd_fwd_count, bus_num, addr);
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const int HYUNDAI_PARAM_CANFD_LKA_STEERING_ALT = 128;
  const int HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const int HYUNDAI_PARAM_CANFD_ACCEL_COUNTER_STEP_2 = 2048;
  const int HYUNDAI_PARAM_CANFD_ANGLE_STEERING = 1024;
  const int HYUNDAI_PARAM_CANFD_CCNC = 4096;

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_ALT_COMMON_TX_MSGS(0, 1)
  };

#define HYUNDAI_CANFD_LKA_STEERING_CCNC_TX_MSGS \
    {0x161, 1, 32, .check_relay = false},  /* CCNC_0x161 */ \
    {0x1EA, 1, 32, .check_relay = false},  /* ADRV_0x1ea, blinker request */ \
    {0x10B, 1, 16, .check_relay = false},  /* LFA_BUTTON_ALT, cruise buttons */

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_CCNC_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LKA_STEERING_CCNC_TX_MSGS
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_ALT_CCNC_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_ALT_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LKA_STEERING_CCNC_TX_MSGS
  };

#define HYUNDAI_CANFD_LKA_LONG_COMMON_TX_MSGS \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true) \
    {0x51,  0, 32, .check_relay = false},  /* ADRV_0x51 */ \
    {0x730, 1,  8, .check_relay = false},  /* tester present for ADAS ECU disable */ \
    {0x160, 1, 16, .check_relay = false},  /* ADRV_0x160 */ \
    {0x1EA, 1, 32, .check_relay = false},  /* ADRV_0x1ea */ \
    {0x200, 1,  8, .check_relay = false},  /* ADRV_0x200 */ \
    {0x345, 1,  8, .check_relay = false},  /* ADRV_0x345 */ \
    {0x1DA, 1, 32, .check_relay = false},  /* ADRV_0x1da */

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LKA_LONG_COMMON_TX_MSGS
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEERING_ALT_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEERING_ALT_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LKA_LONG_COMMON_TX_MSGS
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true}, // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  hyundai_common_init(param);

  gen_crc_lookup_table_16(0x1021, hyundai_canfd_crc_lut);
  hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  hyundai_canfd_lka_steering_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEERING_ALT);
  hyundai_canfd_accel_counter_step_2 = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ACCEL_COUNTER_STEP_2);
  hyundai_canfd_angle_steering = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ANGLE_STEERING);
  hyundai_canfd_angle_ready = false;
  hyundai_canfd_ccnc = GET_FLAG(param, HYUNDAI_PARAM_CANFD_CCNC);
  hyundai_canfd_stock_cmd = -1;
  hyundai_canfd_alert_counter = -1;

  safety_config ret;
  if (hyundai_longitudinal) {
    if (hyundai_canfd_lka_steering) {
      static RxCheck hyundai_canfd_lka_steering_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1, 1U)
      };

      static RxCheck hyundai_canfd_lka_steering_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1, 1U)
      };

      // Ioniq 6 facelift: no CRUISE_BUTTONS (0x1cf), ACCELERATOR counter goes up by 2
      static RxCheck hyundai_canfd_lka_steering_alt_buttons_accel_step_2_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1, 2U)
      };

      if (hyundai_canfd_alt_buttons && hyundai_canfd_accel_counter_step_2) {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_alt_buttons_accel_step_2_long_rx_checks, ret);
      } else if (hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_long_rx_checks, ret);
      }

      if (hyundai_canfd_lka_steering_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_ALT_LONG_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_LONG_TX_MSGS, ret);
      }

    } else {
      // Longitudinal checks for LFA steering
      static RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0, 1U)
      };

      static RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0, 1U)
      };

      static CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
        {0xCB, 0, 24, .check_relay = true},  // optional angle request, keep last
      };

      // ccNC: forward stock cruise buttons, replace cluster messages and MDPS, no ADRV_0x160
      static CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
        HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
        HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
        {0xCB,  0, 24, .check_relay = true},  // optional angle request, keep last
      };

      if (hyundai_camera_scc) {
        if (hyundai_canfd_ccnc) {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
        } else {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
        }

        if (!hyundai_canfd_angle_steering) {
          ret.tx_msgs_len--;
        }
        hyundai_fwd_reset(hyundai_canfd_fwd_rules, hyundai_canfd_fwd_count);
        // Keep relay checks, but let the forwarding hook handle these messages.
        CanMsg *msgs = hyundai_canfd_ccnc ? hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs :
                                             hyundai_canfd_lfa_steering_camera_scc_tx_msgs;
        for (int i = 0; i < ret.tx_msgs_len; i++) {
          msgs[i].disable_static_blocking = msgs[i].check_relay;
        }
      } else {
        if (hyundai_canfd_alt_buttons) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
        }
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }

  } else {
    if (hyundai_canfd_lka_steering) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      // Cars without CRUISE_BUTTONS (0x1cf) are tracked with the alt buttons message. The Ioniq 6 facelift also has the ACCELERATOR counter going up by 2
      static RxCheck hyundai_canfd_lka_steering_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1, 1U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static RxCheck hyundai_canfd_lka_steering_alt_buttons_accel_step_2_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1, 2U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      // no CRUISE_BUTTONS (0x1cf), ACCELERATOR counter goes up by 1
      static RxCheck hyundai_canfd_lka_steering_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1, 1U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      if (hyundai_canfd_alt_buttons && hyundai_canfd_accel_counter_step_2) {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_alt_buttons_accel_step_2_rx_checks, ret);
      } else if (hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_lka_steering_rx_checks, ret);
      }

      if (hyundai_canfd_lka_steering_alt && hyundai_canfd_ccnc) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_ALT_CCNC_MSGS, ret);
      } else if (hyundai_canfd_ccnc) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_CCNC_MSGS, ret);
      } else if (hyundai_canfd_lka_steering_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_ALT_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEERING_TX_MSGS, ret);
      }

    } else if (!hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0, 1U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0, 1U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
      }

    } else {
      static CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      // ccNC: cluster messages and MDPS to the camera are replaced
      static CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
      };

      if (hyundai_canfd_ccnc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      }
    }
  }

  // HDA1 uses stock SCC state on bus 2 even with openpilot longitudinal control.
  if (hyundai_camera_scc && !hyundai_canfd_lka_steering) {
    static RxCheck hyundai_canfd_rx_checks[] = {
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0, 1U)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      HYUNDAI_CANFD_CCNC_ALERT_CHECK
    };
    static RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
      HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0, 1U)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      HYUNDAI_CANFD_CCNC_ALERT_CHECK
    };
    if (hyundai_canfd_angle_steering && hyundai_canfd_bus2_long()) {
      static RxCheck angle_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0, 2U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
        {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},
        HYUNDAI_CANFD_CCNC_ALERT_CHECK
      };
      static RxCheck angle_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0, 2U)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
        {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},
        HYUNDAI_CANFD_CCNC_ALERT_CHECK
      };
      if (hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(angle_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(angle_rx_checks, ret);
      }
    } else if (hyundai_canfd_alt_buttons) {
      SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
    } else {
      SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
    }
    if (!hyundai_canfd_ccnc || !hyundai_canfd_bus2_long()) {
      ret.rx_checks_len--;  // CCNC_0x161 is the last check in each bus 2 configuration.
    }
  }

  return ret;
}

const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .fwd = hyundai_canfd_fwd_hook,
  .rx_before_fwd = hyundai_canfd_rx_before_fwd,
  .tx_after_rx = hyundai_canfd_tx_after_rx,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};
