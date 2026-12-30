#ifndef SAFETY_MODES_MG_H
#define SAFETY_MODES_MG_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/longitudinal.h"

static uint32_t mg_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum = msg->data[7];
  if (msg->addr == 0x1ecU) {
    checksum = GET_BYTES_BE(msg, 2, 2) & 0x7FFFU;
  }
  return checksum;
}

static uint32_t mg_compute_checksum(const CANPacket_t *msg) {
  // CRC-8 lookup table for poly 0x1D (SAE J1850)
  // generated with: python3 -c 'f=lambda c:[c:=((c<<1)^0x1D)&0xFF if c&0x80 else (c<<1)&0xFF for _ in range(8)][-1];print(",\n".join("    "+", ".join(f"0x{f(i):02X}U" for i in range(r,r+16)) for r in range(0,256,16)))'
  static const uint8_t mg_crc_lut[256] = {
    0x00U, 0x1DU, 0x3AU, 0x27U, 0x74U, 0x69U, 0x4EU, 0x53U, 0xE8U, 0xF5U, 0xD2U, 0xCFU, 0x9CU, 0x81U, 0xA6U, 0xBBU,
    0xCDU, 0xD0U, 0xF7U, 0xEAU, 0xB9U, 0xA4U, 0x83U, 0x9EU, 0x25U, 0x38U, 0x1FU, 0x02U, 0x51U, 0x4CU, 0x6BU, 0x76U,
    0x87U, 0x9AU, 0xBDU, 0xA0U, 0xF3U, 0xEEU, 0xC9U, 0xD4U, 0x6FU, 0x72U, 0x55U, 0x48U, 0x1BU, 0x06U, 0x21U, 0x3CU,
    0x4AU, 0x57U, 0x70U, 0x6DU, 0x3EU, 0x23U, 0x04U, 0x19U, 0xA2U, 0xBFU, 0x98U, 0x85U, 0xD6U, 0xCBU, 0xECU, 0xF1U,
    0x13U, 0x0EU, 0x29U, 0x34U, 0x67U, 0x7AU, 0x5DU, 0x40U, 0xFBU, 0xE6U, 0xC1U, 0xDCU, 0x8FU, 0x92U, 0xB5U, 0xA8U,
    0xDEU, 0xC3U, 0xE4U, 0xF9U, 0xAAU, 0xB7U, 0x90U, 0x8DU, 0x36U, 0x2BU, 0x0CU, 0x11U, 0x42U, 0x5FU, 0x78U, 0x65U,
    0x94U, 0x89U, 0xAEU, 0xB3U, 0xE0U, 0xFDU, 0xDAU, 0xC7U, 0x7CU, 0x61U, 0x46U, 0x5BU, 0x08U, 0x15U, 0x32U, 0x2FU,
    0x59U, 0x44U, 0x63U, 0x7EU, 0x2DU, 0x30U, 0x17U, 0x0AU, 0xB1U, 0xACU, 0x8BU, 0x96U, 0xC5U, 0xD8U, 0xFFU, 0xE2U,
    0x26U, 0x3BU, 0x1CU, 0x01U, 0x52U, 0x4FU, 0x68U, 0x75U, 0xCEU, 0xD3U, 0xF4U, 0xE9U, 0xBAU, 0xA7U, 0x80U, 0x9DU,
    0xEBU, 0xF6U, 0xD1U, 0xCCU, 0x9FU, 0x82U, 0xA5U, 0xB8U, 0x03U, 0x1EU, 0x39U, 0x24U, 0x77U, 0x6AU, 0x4DU, 0x50U,
    0xA1U, 0xBCU, 0x9BU, 0x86U, 0xD5U, 0xC8U, 0xEFU, 0xF2U, 0x49U, 0x54U, 0x73U, 0x6EU, 0x3DU, 0x20U, 0x07U, 0x1AU,
    0x6CU, 0x71U, 0x56U, 0x4BU, 0x18U, 0x05U, 0x22U, 0x3FU, 0x84U, 0x99U, 0xBEU, 0xA3U, 0xF0U, 0xEDU, 0xCAU, 0xD7U,
    0x35U, 0x28U, 0x0FU, 0x12U, 0x41U, 0x5CU, 0x7BU, 0x66U, 0xDDU, 0xC0U, 0xE7U, 0xFAU, 0xA9U, 0xB4U, 0x93U, 0x8EU,
    0xF8U, 0xE5U, 0xC2U, 0xDFU, 0x8CU, 0x91U, 0xB6U, 0xABU, 0x10U, 0x0DU, 0x2AU, 0x37U, 0x64U, 0x79U, 0x5EU, 0x43U,
    0xB2U, 0xAFU, 0x88U, 0x95U, 0xC6U, 0xDBU, 0xFCU, 0xE1U, 0x5AU, 0x47U, 0x60U, 0x7DU, 0x2EU, 0x33U, 0x14U, 0x09U,
    0x7FU, 0x62U, 0x45U, 0x58U, 0x0BU, 0x16U, 0x31U, 0x2CU, 0x97U, 0x8AU, 0xADU, 0xB0U, 0xE3U, 0xFEU, 0xD9U, 0xC4U
  };
  uint32_t checksum;
  if ((msg->addr == 0xc9U) || (msg->addr == 0xafU)) {
    // MG HS ECM gas and HCU brake switch frames: byte 7 is the XOR of bytes 0-6 (the EVs don't check 0xAF's)
    checksum = 0U;
    for (int i = 0; i < 7; i++) {
      checksum ^= msg->data[i];
    }
  } else if (msg->addr == 0x1ecU) {
    uint32_t torque = GET_BYTES_BE(msg, 0, 2) & 0x7FFU;
    uint32_t valid = ((uint32_t)msg->data[0] >> 3) & 1U;
    uint32_t status = ((uint32_t)msg->data[6] >> 4) & 0x7U;
    uint32_t counter = (uint32_t)msg->data[0] >> 4;
    checksum = (0U - ((torque << 1) + (status << 12) + valid + counter)) & 0x7FFFU;
  } else {
    checksum = 0xFFU;
    for (int i = 0; i < 7; i++) {
      checksum ^= msg->data[i];
      checksum = mg_crc_lut[checksum];
    }
    checksum ^= 0xFFU;
  }
  return checksum;
}

static uint8_t mg_get_counter(const CANPacket_t *msg) {
  uint8_t counter = 0U;
  if (msg->addr == 0x23cU) {
    counter = (msg->data[4] >> 4) & 0xFU;
  }
  if (msg->addr == 0x1ecU) {
    counter = (msg->data[0] >> 4) & 0xFU;
  }
  if (msg->addr == 0x242U) {
    counter = (msg->data[0] >> 3) & 0xFU;
  }
  if (msg->addr == 0x1b6U) {
    counter = msg->data[6] & 0xFU;
  }
  if (msg->addr == 0xAFU) {
    counter = msg->data[5] >> 4U;
  }
  if (msg->addr == 0x214U) {
    counter = (msg->data[0] >> 1) & 0x3U;
  }
  return counter;
}


static void mg_rx_hook(const CANPacket_t *msg) {
  // Vehicle speed (VehSpdAvgHSC2, 0.015625 km/h per bit): the MG HS torque limit depends on it
  if (msg_matches(msg, 0x23cU, 0U)) {
    uint32_t speed = GET_BYTES_BE(msg, 2, 2) & 0x7FFFU;
    safety.vehicle_moving = speed != 0U;
    UPDATE_VEHICLE_SPEED((float)speed * 0.015625f * KPH_TO_MS);
  }

  // Gas pressed
  if (safety_setup.mg_non_ev) {
    if (msg_matches(msg, 0xc9U, 0U)) {
      // Tester_HSC2_ECM_FrP00 AccelActuPosHSC2
      safety.gas_pressed = msg->data[4] != 0U;
    }
  } else {
    if (msg_matches(msg, 0xafU, 0U)) {
      safety.gas_pressed = msg->data[0] != 0U;
    }
  }

  // Driver torque
  if (msg_matches(msg, 0x1ecU, 0U)) {
    int torque_driver_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x7FFU, 1024);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // Brake pressed
  if (safety_setup.mg_non_ev) {
    if (msg_matches(msg, 0x214U, 0U)) {
      // SCS_HSC2_FrP09 BrkPdlDrvrAppdPrsHSC2, 75 kPa per bit; pressed above 100 kPa
      safety.mg_brake_pressure = msg->data[1] > 1U;
    }
    if (safety.mg_phev && msg_matches(msg, 0xafU, 0U)) {
      // GW_HSC2_HCU_FrP00 EPTBrkPdlDscrtInptStsHSC2: brake switch, closes with a light touch (MG HS PHEV only)
      safety.mg_brake_switch = GET_BIT(msg, 31U);
    }
    safety.brake_pressed = safety.mg_brake_switch || safety.mg_brake_pressure;
  } else {
    if (msg_matches(msg, 0x1b6U, 0U)) {
      safety.brake_pressed = GET_BIT(msg, 10U);
    }
  }

  // Cruise state. With openpilot longitudinal the radar is silenced and 0x242 is our own frame,
  // so engagement comes from the gateway SET/RES switches instead.
  if (!safety_setup.mg_longitudinal && msg_matches(msg, 0x242U, 0U)) {
    uint8_t cruise_state = (msg->data[5] & 0x38U) >> 3;
    bool cruise_engaged = (cruise_state == 2U) ||  // Active
                          (cruise_state == 3U);    // Override
    if (safety_setup.mg_non_ev) {
      // MG HS: ACC stays engaged while stopped behind a lead (keep in sync with carstate)
      cruise_engaged = cruise_engaged ||
                       (cruise_state == 5U) ||     // Standstill Active
                       (cruise_state == 6U);       // Standstill Wait
    }
    pcm_cruise_check(cruise_engaged);
  }

  if (safety_setup.mg_longitudinal && msg_matches(msg, 0x1e1U, 0U)) {
    // byte 0: Set bit 4, Rsm bit 5, Cancel bit 7. Engage on the falling edge, matching buttonEnable.
    bool set_button = (msg->data[0] & 0x10U) != 0U;
    bool resume_button = (msg->data[0] & 0x20U) != 0U;
    bool cancel_button = (msg->data[0] & 0x80U) != 0U;
    bool set_released = safety_setup.mg_set_button_prev && !set_button;
    bool resume_released = safety_setup.mg_resume_button_prev && !resume_button;
    if (set_released || resume_released) {
      enter_controls();
    }
    if (cancel_button) {
      exit_controls();
    }
    safety_setup.mg_set_button_prev = set_button;
    safety_setup.mg_resume_button_prev = resume_button;
    safety.cruise_engaged_prev = safety.controls_allowed;
  }
}

static bool mg_fwd_hook(int bus_num, int addr) {
  // 0x16C is not in the DBC, so the RX hook never sees it. Forwarding still sees
  // the stock frame on bus 0. Route 165 showed a second transmitter causes bus-off.
  if (safety_setup.mg_longitudinal && (bus_num == 0) && (addr == 0x16C)) {
    safety.mg_power_rx_ts = safety_ts;
    safety.mg_power_rx_seen = true;
  }

  // MG HS/ZS: replace the stock camera's HUD frame while the controller is alive.
  // If the HUD stops (even when steering is still alive), forward the camera's fresh HUD so the car keeps receiving it.
  // When controls are not allowed, always forward the stock frame so warnings are not lost during transitions or at init.
  bool block = safety_setup.mg_non_ev && (bus_num == 2U) && (addr == 0x167U);
  if (safety_setup.mg_longitudinal && (bus_num == 2U) && ((addr == 0x242) || (addr == 0x244) || (addr == 0x246))) {
    return true;
  }
  if (block) {
    if (!safety.controls_allowed) {
      block = false;
    } else {
      uint32_t elapsed_hud = safety_get_ts_elapsed(safety_ts, safety.mg_hud_tx_ts);
      block = elapsed_hud <= MAX_RT_INTERVAL;
    }
  }
  return block;
}

static const LongitudinalLimits MG_LONG_LIMITS = {
  .max_accel = 200,        // 2.00 m/s^2
  .min_accel = -350,       // -3.50 m/s^2
  .inactive_accel = 0,
};

static bool mg_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits MG_STEERING_LIMITS = {
    .max_torque = 300,
    .max_rate_up = 6,
    .max_rate_down = 10,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };

  // MG HS: faster torque ramp, less torque at low speed (keep in sync with CarControllerParams)
  const TorqueSteeringLimits MG_NON_EV_STEERING_LIMITS = {
    .max_torque = 300,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {1.39f, 4.17f, 4.17f},  // 5, 15 km/h
      {160.0f, 300.0f, 300.0f},
    },
    .max_rate_up = 7,
    .max_rate_down = 11,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };

  bool tx;

  if (safety_setup.mg_longitudinal && ((msg->addr == 0x242U) || (msg->addr == 0x244U) || (msg->addr == 0x246U) || (msg->addr == 0x16CU) || (msg->addr == 0x734U))) {
    tx = true;
    if (msg->addr == 0x242U) {
      // ACCAccReqValHSC2: start bit 2, 11 bits, 0.005 m/s^2, offset -7.22. Checked in 0.01 m/s^2.
      int raw_accel = (int)(((uint32_t)(msg->data[0] & 0x7U) << 8) | msg->data[1]);
      int desired_accel = ((raw_accel * 5) - 7220) / 10;  // 0.01 m/s^2, truncated toward zero
      bool accel_violation = longitudinal_accel_checks(desired_accel, MG_LONG_LIMITS);
      // Stock accel uses ACCAccReqSts 0, and braking uses 1. Either a brake status or a non-zero
      // accel is a longitudinal request. The inactive frame is status 0 and 0 m/s^2.
      bool brake_request = ((msg->data[3] >> 4) & 0x3U) != 0U;  // ACCAccReqStsHSC2, packed on bits 4-5 of byte 3
      bool requesting = brake_request || (desired_accel != 0);
      bool checksum_violation = msg->data[7] != mg_compute_checksum(msg);
      // A request is longitudinal actuation. Without it the frame may only carry the inactive request.
      tx = !checksum_violation && !accel_violation && (get_longitudinal_allowed() || !requesting);
    } else if (msg->addr == 0x244U) {
      tx = msg->data[7] == mg_compute_checksum(msg);
    } else if (msg->addr == 0x246U) {
      tx = msg->data[7] == 0xFFU;
    } else if (msg->addr == 0x16CU) {
      // Stock power request. Coast is the inactive frame. Torque is allowed only
      // while longitudinal control is allowed, inside the route 140 candidate range.
      uint8_t counter = msg->data[0] >> 4;
      uint8_t flag = msg->data[0] & 0x0FU;
      uint8_t byte1 = msg->data[1];
      uint8_t byte2 = msg->data[2];
      uint8_t checksum = (uint8_t)(-(counter + byte1));
      if (((byte2 == 0x78U) || (byte2 == 0x79U)) && ((byte1 & 1U) == 0U)) {
        checksum = (uint8_t)(checksum - 1U);
      }
      bool layout = (msg->data[4] == 0xFFU) && (msg->data[5] == 0xFFU) && (msg->data[6] == 0xFFU) && (msg->data[7] == 0xFFU) && (msg->data[3] == checksum);
      bool coast = layout && (flag == 6U) && (byte1 == 0xA0U) && (byte2 == 0x39U);
      uint16_t candidate = byte1;
      bool torque = false;
      if ((flag == 6U) && (byte2 == 0x79U) && (byte1 >= 157U)) {
        torque = true;
      } else if ((flag == 7U) && (byte2 == 0x78U)) {
        candidate = (uint16_t)(256U + byte1);
        torque = candidate <= 327U;
      }
      torque = torque && layout;
      tx = coast || (torque && get_longitudinal_allowed());
      // Do not transmit while the stock frame is still arriving. 50 ms is five missed frames.
      if (!safety.mg_power_rx_seen || (safety_get_ts_elapsed(safety_ts, safety.mg_power_rx_ts) < 50000U)) {
        tx = false;
      }
      if (tx && torque && safety.mg_power_candidate_valid) {
        int delta = (int)candidate - (int)safety.mg_power_candidate_prev;
        if (delta < 0) {
          delta = -delta;
        }
        // Controller steps by 3. Allow 8 so one delayed frame does not block the next request.
        tx = delta <= 8;
      }
      if (tx) {
        safety.mg_power_candidate_prev = coast ? 160U : candidate;
        safety.mg_power_candidate_valid = true;
      }
    } else {
      // 0x734: only tester present, which keeps the radar silent after the UDS disable
      tx = (msg->data[0] == 0x02U) && (msg->data[1] == 0x3EU) && ((msg->data[2] == 0x00U) || (msg->data[2] == 0x80U));
    }
    return tx;
  }

  // HUD (MG HS/ZS): only when controls are allowed, replace the stock frame with HSC2=1.
  // Otherwise block controller TX so the stock frame (with warnings) passes through via fwd.
  if (msg->addr == 0x167U) {
    if (!safety.controls_allowed) {
      tx = false;
    } else {
      uint8_t handoff = (msg->data[5] >> 3U) & 0x3U;
      tx = handoff == 1U;
      if (tx) {
        safety.mg_hud_tx_ts = safety_ts;
      }
    }
  }

  // Cruise switches (MG HS only): only Cancel at any time, or only RES while engaged to leave standstill
  // fork: or only SpdDec / SpdInc while engaged, to move the stock ACC set speed (curve speed)
  else if (msg->addr == 0x1e1U) {
    // byte 0: SpdDec bit 2, SpdInc bit 3, Set bit 4, Rsm bit 5, Cancel bit 7; byte 2: DistDec bit 2, DistInc bit 3
    bool no_distance = (msg->data[2] & 0x0CU) == 0U;
    uint8_t switches = msg->data[0] & 0xBCU;
    bool only_cancel = (switches == 0x80U) && no_distance;
    bool only_resume = (switches == 0x20U) && no_distance;
    bool only_speed = ((switches == 0x04U) || (switches == 0x08U)) && no_distance;
    tx = only_cancel || ((only_resume || only_speed) && safety.controls_allowed);
  } else {
    // steering control (0x1fd, bus 0): the only other message in the TX lists
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 35U);
    const TorqueSteeringLimits *limits = safety_setup.mg_non_ev ? &MG_NON_EV_STEERING_LIMITS : &MG_STEERING_LIMITS;
    tx = !steer_torque_cmd_checks(desired_torque, steer_req, *limits);
  }

  return tx;
}

static safety_config mg_init(uint16_t param) {
  const uint16_t MG_PARAM_NON_EV = 1;
  const uint16_t MG_PARAM_PHEV = 4;
  const uint16_t MG_PARAM_LONG = 8;
  // ICE/PHEV (e.g. MG HS PHEV): gas and brake come from different messages than the EVs
  safety_setup.mg_non_ev = GET_FLAG(param, MG_PARAM_NON_EV);
  safety.mg_phev = GET_FLAG(param, MG_PARAM_PHEV);
  safety.mg_brake_switch = false;
  safety.mg_brake_pressure = false;
  safety.mg_hud_tx_ts = 0;
  safety.mg_power_candidate_prev = 160U;
  safety.mg_power_candidate_valid = false;
  safety.mg_power_rx_ts = 0U;
  safety.mg_power_rx_seen = false;
  safety_setup.mg_longitudinal = GET_FLAG(param, MG_PARAM_LONG);
  safety_setup.mg_set_button_prev = false;
  safety_setup.mg_resume_button_prev = false;

  static const CanMsg MG_TX_MSGS[] = {{0x1fd, 0, 8, .check_relay = true}};
  static const CanMsg MG_NON_EV_TX_MSGS[] = {
    {0x1fd, 0, 8, .check_relay = true},   // FVCM_HSC2_FrP03 (steering)
    {0x1e1, 0, 7, .check_relay = false},  // GW_HSC2_FrP04 (cruise switches, also sent by the gateway)
    {0x167, 0, 8, .check_relay = false},  // FVCM_HSC2_FrP02 (HUD, with hands-off warning forced off)
  };
  static const CanMsg MG_LONG_TX_MSGS[] = {
    {0x1fd, 0, 8, .check_relay = true},
    {0x1e1, 0, 7, .check_relay = false},
    {0x167, 0, 8, .check_relay = false},
    {0x242, 0, 8, .check_relay = true},   // RADAR_HSC2_FrP00, acceleration request
    {0x244, 0, 8, .check_relay = true},   // radar heartbeat seen with 0x242, not in the DBC
    {0x246, 0, 8, .check_relay = true},   // RADAR_HSC2_FrP02
    {0x16c, 0, 8, .check_relay = false},  // allowed only after the stock 0x16C has stopped
    {0x734, 0, 8, .check_relay = false},  // radar tester present, keeps the UDS silence
  };

  static const RxCheck mg_rx_checks[] = {
    {.msg = {{0x23c, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // SCS_HSC2_FrP19 (speed)
    {.msg = {{0xaf,  0, 8, .frequency = 100U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // GW_HSC2_HCU_FrP00 (gas pedal)
    {.msg = {{0x1ec, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // EPS_HSC2_FrP03 (driver torque)
    {.msg = {{0x242, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // RADAR_HSC2_FrP00 (cruise state)
    {.msg = {{0x1b6, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // EHBS_HSC2_FrP00 (brake pedal)
  };

  // MG HS: checked on MG HS drives (~180k frames each, checksums all valid, counters only skip while starting up).
  // Speed, EPS and radar use the MG 5 EV layouts. The ECM gas and HCU brake switch frames have an XOR checksum, but
  // their counters skip (over a thousand times in some segments), so they aren't checked; the brake pressure frame
  // has no checksum
  static const RxCheck mg_non_ev_rx_checks[] = {
    {.msg = {{0x23c, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // SCS_HSC2_FrP19 (speed)
    {.msg = {{0xc9,  0, 8, .frequency = 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // Tester_HSC2_ECM_FrP00 (gas pedal)
    {.msg = {{0x1ec, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // EPS_HSC2_FrP03 (driver torque)
    {.msg = {{0x242, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // RADAR_HSC2_FrP00 (cruise state)
    {.msg = {{0x214, 0, 6, .frequency = 50U,  .ignore_checksum = true, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // SCS_HSC2_FrP09 (brake pressure)
    {.msg = {{0xaf,  0, 8, .frequency = 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // GW_HSC2_HCU_FrP00 (brake switch)
  };

  // openpilot longitudinal: 0x242 is transmitted by openpilot, so it is not an RX requirement
  static const RxCheck mg_long_rx_checks[] = {
    {.msg = {{0x23c, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0xc9,  0, 8, .frequency = 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1ec, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x214, 0, 6, .frequency = 50U,  .ignore_checksum = true, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0xaf,  0, 8, .frequency = 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1e1, 0, 7, .frequency = 33U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // MG HS 1.5 ICE: the same without the HCU brake switch
  static const RxCheck mg_ice_rx_checks[] = {
    {.msg = {{0x23c, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // SCS_HSC2_FrP19 (speed)
    {.msg = {{0xc9,  0, 8, .frequency = 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // Tester_HSC2_ECM_FrP00 (gas pedal)
    {.msg = {{0x1ec, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // EPS_HSC2_FrP03 (driver torque)
    {.msg = {{0x242, 0, 8, .frequency = 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // RADAR_HSC2_FrP00 (cruise state)
    {.msg = {{0x214, 0, 6, .frequency = 50U,  .ignore_checksum = true, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // SCS_HSC2_FrP09 (brake pressure)
  };

  safety_config ret;
  if (safety_setup.mg_longitudinal && safety_setup.mg_non_ev && safety.mg_phev) {
    SET_RX_CHECKS(mg_long_rx_checks, ret);
    SET_TX_MSGS(MG_LONG_TX_MSGS, ret);
  } else if (safety_setup.mg_non_ev && safety.mg_phev) {
    SET_RX_CHECKS(mg_non_ev_rx_checks, ret);
    SET_TX_MSGS(MG_NON_EV_TX_MSGS, ret);
  } else if (safety_setup.mg_non_ev) {
    SET_RX_CHECKS(mg_ice_rx_checks, ret);
    SET_TX_MSGS(MG_NON_EV_TX_MSGS, ret);
  } else {
    SET_RX_CHECKS(mg_rx_checks, ret);
    SET_TX_MSGS(MG_TX_MSGS, ret);
  }
  return ret;
}

const safety_hooks mg_hooks = {
  .init = mg_init,
  .rx = mg_rx_hook,
  .tx = mg_tx_hook,
  .fwd = mg_fwd_hook,
  .get_checksum = mg_get_checksum,
  .compute_checksum = mg_compute_checksum,
  .get_counter = mg_get_counter,
};

#endif  // SAFETY_MODES_MG_H
