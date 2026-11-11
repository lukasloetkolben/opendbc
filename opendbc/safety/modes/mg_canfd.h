#pragma once

#include "opendbc/safety/declarations.h"

// Messages are containers of 12-byte PDUs. A PDU has a 4-byte header and can be protected by a checksum and a counter.

static unsigned int mg_canfd_get_checksum_byte(const CANPacket_t *msg) {
  // GAS_PEDAL and ESP_SPEED are checked on their third PDU
  return ((msg->addr == 0x46U) || (msg->addr == 0x13EU)) ? 28U : 4U;
}

static uint32_t mg_canfd_get_checksum(const CANPacket_t *msg) {
  return msg->data[mg_canfd_get_checksum_byte(msg)];
}

static uint32_t mg_canfd_compute_checksum(const CANPacket_t *msg) {
  // CRC8 SAE J1850 over the 7 PDU bytes after the checksum
  unsigned int checksum_byte = mg_canfd_get_checksum_byte(msg);

  uint8_t crc = 0;
  for (unsigned int i = checksum_byte + 1U; i < (checksum_byte + 8U); i++) {
    crc = crc8_update(crc, msg->data[i], 0x1D);
  }
  return crc;
}

static void mg_canfd_rx_hook(const CANPacket_t *msg) {
  // Steering angle
  if (msg_matches(msg, 0xABU, 0U)) {
    int angle_meas_new = ((msg->data[6] << 8) | msg->data[7]) - 32768U;
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // Vehicle speed
  if (msg_matches(msg, 0x13EU, 0U)) {
    float speed = (((msg->data[30] & 0x7FU) << 8) | msg->data[31]) * 0.015625;
    safety.vehicle_moving = speed >= 0.1;
    UPDATE_VEHICLE_SPEED(speed * KPH_TO_MS);
  }

  // Gas and brake pressed
  if (msg_matches(msg, 0x46U, 0U)) {
    safety.gas_pressed = msg->data[30] > 12U;  // 5%
    safety.brake_pressed = GET_BIT(msg, 237U);
  }

  // Cruise state
  if (msg_matches(msg, 0x16EU, 2U)) {
    int acc_sts = msg->data[5] >> 5;
    bool cruise_engaged = (acc_sts >= 2) && (acc_sts <= 6);  // Active, Override, Brake Only, Standstill Active/Wait
    pcm_cruise_check(cruise_engaged);
  }
}

static bool mg_canfd_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits MG_CANFD_STEERING_LIMITS = {
    .max_angle = 1440,  // 90 deg
    .angle_deg_to_can = 16,
    .angle_rate_up_lookup = {
      {0., 5., 25.},
      {2.5, 1.5, 0.4},
    },
    .angle_rate_down_lookup = {
      {0., 5., 25.},
      {5.0, 2.0, 0.8},
    },
  };

  const int MG_CANFD_MAX_LKA_TORQUE_LIMIT = 200;

  bool tx = true;

  // Steering control
  if (msg->addr == 0x89U) {
    int desired_angle = ((msg->data[6] << 8) | msg->data[7]) - 32600U;
    int lka_sts = msg->data[5] >> 4;
    bool steer_control_enabled = lka_sts == 4;

    if (steer_angle_cmd_checks(desired_angle, steer_control_enabled, MG_CANFD_STEERING_LIMITS)) {
      tx = false;
    }

    if (!steer_control_enabled && (lka_sts != 0)) {
      tx = false;
    }

    // EPS torque limits to the left and right
    int torque_limit_left = ((msg->data[16] << 3) | (msg->data[17] >> 5)) - 1024U;
    int torque_limit_right = (((msg->data[17] & 0x1FU) << 6) | (msg->data[18] >> 2)) - 1024U;
    int max_torque_limit = steer_control_enabled ? MG_CANFD_MAX_LKA_TORQUE_LIMIT : 0;
    if (safety_max_limit_check(torque_limit_left, max_torque_limit, 0) || safety_max_limit_check(torque_limit_right, 0, -max_torque_limit)) {
      tx = false;
    }

    // The unknown field is sent as the stock camera does
    if (GET_BYTES_LE(msg, 8, 4) != 0xFFFF1F80U) {
      tx = false;
    }
  }

  return tx;
}

static safety_config mg_canfd_init(uint16_t param) {
  // 0x89 = LKA_CMD, 0x1DA = LKA_STATE
  static const CanMsg MG_CANFD_TX_MSGS[] = {
    {0x89, 0, 24, .check_relay = true},
    {0x1DA, 0, 48, .check_relay = true},
  };

  // The counters are not checked, a PDU can be repeated or skipped in consecutive messages
  static const RxCheck mg_canfd_rx_checks[] = {
    {.msg = {{0xAB, 0, 48, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // STEER_ANGLE
    {.msg = {{0x13E, 0, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // ESP_SPEED
    {.msg = {{0x46, 0, 48, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // GAS_PEDAL
    {.msg = {{0x16E, 2, 48, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // ACC_CMD
  };

  SAFETY_UNUSED(param);
  return BUILD_SAFETY_CFG(mg_canfd_rx_checks, MG_CANFD_TX_MSGS);
}

const safety_hooks mg_canfd_hooks = {
  .init = mg_canfd_init,
  .rx = mg_canfd_rx_hook,
  .tx = mg_canfd_tx_hook,
  .get_checksum = mg_canfd_get_checksum,
  .compute_checksum = mg_canfd_compute_checksum,
};
