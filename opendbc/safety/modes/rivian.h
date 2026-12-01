#ifndef SAFETY_MODES_RIVIAN_H
#define SAFETY_MODES_RIVIAN_H

#include "opendbc/safety/declarations.h"

#define RIVIAN_COMMON_RX_CHECKS \
  {.msg = {{0x208, 0, 8, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   /* ESP_Status (speed) */                                                   \
  {.msg = {{0x150, 0, 7, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   /* VDM_PropStatus (gas pedal & 2nd speed) */                               \
  {.msg = {{0x38f, 0, 6, 50U, .max_counter = 14U}, { 0 }, { 0 }}},   /* iBESP2 (brakes) */                                                      \
  {.msg = {{0x380, 0, 5, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPAS_SystemStatus (driver torque) */       \
  {.msg = {{0x100, 2, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ACM_Status (cruise state) */               \

#define RIVIAN_ANGLE_RX_CHECKS \
  {.msg = {{0x390, 0, 7, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPAS_AdasStatus (steering angle) */        \

static uint8_t rivian_get_counter(const CANPacket_t *msg) {
  // Signal: ESP_Status_Counter, VDM_PropStatus_Counter
  return msg->data[1] & 0xFU;
}

static uint32_t rivian_get_checksum(const CANPacket_t *msg) {
  return msg->data[0];
}

static uint8_t rivian_checksum(const CANPacket_t *msg, uint8_t poly, uint8_t xor_output) {
  uint32_t len = GET_LEN(msg);

  uint8_t crc = 0;
  // Skip the checksum byte
  for (uint32_t i = 1U; i < len; i++) {
    crc = crc8_update(crc, msg->data[i], poly);
  }
  return crc ^ xor_output;
}

static uint32_t rivian_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x208U) {
    chksum = rivian_checksum(msg, 0x1D, 0xB1);
  }
  if (msg->addr == 0x150U) {
    chksum = rivian_checksum(msg, 0x1D, 0x9A);
  }
  if (msg->addr == 0x380U) {
    chksum = rivian_checksum(msg, 0x1D, 0x1E);
  }
  if (msg->addr == 0x38FU) {
    chksum = rivian_checksum(msg, 0x1D, 0x37);
  }
  if (msg->addr == 0x100U) {
    chksum = rivian_checksum(msg, 0x1D, 0x5F);
  }
  if (msg->addr == 0x390U) {
    chksum = rivian_checksum(msg, 0x1D, 0xC2);
  }
  return chksum;
}

static bool rivian_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x208U) {
    valid = ((msg->data[3] >> 3) & 0x3U) == 0x1U;  // ESP_Vehicle_Speed_Q
  }
  if (msg->addr == 0x150U) {
    valid = (msg->data[1] >> 6) == 0x1U;  // VDM_VehicleSpeedQ
  }
  if (msg->addr == 0x38FU) {
    valid = ((msg->data[2] >> 5) & 0x3U) == 0x1U;  // iBESP2_BrakePedalApplied_Q
  }
  return valid;
}

static void rivian_rx_hook(const CANPacket_t *msg) {
  // Vehicle speed
  if (msg_matches(msg, 0x208U, 0U)) {
    float speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f;
    safety.vehicle_moving = speed > 0.0f;
    UPDATE_VEHICLE_SPEED(speed * KPH_TO_MS);
  }

  // Gas pressed and second speed source for variable torque limit
  if (msg_matches(msg, 0x150U, 0U)) {
    safety.gas_pressed = (msg->data[3] | (msg->data[4] & 0xC0U)) != 0U;

    // Disable controls if speeds from VDM and ESP ECUs are too far apart.
    float vdm_speed = (float)GET_BYTES_BE(msg, 5, 2) * 0.01f * KPH_TO_MS;
    speed_mismatch_check(vdm_speed);
  }

  // Driver torque
  if (msg_matches(msg, 0x380U, 0U)) {
    int torque_driver_new = from_offset(GET_BYTES_BE(msg, 2, 2) >> 4, 2050);
    update_sample(&safety.torque_driver, torque_driver_new);

    // The EPAS releases angle control when the driver overrides
    if (safety_setup.rivian_angle_control) {
      const uint8_t hands_on_level = msg->data[4] >> 6;  // EPAS_HandsOnLevel
      safety.steering_disengage = hands_on_level >= 3U;
    }
  }

  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (msg_matches(msg, 0x390U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 5, 2) >> 2, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // Brake pressed
  if (msg_matches(msg, 0x38fU, 0U)) {
    safety.brake_pressed = GET_BIT(msg, 23U);
  }

  // Cruise state
  if (msg_matches(msg, 0x100U, 2U)) {
    const uint8_t feature_status = msg->data[2] >> 5U;
    pcm_cruise_check(feature_status == 1U);
  }
}

static bool rivian_tx_hook(const CANPacket_t *msg) {
  // Rivian utilizes more torque at low speed to maintain the same lateral accel
  const TorqueSteeringLimits RIVIAN_STEERING_LIMITS = {
    .max_torque = 350,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {9.f, 17.f, 17.f},
      {350.0f, 250.0f, 250.0f},
    },
    .max_rate_up = 3,
    .max_rate_down = 5,
    .max_rt_delta = 125,
    .driver_torque_multiplier = 2,
    .driver_torque_allowance = 100,
    .type = TorqueDriverLimited,
  };

  const AngleSteeringLimits RIVIAN_ANGLE_STEERING_LIMITS = {
    .max_angle = 5000,  // 500 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 100U,
  };

  const AngleSteeringParams RIVIAN_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0005445721769331887f,  // calc_slip_factor(VM)
    .steer_ratio = 15.2f,
    .wheelbase = 3.08f,
  };

  const LongitudinalLimits RIVIAN_LONG_LIMITS = {
    .max_accel = 200,
    .min_accel = -350,
    .inactive_accel = 0,
  };

  bool tx = true;

  // Steering control
  if (msg_matches(msg, 0x120U, 0U)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 2, 2) >> 5U, 1024);
    bool steer_req = GET_BIT(msg, 28U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, RIVIAN_STEERING_LIMITS)) {
      tx = false;
    }

    // No torque overlay with angle control
    if (safety_setup.rivian_angle_control && ((desired_torque != 0) || steer_req)) {
      tx = false;
    }
  }

  // Angle steering control: (0.1 * val) - 1638.4 in deg.
  if (msg_matches(msg, 0x110U, 0U)) {
    // We use 1/10 deg as a unit here
    int desired_angle = from_offset(GET_BYTES_BE(msg, 2, 2) >> 1, 16384);
    bool eac_enabled = ((msg->data[1] >> 4) & 0x3U) != 0U;  // ACM_EacEnabled

    if (steer_angle_cmd_checks_vm(desired_angle, eac_enabled, RIVIAN_ANGLE_STEERING_LIMITS, RIVIAN_ANGLE_STEERING_PARAMS)) {
      tx = false;
    }
  }

  // Longitudinal control
  if (msg_matches(msg, 0x160U, 0U)) {
    int raw_accel = from_offset(GET_BYTES_BE(msg, 2, 2) >> 5U, 1024);
    if (longitudinal_accel_checks(raw_accel, RIVIAN_LONG_LIMITS)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config rivian_init(uint16_t param) {
  // SCCM_WheelTouch: for hiding hold wheel alert
  // VDM_AdasSts: for canceling stock ACC
  // 0x120 = ACM_lkaHbaCmd, 0x321 = SCCM_WheelTouch, 0x162 = VDM_AdasSts
  static const CanMsg RIVIAN_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
  // 0x100 = ACM_Status, 0x110 = ACM_SteeringControl
  static const CanMsg RIVIAN_ANGLE_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x162, 2, 8, .check_relay = true},
  };
#ifdef ALLOW_DEBUG
  // 0x160 = ACM_longitudinalRequest
  static const CanMsg RIVIAN_LONG_TX_MSGS[] = {
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
  };
  static const CanMsg RIVIAN_ANGLE_LONG_TX_MSGS[] = {
    {0x100, 0, 8, .check_relay = true},
    {0x110, 0, 8, .check_relay = true},
    {0x120, 0, 8, .check_relay = true},
    {0x321, 2, 7, .check_relay = true},
    {0x160, 0, 5, .check_relay = true},
  };
#endif

  static const RxCheck rivian_rx_checks[] = {
    RIVIAN_COMMON_RX_CHECKS
  };

  static const RxCheck rivian_angle_rx_checks[] = {
    RIVIAN_COMMON_RX_CHECKS
    RIVIAN_ANGLE_RX_CHECKS
  };

  const uint16_t RIVIAN_PARAM_SP_ANGLE_CONTROL = 1;
  safety_setup.rivian_angle_control = GET_FLAG(safety_setup.current_safety_param_sp, RIVIAN_PARAM_SP_ANGLE_CONTROL);

  safety_config ret;
  if (safety_setup.rivian_angle_control) {
    SET_RX_CHECKS(rivian_angle_rx_checks, ret);
    SET_TX_MSGS(RIVIAN_ANGLE_TX_MSGS, ret);
  } else {
    SET_RX_CHECKS(rivian_rx_checks, ret);
    SET_TX_MSGS(RIVIAN_TX_MSGS, ret);
  }

  SAFETY_UNUSED(param);
  #ifdef ALLOW_DEBUG
    const uint16_t FLAG_RIVIAN_LONG_CONTROL = 1U;
    if (GET_FLAG(param, FLAG_RIVIAN_LONG_CONTROL)) {
      if (safety_setup.rivian_angle_control) {
        SET_TX_MSGS(RIVIAN_ANGLE_LONG_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(RIVIAN_LONG_TX_MSGS, ret);
      }
    }
  #endif

  return ret;
}

static const safety_hooks rivian_hooks = {
  .init = rivian_init,
  .rx = rivian_rx_hook,
  .tx = rivian_tx_hook,
  .get_counter = rivian_get_counter,
  .get_checksum = rivian_get_checksum,
  .compute_checksum = rivian_compute_checksum,
  .get_quality_flag_valid = rivian_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_RIVIAN_H
