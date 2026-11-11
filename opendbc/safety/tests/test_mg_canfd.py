#!/usr/bin/env python3
import unittest

from opendbc.car.mg.values import CarControllerParams
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common

LKA_CMD = 0x89
LKA_STATE = 0x1DA


class TestMgCanfdSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "mg_canfd"
  SAFETY_MODEL = CarParams.SafetyModel.mgCanfd

  TX_MSGS = [[LKA_CMD, 0], [LKA_STATE, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, LKA_STATE)}
  FWD_BLACKLISTED_ADDRS = {2: [LKA_CMD, LKA_STATE]}

  STANDSTILL_THRESHOLD = 0.1 / 3.6
  GAS_PRESSED_THRESHOLD = 5

  STEER_ANGLE_MAX = 90
  DEG_TO_CAN = 16

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, 0.4]
  ANGLE_RATE_DOWN = [5.0, 2.0, 0.8]

  def _angle_cmd_msg(self, angle: float, enabled: bool, torque_limit: tuple[int, int] | None = None, lka_sts: int | None = None):
    left, right = torque_limit or ((CarControllerParams.LKA_TORQUE_LIMIT, -CarControllerParams.LKA_TORQUE_LIMIT) if enabled else (0, 0))
    values = {"LKACmd": angle, "LKACmdSts": lka_sts if lka_sts is not None else 4 if enabled else 0,
              "SET_ME_X801FFFFF": 0x801FFFFF, "LKAReqToqA": left, "LKAReqToqB": right}
    return self.packer.make_can_msg_safety("LKA_CMD", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"StrgWhlAng": angle}
    return self.packer.make_can_msg_safety("STEER_ANGLE", 0, values)

  def _speed_msg(self, speed):
    values = {"VehSpdAvg": speed * 3.6}
    return self.packer.make_can_msg_safety("ESP_SPEED", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrkPdlSw": brake}
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, values)

  def _user_gas_msg(self, gas):
    values = {"GasPdlPos": gas}
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"AccSysSts": 2 if enable else 1}
    return self.packer.make_can_msg_safety("ACC_CMD", 2, values)

  def test_rx_hook(self):
    # the checksum is in the third PDU of the speed and pedal messages
    for msg, checksum_byte in ((self._angle_meas_msg, 4), (self._speed_msg, 28), (self._user_gas_msg, 28), (lambda _: self._pcm_status_msg(True), 4)):
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(msg(0)))
      self.assertTrue(self.safety.get_controls_allowed())

      for byte in range(checksum_byte, checksum_byte + 8):
        to_push = msg(0)
        to_push[0].data[byte] ^= 0x1
        self.assertFalse(self._rx(to_push), byte)
        self.assertFalse(self.safety.get_controls_allowed())

      for byte in (checksum_byte - 1, checksum_byte + 8):
        to_push = msg(0)
        to_push[0].data[byte] ^= 0x1
        self.assertTrue(self._rx(to_push), byte)

  def test_vehicle_moving_threshold(self):
    for speed, moving in ((0.09375, False), (0.109375, True)):
      self._rx(self.packer.make_can_msg_safety("ESP_SPEED", 0, {"VehSpdAvg": speed}))
      self.assertEqual(moving, self.safety.get_vehicle_moving())

  def test_gas_pressed_threshold(self):
    for gas, pressed in ((12, False), (13, True)):
      self._rx(self._user_gas_msg(gas * 0.392157))
      self.assertEqual(pressed, self.safety.get_gas_pressed_prev())

  def test_lka_cmd_sts(self):
    self.safety.set_controls_allowed(True)
    for lka_sts in range(16):
      self.assertEqual(lka_sts in (0, 4), self._tx(self._angle_cmd_msg(0, lka_sts == 4, lka_sts=lka_sts)))

  def test_lka_torque_limit(self):
    self.safety.set_controls_allowed(True)
    max_limit = CarControllerParams.LKA_TORQUE_LIMIT
    for enabled in (True, False):
      for left in (-1, 0, 1, max_limit, max_limit + 1):
        for right in (-max_limit - 1, -max_limit, -1, 0, 1):
          should_tx = (0 <= left <= max_limit and -max_limit <= right <= 0) if enabled else (left == 0 and right == 0)
          self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, enabled, torque_limit=(left, right))), (enabled, left, right))

  def test_lka_cmd_unknown_field(self):
    self.safety.set_controls_allowed(True)
    for bit in range(64, 96):
      msg = self._angle_cmd_msg(0, True)
      msg[0].data[bit // 8] ^= 1 << (bit % 8)
      self.assertFalse(self._tx(msg), bit)

  def test_acc_sts(self):
    # Active, Override, Brake Only, Standstill Active and Standstill Wait
    for acc_sts in range(8):
      self._rx(self.packer.make_can_msg_safety("ACC_CMD", 2, {"AccSysSts": acc_sts}))
      self.assertEqual(2 <= acc_sts <= 6, self.safety.get_controls_allowed())

  def test_lka_state(self):
    # for hiding the hands on wheel warning
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for hands_on_warn_lvl in range(4):
        values = {"HandsOnWarnLvl": hands_on_warn_lvl}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("LKA_STATE", 0, values)))


if __name__ == "__main__":
  unittest.main()
