#!/usr/bin/env python3
import unittest

from opendbc.car.mg.values import CarControllerParams, MgSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common

LKA_CMD = 0x89
ACC_CMD = 0x16E
LKA_STATE = 0x1DA
CRUISE_BUTTONS = 0x1E1


class TestMgCanfdSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest, common.LongitudinalAccelSafetyTest):
  DBC = "mg_canfd"
  SAFETY_MODEL = CarParams.SafetyModel.mgCanfd

  STANDSTILL_THRESHOLD = 0.1 / 3.6
  GAS_PRESSED_THRESHOLD = 5

  STEER_ANGLE_MAX = 90
  DEG_TO_CAN = 16

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, 0.4]
  ANGLE_RATE_DOWN = [5.0, 2.0, 0.8]

  MAX_ACCEL = 1.0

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

  def _acc_cmd_msg(self, acc_sts, accel=0., go_req=False, decel_req=False, torque_act=False, torque_req=CarControllerParams.TORQUE_IDLE, bus=0):
    values = {"AccSysSts": acc_sts, "AccGoReq": go_req, "AccDecelReq": decel_req, "AccAccelReq": accel,
              "SET_ME_X6A0F": 0x6A0F, "AccTorqueAct": torque_act, "AccTorqueReq": torque_req}
    return self.packer.make_can_msg_safety("ACC_CMD", bus, values)

  def _pcm_status_msg(self, enable):
    return self._acc_cmd_msg(2 if enable else 1, bus=2)

  def _accel_msg(self, accel: float):
    return self._acc_cmd_msg(2 if accel != 0 else 1, accel)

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


class TestMgCanfdStockSafety(TestMgCanfdSafetyBase):
  TX_MSGS = [[LKA_CMD, 0], [LKA_STATE, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, LKA_STATE)}
  FWD_BLACKLISTED_ADDRS = {2: [LKA_CMD, LKA_STATE]}

  LONGITUDINAL = False

  def test_acc_sts(self):
    # Active, Override, Brake Only, Standstill Active and Standstill Wait
    for acc_sts in range(8):
      self._rx(self._acc_cmd_msg(acc_sts, bus=2))
      self.assertEqual(2 <= acc_sts <= 6, self.safety.get_controls_allowed())

  def test_lka_state(self):
    # for hiding the hands on wheel warning
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for hands_on_warn_lvl in range(4):
        values = {"HandsOnWarnLvl": hands_on_warn_lvl}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("LKA_STATE", 0, values)))


class TestMgCanfdLongitudinalSafety(TestMgCanfdSafetyBase):
  SAFETY_PARAM = MgSafetyFlags.LONG_CONTROL

  TX_MSGS = [[LKA_CMD, 0], [ACC_CMD, 0], [CRUISE_BUTTONS, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, ACC_CMD), 2: (CRUISE_BUTTONS,)}
  FWD_BLACKLISTED_ADDRS = {0: [CRUISE_BUTTONS], 2: [LKA_CMD, ACC_CMD]}

  def _button_msg(self, bus=0, **buttons):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, buttons)

  # override these tests from CarSafetyTest, openpilot longitudinal uses button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_button(self):
    # the falling edge toggles
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnSet=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg(BtnSet=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertEqual(not controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertEqual(not controls_allowed, self.safety.get_controls_allowed())

  def test_up_button(self):
    # the falling edge enters controls
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnUp=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())

  def test_other_buttons(self):
    for button in ("BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._button_msg(**{button: 1}))
        self._rx(self._button_msg())
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed())

  def test_cruise_buttons_tx(self):
    # the stock ACC is kept off by sending it no button presses
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._button_msg(bus=2, ROLLING_COUNTER=14)))
    for byte, mask in ((5, 0xF0), (6, 0xFF), (7, 0xFF), (8, 0x7F)):
      for bit in range(8):
        msg = self._button_msg(bus=2)
        msg[0].data[byte] ^= 1 << bit
        self.assertEqual(not (mask >> bit) & 1, self._tx(msg), (byte, bit))
    msg = self._button_msg(bus=2)
    msg[0].data[8] = 0x80
    self.assertTrue(self._tx(msg))

  def test_acc_cmd_standby(self):
    # Stand By without a request is the only message allowed while not engaged
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._acc_cmd_msg(1)))
      for request in ({"go_req": True}, {"decel_req": True}, {"torque_act": True}, {"accel": 0.005}, {"accel": -0.005}):
        self.assertFalse(self._tx(self._acc_cmd_msg(1, **request)), request)

  def test_acc_cmd_sts(self):
    # only Stand By, Active and Standstill Active are sent, Standstill Active while stopped
    for speed in (0., 1.):
      self._rx(self._speed_msg(speed))
      for controls_allowed in (True, False):
        for acc_sts in range(8):
          self.safety.set_controls_allowed(controls_allowed)
          should_tx = acc_sts == 1 or (controls_allowed and (acc_sts == 2 or (acc_sts == 5 and speed == 0.)))
          self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(acc_sts)), (speed, controls_allowed, acc_sts))

  def test_acc_cmd_gas_pressed(self):
    # gas is an override: controls stay allowed, but no request is
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, torque_act=True)))
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, torque_act=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2)))
    self.assertTrue(self._tx(self._acc_cmd_msg(1)))

  def test_acc_cmd_torque(self):
    idle, max_torque = CarControllerParams.TORQUE_IDLE, CarControllerParams.TORQUE_MAX
    for controls_allowed in (True, False):
      for torque in (0, 0x600, idle - 1, idle, idle + 1, max_torque, max_torque + 1, 0x7A0, 0xEA0, 0xFFF):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = controls_allowed and idle <= torque <= max_torque
        self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(2, torque_act=True, torque_req=torque)), (controls_allowed, torque))
        self.assertEqual(torque == idle, self._tx(self._acc_cmd_msg(1, torque_req=torque)), (controls_allowed, torque))

  def test_acc_cmd_no_torque_while_braking(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, -1., decel_req=True)))
    self.assertTrue(self._tx(self._acc_cmd_msg(2, -1., torque_act=True, torque_req=CarControllerParams.TORQUE_IDLE + 1)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, -1., decel_req=True, torque_act=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, -1., decel_req=True, torque_req=CarControllerParams.TORQUE_IDLE + 1)))

  def test_acc_cmd_unknown_field(self):
    self.safety.set_controls_allowed(True)
    for bit in range(144, 160):
      msg = self._acc_cmd_msg(1)
      msg[0].data[bit // 8] ^= 1 << (bit % 8)
      self.assertFalse(self._tx(msg), bit)

  def test_acc_cmd_go_req(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, go_req=True, torque_act=True)))

  def test_stock_braking(self):
    # the message of the stock ACC is forwarded while it requests braking, openpilot's is blocked
    for stock_request, braking in (({}, False), ({"accel": 0.005}, False), ({"accel": -0.005}, True), ({"decel_req": True}, True),
                                   ({"acc_sts": 4, "accel": -3., "decel_req": True}, True), ({}, False)):
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(self._acc_cmd_msg(**({"acc_sts": 1} | stock_request), bus=2)))
      self.assertEqual(-1 if not braking else 0, self.safety.safety_fwd_hook(2, ACC_CMD))
      self.assertEqual(not braking, self._tx(self._acc_cmd_msg(1)))
      self.assertEqual(not braking, self._tx(self._acc_cmd_msg(2, 1., torque_act=True)))
      self.assertTrue(self.safety.get_controls_allowed())


if __name__ == "__main__":
  unittest.main()
