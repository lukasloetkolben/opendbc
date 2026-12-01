#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round, round_speed
from opendbc.car.rivian.values import RivianSafetyFlags
from opendbc.sunnypilot.car.rivian.angle_control import CarControllerParamsSP, get_safety_CP
from opendbc.sunnypilot.car.rivian.values import RivianSafetyFlagsSP
class TestRivianSafetyBase(common.CarSafetyTest, common.LongitudinalAccelSafetyTest, common.VehicleSpeedSafetyTest):

  DBC = "rivian_primary_actuator"
  SAFETY_MODEL = CarParams.SafetyModel.rivian

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120,), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120]}

  cnt_speed = 0
  cnt_speed_2 = 0
  cnt_torque = 0
  cnt_brake = 0
  cnt_pcm = 0

  RX_QUALITY_FLAGS = {
    "ESP_Status": {"ESP_Vehicle_Speed_Q": (1,)},
    "VDM_PropStatus": {"VDM_VehicleSpeedQ": (1,)},
    "iBESP2": {"iBESP2_BrakePedalApplied_Q": (1,)},
  }

  def _torque_driver_msg(self, torque, hands_on_level=0):
    values = {"EPAS_TorsionBarTorque": torque / 100.0, "EPAS_HandsOnLevel": hands_on_level,
              "EPAS_SystemStatus_Counter": self.cnt_torque % 15}
    self.__class__.cnt_torque += 1
    return self.packer.make_can_msg_safety("EPAS_SystemStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"ACM_lkaStrToqReq": torque, "ACM_lkaActToi": steer_req}
    return self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, values)

  def _speed_msg(self, speed):
    values = {"ESP_Vehicle_Speed": speed * 3.6, "ESP_Status_Counter": self.cnt_speed % 15, "ESP_Vehicle_Speed_Q": 1}
    self.__class__.cnt_speed += 1
    return self.packer.make_can_msg_safety("ESP_Status", 0, values)

  def _speed_msg_2(self, speed):
    # Rivian has a dynamic max torque limit based on speed, so it checks two sources
    return self._user_gas_msg(0, speed)

  def _user_brake_msg(self, brake):
    values = {"iBESP2_BrakePedalApplied": brake, "iBESP2_BrakePedalApplied_Q": 1,
              "iBESP2_AliveCounter": self.cnt_brake % 15}
    self.__class__.cnt_brake += 1
    return self.packer.make_can_msg_safety("iBESP2", 0, values)

  def _user_gas_msg(self, gas, speed=0):
    values = {"VDM_AcceleratorPedalPosition": gas, "VDM_VehicleSpeed": speed * 3.6,
              "VDM_PropStatus_Counter": self.cnt_speed_2 % 15, "VDM_VehicleSpeedQ": 1}
    self.__class__.cnt_speed_2 += 1
    return self.packer.make_can_msg_safety("VDM_PropStatus", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACM_FeatureStatus": enable, "ACM_Unkown1": 1, "ACM_Status_Counter": self.cnt_pcm % 15}
    self.__class__.cnt_pcm += 1
    return self.packer.make_can_msg_safety("ACM_Status", 2, values)

  def _accel_msg(self, accel: float):
    values = {"ACM_AccelerationRequest": accel}
    return self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, values)

  def test_wheel_touch(self):
    # For hiding hold wheel alert on engage
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      values = {
        "SCCM_WheelTouch_HandsOn": 1 if controls_allowed else 0,
        "SCCM_WheelTouch_CapacitiveValue": 100 if controls_allowed else 0,
        "SCCM_WheelTouch_Calibration": 100,
      }
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("SCCM_WheelTouch", 2, values)))


class TestRivianTorqueSafetyBase(TestRivianSafetyBase, common.DriverTorqueSteeringSafetyTest):

  MAX_TORQUE_LOOKUP = [9, 17], [350, 250]
  DYNAMIC_MAX_TORQUE = True
  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 5

  MAX_RT_DELTA = 125

  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 2

  def test_steering_wheel_disengage(self):
    # Only angle control disengages on the hands on level, the torque overlay is limited by the driver torque
    for hands_on_level in range(4):
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(self._torque_driver_msg(0, hands_on_level=hands_on_level)))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertFalse(self.safety.get_steering_disengage_prev())


class TestRivianStockSafety(TestRivianTorqueSafetyBase):

  LONGITUDINAL = False

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))
class TestRivianLongitudinalSafety(TestRivianTorqueSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.LONG_CONTROL

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x160, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120, 0x160), 2: (0x321,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321], 2: [0x120, 0x160]}


class TestRivianAngleSafetyBase(TestRivianSafetyBase, common.AngleSteeringSafetyTest):

  _safety_param_sp = RivianSafetyFlagsSP.ANGLE_CONTROL

  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x100, 0x110, 0x120]}

  # Angle control limits
  STEER_ANGLE_MAX = 500  # deg
  DEG_TO_CAN = 10

  # Real time limits
  LATERAL_FREQUENCY = 100  # Hz

  cnt_angle_cmd = 0
  cnt_angle_meas = 0

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParamsSP)

  def _angle_cmd_msg(self, angle: float, enabled: bool | int, increment_timer: bool = True):
    values = {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": int(enabled)}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ACM_SteeringControl", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"EPAS_InternalSas": angle, "EPAS_AdasStatus_Counter": self.cnt_angle_meas % 15}
    self.__class__.cnt_angle_meas += 1
    return self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, values)

  def _round_speed(self, speed):
    # match ESP_Vehicle_Speed rounding on CAN
    return round_speed(away_round(speed * 3.6 / 0.01) * 0.01 / 3.6)

  def test_steering_wheel_disengage(self):
    # The EPAS releases angle control when the driver overrides
    for hands_on_level in range(4):
      self.safety.set_controls_allowed(True)

      should_disengage = hands_on_level >= 3
      self.assertTrue(self._rx(self._torque_driver_msg(0, hands_on_level=hands_on_level)))
      self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
      self.assertEqual(should_disengage, self.safety.get_steering_disengage_prev())

      # Should not recover
      self.assertTrue(self._rx(self._torque_driver_msg(0)))
      self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
      self.assertFalse(self.safety.get_steering_disengage_prev())

  def test_angle_cmd_enabled_states(self):
    # Any angle control request needs controls allowed
    for controls_allowed in (True, False):
      for eac_enabled in range(4):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_angle_measurement(0)
        self._set_prev_desired_angle(0)
        self.assertEqual(controls_allowed or eac_enabled == 0, self._tx(self._angle_cmd_msg(0, eac_enabled)))

  def test_no_torque_cmd(self):
    # The torque overlay is not used with angle control
    for controls_allowed in (True, False):
      for steer_req in (0, 1):
        for torque in (-3, -1, 0, 1, 3):
          self.safety.set_controls_allowed(controls_allowed)
          self.safety.set_desired_torque_last(0)
          self.safety.set_rt_torque_last(0)
          should_tx = torque == 0 and not steer_req
          self.assertEqual(should_tx, self._tx(self._torque_cmd_msg(torque, steer_req)))

  # Rivian uses get_max_angle_delta_vm and get_max_angle_vm for real lateral accel and jerk limits
  # TODO: integrate this into AngleSteeringSafetyTest
  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._round_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # at limit (safety tolerance adds 1)
        max_angle_can = int(get_max_angle_vm(speed, self.VM, CarControllerParamsSP) * self.DEG_TO_CAN) + 1
        max_angle = min(max_angle_can / self.DEG_TO_CAN, self.STEER_ANGLE_MAX) * sign
        self._set_prev_desired_angle(max_angle)

        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # 1 unit above limit
        max_angle_raw = (max_angle_can + 1) / self.DEG_TO_CAN
        max_angle = min(max_angle_raw, self.STEER_ANGLE_MAX) * sign
        self._tx(self._angle_cmd_msg(max_angle, True))

        # at low speeds max angle is above the max accepted by the EPAS, so adding 1 has no effect
        should_tx = max_angle_raw >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._round_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # Stay within limits (safety tolerance adds 1)
        # Up
        max_angle_delta_can = int(get_max_angle_delta_vm(speed, self.VM, CarControllerParamsSP) * self.DEG_TO_CAN) + 1
        max_angle_delta = max_angle_delta_can / self.DEG_TO_CAN * sign
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rates
        # Up
        max_angle_delta = (max_angle_delta_can + 1) / self.DEG_TO_CAN * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self._set_prev_desired_angle(max_angle_delta)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # Recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))


class TestRivianAngleStockSafety(TestRivianAngleSafetyBase):

  LONGITUDINAL = False

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianAngleLongitudinalSafety(TestRivianAngleSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.LONG_CONTROL

  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x160, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120, 0x160), 2: (0x321,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321], 2: [0x100, 0x110, 0x120, 0x160]}


class TestRivianIgnition(common.CanIgnitionSafetyTest):
  DBC = "rivian_primary_actuator"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1}  # VDM_EpasPowerMode_Drive_On
  IGNITION_COUNTER_MOD = 15

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("VDM_OutputSignals", bus,
                                           {"VDM_OutputSigs_Counter": counter, "VDM_EpasPowerMode": value})


if __name__ == "__main__":
  unittest.main()
