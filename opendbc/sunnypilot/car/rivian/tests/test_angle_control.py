"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR, DBC
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP, RivianSafetyFlagsSP

SteerControlType = structs.CarParams.SteerControlType


class TestRivianAngleControl(unittest.TestCase):
  def _interface(self, angle_control):
    fingerprint = gen_empty_fingerprint()
    if angle_control:
      fingerprint[1][0x1310] = 8
    CP = CarInterface.get_params(CAR.RIVIAN_R1, fingerprint, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RIVIAN_R1, fingerprint, [], False, False, False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    return CI

  def _steer(self, CI, speed, angle):
    CI.CS.out.vEgoRaw = speed
    CC = structs.CarControl(enabled=True, latActive=True)
    CC.actuators.torque = 1.
    CC.actuators.steeringAngleDeg = angle
    return CI.apply(CC.as_reader(), structs.CarControlSP(), 0)[1]

  def test_car_params(self):
    for angle_control in (False, True):
      with self.subTest(angle_control=angle_control):
        CI = self._interface(angle_control)
        self.assertEqual(SteerControlType.angle if angle_control else SteerControlType.torque, CI.CP.steerControlType)
        # sunnypilot picks the lateral controller from the tune first
        self.assertEqual("pid" if angle_control else "torque", CI.CP.lateralTuning.which())
        self.assertEqual(angle_control, bool(CI.CP_SP.flags & RivianFlagsSP.ANGLE_CONTROL_UPGRADE))
        self.assertEqual(RivianSafetyFlagsSP.ANGLE_CONTROL if angle_control else 0, CI.CP_SP.safetyParam)

  def test_steering_msgs(self):
    # without the upgrade the torque overlay steers, and the stock ACM_Status and ACM_SteeringControl are never replaced
    for angle_control in (False, True):
      with self.subTest(angle_control=angle_control):
        CI = self._interface(angle_control)
        parser = CANParser(DBC[CAR.RIVIAN_R1][Bus.pt], [("ACM_lkaHbaCmd", 100), ("ACM_SteeringControl", 100), ("ACM_Status", 100)], 0)
        for frame in range(10):
          can_sends = self._steer(CI, 20., 5.)
          parser.update([(frame * 10_000_000, can_sends)])

        self.assertEqual(angle_control, {0x100, 0x110} <= {addr for addr, _, _ in can_sends})
        self.assertEqual(not angle_control, parser.vl["ACM_lkaHbaCmd"]["ACM_lkaActToi"] == 1)
        self.assertEqual(not angle_control, parser.vl["ACM_lkaHbaCmd"]["ACM_lkaStrToqReq"] > 0)
        self.assertEqual(angle_control, parser.vl["ACM_SteeringControl"]["ACM_EacEnabled"] == 1)
        self.assertEqual(angle_control, parser.vl["ACM_Status"]["ACM_FeatureStatus"] == 2)

  def test_angle_limits(self):
    # the safety accepts any limited angle request
    packer = CANPacker(DBC[CAR.RIVIAN_R1][Bus.pt])
    safety = libsafety_py.libsafety
    self.addCleanup(safety.set_current_safety_param_sp, 0)
    for speed in (0., 5., 15., 40.):
      with self.subTest(speed=speed):
        CI = self._interface(True)
        safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
        safety.set_safety_hooks(CI.CP.safetyConfigs[0].safetyModel.raw, CI.CP.safetyConfigs[0].safetyParam)
        safety.init_tests()
        for frame in range(1000):
          speed_msgs = {
            "ESP_Status": {"ESP_Vehicle_Speed": speed * 3.6, "ESP_Vehicle_Speed_Q": 1, "ESP_Status_Counter": frame % 15},
            "VDM_PropStatus": {"VDM_VehicleSpeed": speed * 3.6, "VDM_VehicleSpeedQ": 1, "VDM_PropStatus_Counter": frame % 15},
          }
          for name, values in speed_msgs.items():
            addr, dat, bus = packer.make_can_msg(name, 0, values)
            self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
          safety.set_controls_allowed(True)
          safety.set_timer(frame * 10_000)

          for addr, dat, bus in self._steer(CI, speed, 600. if frame < 500 else -600.):
            self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), f"{frame=} {addr=:#x}")


if __name__ == "__main__":
  unittest.main()
