"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections import deque

import numpy as np

from opendbc.car import rate_limit, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.rivian import riviancan_ext
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP

# EPAS absolute angle command limit (EPAS_High_Angle_Cmd_Err)
EPAS_MAX_ANGLE_BP = [0.0, 2.78, 5.56, 8.33, 12.50, 16.67, 22.22, 27.78]  # m/s
EPAS_MAX_ANGLE_V = [500, 500, 250, 150, 85, 56, 40, 25]  # deg
EPAS_MAX_ANGLE_MARGIN = 0.98

# EPAS angle rate limit, the mean rate over the last 0.16 s (EPAS_High_Actual_Angle_Rate_Err)
EPAS_MAX_ANGLE_RATE_BP = [5.56, 8.33, 12.50, 16.67]  # m/s
EPAS_MAX_ANGLE_RATE_V = [4.50, 1.50, 0.60, 0.18]  # deg/frame
EPAS_MAX_ANGLE_RATE_MARGIN = 0.94
EPAS_ANGLE_RATE_WINDOW = 16  # frames

# stay inside the lateral jerk limit of the safety, which is checked at CAN resolution
SAFETY_MAX_ANGLE_DELTA_MARGIN = 0.9


class CarControllerParamsSP:
  STEER_STEP = 1  # ACM_SteeringControl is sent at 100 Hz

  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    # EPAS faults above this angle
    500,  # deg
    # limit the angle rate for low speed comfort
    MAX_ANGLE_RATE=2.5,  # deg/10ms frame
  )


def get_safety_CP():
  # the lateral limits use the platform's vehicle model to match the safety
  from opendbc.car.rivian.interface import CarInterface
  return CarInterface.get_non_essential_params("RIVIAN_R1")


class AngleControlCarController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.angle_control = bool(CP_SP.flags & RivianFlagsSP.ANGLE_CONTROL_UPGRADE)

    # vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

    self.apply_angle_last = 0.
    # the EPAS evaluates the commanded angle rate at all times, so the sent angle is tracked while inactive too
    self.angle_window: deque[float] = deque([0.] * EPAS_ANGLE_RATE_WINDOW, maxlen=EPAS_ANGLE_RATE_WINDOW)

  def apply_angle_limits(self, apply_angle: float, CS, lat_active: bool) -> float:
    if not lat_active:
      # angle is current angle when inactive
      steer_angle_max = CarControllerParamsSP.ANGLE_LIMITS.STEER_ANGLE_MAX
      return float(np.clip(CS.out.steeringAngleDeg, -steer_angle_max, steer_angle_max))

    v_ego = max(CS.out.vEgoRaw, 1.0)
    # use the speed in 1 s while accelerating, so the jerk limit has time to unwind before the lateral accel limit shrinks
    v_lookahead = max(CS.out.vEgoRaw + max(CS.out.aEgo, 0.0), 1.0)

    # *** max lateral accel limit ***
    max_angle = get_max_angle_vm(v_lookahead, self.VM, CarControllerParamsSP)
    apply_angle = float(np.clip(apply_angle, -max_angle, max_angle))

    # *** max lateral jerk limit ***
    max_angle_delta = min(get_max_angle_delta_vm(v_lookahead, self.VM, CarControllerParamsSP), CarControllerParamsSP.ANGLE_LIMITS.MAX_ANGLE_RATE)
    apply_angle = rate_limit(apply_angle, self.apply_angle_last, -max_angle_delta, max_angle_delta)

    # *** EPAS limits, exceeding them faults the EPAS ***
    epas_max_angle = float(np.interp(CS.out.vEgoRaw, EPAS_MAX_ANGLE_BP, EPAS_MAX_ANGLE_V)) * EPAS_MAX_ANGLE_MARGIN
    apply_angle = float(np.clip(apply_angle, -epas_max_angle, epas_max_angle))

    epas_max_angle_rate = float(np.interp(CS.out.vEgoRaw, EPAS_MAX_ANGLE_RATE_BP, EPAS_MAX_ANGLE_RATE_V))
    epas_max_angle_delta = epas_max_angle_rate * EPAS_ANGLE_RATE_WINDOW * EPAS_MAX_ANGLE_RATE_MARGIN
    apply_angle = float(np.clip(apply_angle, self.angle_window[0] - epas_max_angle_delta, self.angle_window[0] + epas_max_angle_delta))

    # *** safety limits ***
    safety_max_angle_delta = get_max_angle_delta_vm(v_ego, self.VM, CarControllerParamsSP) * SAFETY_MAX_ANGLE_DELTA_MARGIN
    return float(np.clip(apply_angle, self.apply_angle_last - safety_max_angle_delta, self.apply_angle_last + safety_max_angle_delta))

  def create_angle_control(self, packer, frame: int, CC: structs.CarControl, CS, lat_active: bool) -> list[CanData]:
    if not self.angle_control:
      return []

    # the EPAS releases angle control when the driver overrides, wait until the driver reduces the steering force to start steering
    lat_active = lat_active and not CS.out.steeringDisengage

    self.apply_angle_last = self.apply_angle_limits(CC.actuators.steeringAngleDeg, CS, lat_active)
    # the angle is sent in 0.1 deg
    self.angle_window.append(round(self.apply_angle_last, 1))

    return [
      riviancan_ext.create_angle_steering(packer, frame, self.apply_angle_last, lat_active),
      riviancan_ext.create_acm_status(packer, frame, lat_active),
    ]
