"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""


def create_angle_steering(packer, frame, angle, active):
  values = {
    "ACM_SteeringControl_Counter": frame % 15,
    "ACM_SteeringAngleRequest": angle,
    "ACM_EacEnabled": 1 if active else 0,
    "ACM_HapticRequired": 0,
  }

  return packer.make_can_msg("ACM_SteeringControl", 0, values)


def create_acm_status(packer, frame, active):
  values = {
    "ACM_Status_Counter": frame % 15,
    # the EPAS only accepts external angle control while the ACM reports highway assist
    "ACM_FeatureStatus": 2 if active else 0,
    "ACM_FaultStatus": 0,
    "ACM_FaultSupervisorState": 0,
    "ACM_Unkown1": 0,
  }

  return packer.make_can_msg("ACM_Status", 0, values)
