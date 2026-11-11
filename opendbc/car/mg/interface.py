from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mg.carcontroller import CarController
from opendbc.car.mg.carstate import CarState
from opendbc.car.mg.radar_interface import RadarInterface
from opendbc.car.mg.values import CarControllerParams, MgFlags, MgSafetyFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mg"

    ret.steerActuatorDelay = 0.3
    ret.radarUnavailable = True

    if ret.flags & MgFlags.CANFD:
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mgCanfd)]

      ret.steerControlType = structs.CarParams.SteerControlType.angle

      ret.alphaLongitudinalAvailable = True
      if alpha_long:
        ret.openpilotLongitudinalControl = True
        ret.safetyConfigs[0].safetyParam |= MgSafetyFlags.LONG_CONTROL.value

      ret.pcmCruise = not ret.openpilotLongitudinalControl
      ret.longitudinalTuning.kiV = [0.15]
    else:
      ret.dashcamOnly = True

      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mg)]

      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

      ret.steerControlType = structs.CarParams.SteerControlType.torque
      ret.alphaLongitudinalAvailable = False

    return ret
