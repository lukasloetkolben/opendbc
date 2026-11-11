from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mg.values import DBC, MgFlags, CarControllerParams
from opendbc.car.common.conversions import Conversions as CV

GearShifter = structs.CarState.GearShifter

GEAR_MAP = {
  0: GearShifter.unknown,
  15: GearShifter.park,
  14: GearShifter.reverse,
  13: GearShifter.neutral,
  **{i: GearShifter.drive for i in range(1, 9)},
}

GEAR_MAP_CANFD = {
  1: GearShifter.park,
  2: GearShifter.reverse,
  3: GearShifter.neutral,
  4: GearShifter.drive,
}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.lka_state: list[dict] = []

  def update(self, can_parsers) -> structs.CarState:
    if self.CP.flags & MgFlags.CANFD:
      return self.update_canfd(can_parsers)

    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp.vl["SCS_HSC2_FrP19"]["VehSpdAvgHSC2"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = cp.vl["SCS_HSC2_FrP24"]["VehSdslStsHSC2"] == 1

    # Gas pedal
    ret.gasPressed = cp.vl["GW_HSC2_HCU_FrP00"]["EPTAccelActuPosHSC2"] > 0

    # Brake pedal
    ret.brakePressed = cp.vl["EHBS_HSC2_FrP00"]["BrkPdlAppdHSC2"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["SAS_HSC2_FrP00"]["StrgWhlAngHSC2"]
    ret.steeringRateDeg = cp.vl["SAS_HSC2_FrP00"]["StrgWhlAngGrdHSC2"]
    ret.steeringTorque = cp.vl["EPS_HSC2_FrP03"]["DrvrStrgDlvrdToqHSC2"]
    ret.steeringTorqueEps = cp.vl["EPS_HSC2_FrP03"]["ChLKARespToqHSC2"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 1.0, 5)

    ret.steerFaultTemporary = cp_cam.vl["FVCM_HSC2_FrP02"]["LDWSysFltStsHSC2"] != 0

    # Cruise state
    ret.cruiseState.enabled = cp.vl["RADAR_HSC2_FrP00"]["ACCSysSts_RadarHSC2"] in (2, 3)  # Active, Override
    ret.cruiseState.available = cp.vl["RADAR_HSC2_FrP00"]["ACCSysSts_RadarHSC2"] != 0
    ret.cruiseState.standstill = False
    ret.cruiseState.speed = cp.vl["RADAR_HSC2_FrP02"]["ACCDrvrSelTrgtSpd_RadarHSC2"] * CV.KPH_TO_MS

    ret.accFaulted = cp.vl["RADAR_HSC2_FrP00"]["ACCSysFltSts_SCSHSC2"] != 0

    # Gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl["GW_HSC2_ECM_FrP04"]["TrEstdGearHSC2"]), GearShifter.unknown)

    # Doors
    ret.doorOpen = any([cp.vl["GW_HSC2_BCM_FrP04"]["DrvrDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["FrtPsngDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["RLDoorOpenStsHSC2"],
                        cp.vl["GW_HSC2_BCM_FrP04"]["RRDoorOpenStsHSC2"]])

    # Blinkers
    ret.leftBlinker = cp.vl["GW_HSC2_BCM_FrP04"]["DircnIndLampSwStsHSC2"] == 1
    ret.rightBlinker = cp.vl["GW_HSC2_BCM_FrP04"]["DircnIndLampSwStsHSC2"] == 2

    # Seatbelt
    ret.seatbeltUnlatched = cp.vl["GW_HSC2_SDM_FrP00"]["DrvrSbltAtcHSC2"] != 1

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp.vl["ESP_SPEED"]["VehSpdAvg"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.vEgoCluster = cp.vl["CLUSTER_SPEED"]["VehSpdDisplay"] * CV.KPH_TO_MS
    # ESP_SPEED.Standstill is also set while creeping
    ret.standstill = cp.vl["ESP_SPEED"]["VehSpdAvg"] < 0.1
    ret.yawRate = cp.vl["ESP_ACCEL"]["YawRate"] * CV.DEG_TO_RAD

    # Gas pedal
    ret.gasPressed = cp.vl["GAS_PEDAL"]["GasPdlPos"] > CarControllerParams.GAS_PRESSED_THRESHOLD

    # Brake pedal
    ret.brakePressed = cp.vl["GAS_PEDAL"]["BrkPdlSw"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["STEER_ANGLE"]["StrgWhlAng"]
    ret.steeringRateDeg = cp.vl["STEER_ANGLE"]["StrgWhlAngRate"]
    ret.steeringTorque = cp.vl["TURN_SIGNALS"]["DriverTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_THRESHOLD, 5)
    # TODO: find the steering fault signal

    # Cruise state
    acc_cmd = cp_cam.vl["ACC_CMD"]
    ret.accFaulted = acc_cmd["AccFault"] == 1
    ret.cruiseState.enabled = acc_cmd["AccSysSts"] in (2, 3, 4, 5, 6)  # Active, Override, Brake Only, Standstill Active/Wait
    ret.cruiseState.available = acc_cmd["AccSysSts"] != 0
    ret.cruiseState.speed = acc_cmd["AccSetSpeed"] * CV.KPH_TO_MS

    # This message is forwarded to hide the stock hands on wheel warning, make sure we forward all of them
    lka_state_msgs = cp_cam.vl_all["LKA_STATE"]
    self.lka_state = [dict(zip(lka_state_msgs, vals, strict=True)) for vals in zip(*lka_state_msgs.values(), strict=True)]

    # Gear
    ret.gearShifter = GEAR_MAP_CANFD.get(int(cp.vl["GEAR"]["ShftLvrPos"]), GearShifter.unknown)

    # Doors
    ret.doorOpen = any([cp.vl["DOORS"]["DrvrDoorOpen"],
                        cp.vl["DOORS"]["FrontPsngDoorOpen"],
                        cp.vl["DOORS"]["RearLeftDoorOpen"],
                        cp.vl["DOORS"]["RearRightDoorOpen"]])

    # Blinkers
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["TURN_SIGNALS"]["TurnIndLeft"] == 1,
                                                                      cp.vl["TURN_SIGNALS"]["TurnIndRight"] == 1)

    # Seatbelt
    ret.seatbeltUnlatched = cp.vl["ESP_SPEED"]["DrvrSbltUnbuckled"] == 1

    return ret

  @staticmethod
  def get_can_parsers(CP):
    cam_messages = [("LKA_STATE", 50)] if CP.flags & MgFlags.CANFD else []
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
    }
