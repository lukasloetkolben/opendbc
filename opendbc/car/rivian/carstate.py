import copy
import math
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase, V_CRUISE_MAX
from opendbc.car.rivian.values import DBC, GEAR_MAP, RivianFlags
from opendbc.car.common.conversions import Conversions as CV

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

# set speed range with the longitudinal harness upgrade (as sunnypilot rx-master)
MAX_SET_SPEED = 85 * CV.MPH_TO_MS
MIN_SET_SPEED = 20 * CV.MPH_TO_MS
LONG_PRESS_FRAMES = 66  # 0.66 s at 100 Hz


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.last_speed = V_CRUISE_MAX

    self.acm_lka_hba_cmd: dict | None = None
    self.sccm_wheel_touch: dict | None = None
    self.vdm_adas_status: list[dict] | None = None
    self.hands_on_level = 0
    self.eac_status = 0
    self.eac_error_code = 0
    self.long_cmd_rejected_counter = 0
    self.long_cmd_rejected_updated = False

    # longitudinal harness upgrade: set speed from the right wheel buttons
    self.set_speed = 10.
    self.increase_button = False
    self.decrease_button = False
    self.increase_counter = 0
    self.decrease_counter = 0
    self.distance_button = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_adas = can_parsers[Bus.adas]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp.vl["ESP_Status"]["ESP_Vehicle_Speed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = abs(ret.vEgoRaw) < 0.01
    conversion = CV.KPH_TO_MS if cp_adas.vl["Cluster"]["Cluster_Unit"] == 0 else CV.MPH_TO_MS
    ret.vEgoCluster = cp_adas.vl["Cluster"]["Cluster_VehicleSpeed"] * conversion

    # Gas pedal
    ret.gasPressed = cp.vl["VDM_PropStatus"]["VDM_AcceleratorPedalPosition"] > 0

    # Brake pedal
    ret.brakePressed = cp.vl["iBESP2"]["iBESP2_BrakePedalApplied"] == 1

    # Steering wheel
    ret.steeringAngleDeg = cp.vl["EPAS_AdasStatus"]["EPAS_InternalSas"]
    ret.steeringRateDeg = cp.vl["EPAS_AdasStatus"]["EPAS_SteeringAngleSpeed"]
    ret.steeringTorque = cp.vl["EPAS_SystemStatus"]["EPAS_TorsionBarTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 1.0, 5)

    self.eac_status = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacStatus"])
    self.eac_error_code = int(cp.vl["EPAS_AdasStatus"]["EPAS_EacErrorCode"])
    self.hands_on_level = int(cp.vl["EPAS_SystemStatus"]["EPAS_HandsOnLevel"])

    # stock ACM shows EAC errors while angle control is inactive, only fault while it is active
    ret.steerFaultTemporary = (self.eac_status == 2 and self.eac_error_code != 0) or cp.vl["EPAS_SystemStatus"]["H_CAN_EPSS_ToiFlt"] != 0
    ret.steerFaultPermanent = self.eac_status == 4
    # the EPAS reports a dedicated error when the driver overrides the angle request
    ret.steeringDisengage = self.eac_status == 2 and self.eac_error_code == 12  # EPAS_Hands_On_Detn_Err

    # Cruise state
    ret.cruiseState.enabled = cp_cam.vl["ACM_Status"]["ACM_FeatureStatus"] == 1
    # TODO: find cruise set speed on CAN
    ret.cruiseState.speed = self.last_speed * CV.KPH_TO_MS
    if not self.CP.openpilotLongitudinalControl:
      ret.cruiseState.speed = -1
    ret.cruiseState.available = True  # cp.vl["VDM_AdasSts"]["VDM_AdasInterfaceStatus"] == 1
    ret.cruiseState.standstill = cp.vl["VDM_AdasSts"]["VDM_AdasVehicleHoldStatus"] == 1

    # ACM_Status->ACM_FaultSupervisorState normally 1, appears to go to 3 when either:
    # 1. car in park/not in drive (normal)
    # 2. something (message from another ECU) ACM relies on is faulty
    #  * ACM_FaultStatus will stay 0 since ACM itself isn't faulted
    # TODO: ACM_FaultStatus hasn't been seen high yet, but log anyway
    ret.accFaulted = (cp_cam.vl["ACM_Status"]["ACM_FaultStatus"] == 1 or
                      # VDM_AdasFaultStatus=Brk_Intv is the default for some reason
                      # VDM_AdasFaultStatus=Cntr_Fault isn't fully understood, but we've seen it in the wild
                      # VDM_AdasFaultStatus=Imps_Cmd was seen when sending it rapidly changing ACC enable commands, or when ACC command drops out
                      cp.vl["VDM_AdasSts"]["VDM_AdasFaultStatus"] in (2, 3))  # 2=Cntr_Fault, 3=Imps_Cmd

    # Gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl["VDM_PropStatus"]["VDM_Prndl_Status"]), GearShifter.unknown)

    # Doors and seatbelt
    # GEN2 has no CAN signal for these, but stock ACC already handles disengaging
    # door locks prevent opening while driving
    # on standstill, stock ACC disengages when a door is opened or seatbelt is unbuckled
    if not (self.CP.flags & RivianFlags.GEN2):
      ret.doorOpen = any(cp_adas.vl["IndicatorLights"][door] != 2 for door in ("RearDriverDoor", "FrontPassengerDoor", "DriverDoor", "RearPassengerDoor"))
      ret.seatbeltUnlatched = cp.vl["RCM_Status"]["RCM_Status_IND_WARN_BELT_DRIVER"] != 0

    # Blinkers
    ret.leftBlinker = cp_adas.vl["IndicatorLights"]["TurnLightLeft"] in (1, 2)
    ret.rightBlinker = cp_adas.vl["IndicatorLights"]["TurnLightRight"] in (1, 2)

    # Blindspot
    # ret.leftBlindspot = False
    # ret.rightBlindspot = False

    # AEB
    ret.stockAeb = cp_cam.vl["ACM_AebRequest"]["ACM_EnableRequest"] != 0

    # Messages needed by carcontroller
    self.acm_lka_hba_cmd = copy.copy(cp_cam.vl["ACM_lkaHbaCmd"])
    if not (self.CP.flags & RivianFlags.GEN2):
      self.sccm_wheel_touch = copy.copy(cp.vl["SCCM_WheelTouch"])
    # This message can lag and send two messages at once, make sure we forward all of them
    adas_status_msgs = cp.vl_all["VDM_AdasSts"]
    self.vdm_adas_status = [dict(zip(adas_status_msgs, vals, strict=True)) for vals in zip(*adas_status_msgs.values(), strict=True)]
    # our own longitudinal frames the panda rejected (bus 192 echo)
    rejected = can_parsers[Bus.loopback].vl_all["ACM_longitudinalRequest"]["ACM_longitudinalRequest_Counter"]
    self.long_cmd_rejected_updated = len(rejected) > 0
    if self.long_cmd_rejected_updated:
      self.long_cmd_rejected_counter = int(rejected[-1])

    if self.CP.flags & RivianFlags.LONGITUDINAL_HARNESS_UPGRADE:
      self.update_harness_upgrade(ret, can_parsers)

    return ret

  def update_harness_upgrade(self, ret: structs.CarState, can_parsers) -> None:
    # park assist CAN forwarded by the longitudinal harness upgrade (port of sunnypilot rx-master carstate_ext)
    cp_park = can_parsers[Bus.alt]

    ret.leftBlindspot = cp_park.vl["BSM_BlindSpotIndicator_Fwd"]["BSM_BlindSpotIndicator_Left"] != 0
    ret.rightBlindspot = cp_park.vl["BSM_BlindSpotIndicator_Fwd"]["BSM_BlindSpotIndicator_Right"] != 0

    if not self.CP.openpilotLongitudinalControl:
      return

    # right scroll wheel: following distance (personality), one event per detent
    right_scroll = cp_park.vl["WheelButtons_Fwd"]["RightButton_Scroll"]
    if right_scroll != 255:
      if self.distance_button != right_scroll:
        ret.buttonEvents = [structs.CarState.ButtonEvent(pressed=False, type=ButtonType.gapAdjustCruise)]
      self.distance_button = right_scroll

    # right button left / right click: set speed -/+ 1, held: to the next 10 km/h (5 mph) step every 0.66 s
    prev_increase_button, prev_decrease_button = self.increase_button, self.decrease_button
    self.increase_button = cp_park.vl["WheelButtons_Fwd"]["RightButton_RightClick"] == 2
    self.decrease_button = cp_park.vl["WheelButtons_Fwd"]["RightButton_LeftClick"] == 2
    self.increase_counter = self.increase_counter + 1 if self.increase_button else 0
    self.decrease_counter = self.decrease_counter + 1 if self.decrease_button else 0

    metric = can_parsers[Bus.adas].vl["Cluster"]["Cluster_Unit"] == 0
    conversion = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
    long_press_step = 10.0 if metric else 5.0
    set_speed_converted = self.set_speed / conversion

    if self.increase_button:
      if self.increase_counter % LONG_PRESS_FRAMES == 0:
        self.set_speed = math.ceil((set_speed_converted + 1) / long_press_step) * long_press_step * conversion
      elif not prev_increase_button:
        self.set_speed += conversion

    if self.decrease_button:
      if self.decrease_counter % LONG_PRESS_FRAMES == 0:
        self.set_speed = math.floor((set_speed_converted - 1) / long_press_step) * long_press_step * conversion
      elif not prev_decrease_button:
        self.set_speed -= conversion

    if not ret.cruiseState.enabled:
      self.set_speed = ret.vEgoCluster

    # VDM_UserAdasRequest: 0=IDLE, 1=UP_1, 2=UP_2, 3=DOWN_1, 4=DOWN_2. Like the stock ACC, stalk down sets the
    # current speed but never lowers the set speed
    if int(can_parsers[Bus.pt].vl["VDM_AdasSts"]["VDM_UserAdasRequest"]) in (3, 4):
      self.set_speed = max(self.set_speed, ret.vEgoCluster)

    self.set_speed = max(MIN_SET_SPEED, min(self.set_speed, MAX_SET_SPEED))
    ret.cruiseState.speed = self.set_speed

  @staticmethod
  def get_can_parsers(CP):
    # 192 = safety-rejected TX echo of bus 0. Only the frames the panda blocked show up there (a burst at startup, one
    # when the driver brakes), so their counter never runs in order: checking it marks the whole car's CAN invalid and
    # disengages with canError, and drops the very frames the carcontroller resends.
    loopback = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_longitudinalRequest", float('nan'))], 192)
    for state in loopback.message_states.values():
      state.ignore_counter = True
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 1),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
      Bus.loopback: loopback,
      **({Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.alt], [], 1)} if CP.flags & RivianFlags.LONGITUDINAL_HARNESS_UPGRADE else {}),
    }
