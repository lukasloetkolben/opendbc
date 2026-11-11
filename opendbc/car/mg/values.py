from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries
from opendbc.car.lateral import AngleSteeringLimits


class MgFlags(IntFlag):
  CANFD = 1


class MgSafetyFlags(IntFlag):
  LONG_CONTROL = 1


@dataclass
class MgCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.vw_a]))


@dataclass
class MgPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'mg'})


class CAR(Platforms):
  MG_4_EV = MgPlatformConfig(
    [MgCarDocs("MG4 EV 2022-25")],
    CarSpecs(wheelbase=2.705, steerRatio=15.3),
    {Bus.pt: 'mg_canfd'},
    flags=MgFlags.CANFD,
  )
  MG_5_EV = MgPlatformConfig([MgCarDocs("MG 5 EV 2021")], CarSpecs(wheelbase=2.66, steerRatio=15.8))


# TODO: find a query the MG4 answers, it is fingerprinted on CAN until then
FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"\x10[\x00-\xff]{3}\x01",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_ECU_HARDWARE_NUMBER_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_ECU_HARDWARE_NUMBER_RESPONSE],
      bus=1,
    ),
  ],
)

class CarControllerParams:
  STEER_STEP = 2  # FVCM_HSC2_FrP03 message frequency 50Hz
  STEER_MAX = 300
  STEER_DELTA_UP = 6       # Max torque reached in 1.00s (STEER_MAX / (50Hz * 1.00))
  STEER_DELTA_DOWN = 10    # Min torque reached in 0.60s (STEER_MAX / (50Hz * 0.60))
  STEER_DRIVER_ALLOWANCE = 100  # allowed driver torque before start limiting
  STEER_DRIVER_MULTIPLIER = 2  # weight driver torque
  STEER_DRIVER_FACTOR = 100

  # CAN FD
  ANGLE_LIMITS = AngleSteeringLimits(
    90,  # deg
    ([0., 5., 25.], [2.5, 1.5, 0.4]),
    ([0., 5., 25.], [5.0, 2.0, 0.8]),
  )
  LKA_TORQUE_LIMIT = 200  # EPS torque limit while steering
  STEER_THRESHOLD = 10  # DriverTorque counts

  ACCEL_MAX = 1.0   # m/s^2
  ACCEL_MIN = -3.5  # m/s^2
  GAS_PRESSED_THRESHOLD = 5.0  # %, light pressure only reduces the one-pedal regen

  # ACC_CMD requests drive torque with AccTorqueReq and braking with AccAccelReq
  TORQUE_IDLE = 1696  # no drive torque
  TORQUE_MAX = 1751
  TORQUE_ZERO_ACCEL_BP = [35., 60., 82., 110.]  # km/h
  TORQUE_ZERO_ACCEL_V = [1700., 1702., 1704., 1707.]  # AccTorqueReq holding the speed on a flat road
  TORQUE_ACCEL_STEP = 0.028  # m/s^2 per AccTorqueReq count
  TORQUE_ACCEL_MIN = -0.3  # m/s^2, reached without drive torque
  BRAKE_ACCEL_ENTER = -0.4  # m/s^2
  BRAKE_ACCEL_EXIT = -0.2  # m/s^2

  def __init__(self, CP):
    pass


DBC = CAR.create_dbc_map()
