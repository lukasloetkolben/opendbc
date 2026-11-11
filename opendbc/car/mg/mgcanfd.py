import numpy as np

from opendbc.car.crc import CRC8J1850
from opendbc.car.mg.values import CarControllerParams

# ACC_CMD AccSysSts
ACC_STANDBY = 1
ACC_ACTIVE = 2
ACC_STANDSTILL_ACTIVE = 5


def create_lka_cmd(packer, frame, apply_angle, lat_active):
  torque_limit = CarControllerParams.LKA_TORQUE_LIMIT if lat_active else 0
  values = {
    "PDU_HEADER_0": 0x02090708,
    "ROLLING_COUNTER": frame % 15,
    "LKACmdSts": 4 if lat_active else 0,
    "LKACmd": apply_angle,
    "SET_ME_X801FFFFF": 0x801FFFFF,
    "PDU_HEADER_1": 0x02091108,
    "LKAReqToqA": torque_limit,
    "LKAReqToqB": -torque_limit,
  }
  return packer.make_can_msg("LKA_CMD", 0, values)


def create_lka_state(packer, lka_state):
  # forward the stock message without its hands on wheel warning
  values = {f"Raw{i:02d}": lka_state[f"Raw{i:02d}"] for i in range(12)}
  values["HandsOnWarnLvl"] = 1
  return packer.make_can_msg("LKA_STATE", 0, values)


def create_cruise_buttons(packer, counter):
  # no button pressed
  values = {
    "PDU_HEADER": 0x11000008,
    "ROLLING_COUNTER": counter,
    "SET_ME_X8000FFFF": 0x8000FFFF,
  }
  return packer.make_can_msg("CRUISE_BUTTONS", 2, values)


def get_torque_req(accel, v_ego):
  P = CarControllerParams
  zero_accel_torque = np.interp(v_ego * 3.6, P.TORQUE_ZERO_ACCEL_BP, P.TORQUE_ZERO_ACCEL_V)
  return int(np.clip(round(zero_accel_torque + accel / P.TORQUE_ACCEL_STEP), P.TORQUE_IDLE, P.TORQUE_MAX))


def create_acc_cmd(packer, frame, acc_sts, go_req, accel, decel_req, torque_act, torque_req, set_speed, lead_visible, gap_bars):
  counter = (frame // 2) % 15
  values = {
    "PDU_HEADER_0": 0x02340508,
    "ROLLING_COUNTER": counter,
    "AccSysSts": acc_sts,
    "AccGoReq": go_req,
    "AccDecelReq": decel_req,
    "AccAccelReq": accel,
    "SET_ME_XFFFFFFF": 0xFFFFFFF,

    "PDU_HEADER_1": 0x02340908,
    "ROLLING_COUNTER_1": counter,
    "SET_ME_X3": 0x3,
    "SET_ME_X6A0F": 0x6A0F,
    "SET_ME_XFFFFFFFF": 0xFFFFFFFF,

    "PDU_HEADER_2": 0x02341108,
    "AccSetSpeed": set_speed,
    "AccLeadDetected": lead_visible,
    "AccLeadDetected2": 3 if lead_visible else 0,
    "AccGapBars": gap_bars,

    "PDU_HEADER_3": 0x02342208,
    "ROLLING_COUNTER_2": counter,
    "SET_ME_XF": 0xF,
    "SET_ME_XFFFFFFFF_2": 0xFFFFFFFF,
    "SET_ME_X3_2": 0x3,
    "AccTorqueAct": torque_act,
    "AccTorqueReq": torque_req,
  }

  # the packer fills in the checksum of the first PDU only
  dat = packer.make_can_msg("ACC_CMD", 0, values)[1]
  values["CHECKSUM_1"] = mg_canfd_crc(dat[17:24])
  values["CHECKSUM_2"] = mg_canfd_crc(dat[41:48])
  return packer.make_can_msg("ACC_CMD", 0, values)


def mg_canfd_crc(dat: bytes | bytearray) -> int:
  crc = 0
  for byte in dat:
    crc = CRC8J1850[crc ^ byte]
  return crc


def mg_canfd_checksum(address: int, sig, d: bytearray) -> int:
  # frames are containers of 12 byte PDUs, the checksum covers the 7 PDU bytes after it
  checksum_byte = sig.start_bit // 8
  return mg_canfd_crc(d[checksum_byte + 1:checksum_byte + 8])
