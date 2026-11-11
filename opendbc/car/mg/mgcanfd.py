from opendbc.car.crc import CRC8J1850
from opendbc.car.mg.values import CarControllerParams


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


def mg_canfd_crc(dat: bytes | bytearray) -> int:
  crc = 0
  for byte in dat:
    crc = CRC8J1850[crc ^ byte]
  return crc


def mg_canfd_checksum(address: int, sig, d: bytearray) -> int:
  # frames are containers of 12 byte PDUs, the checksum covers the 7 PDU bytes after it
  checksum_byte = sig.start_bit // 8
  return mg_canfd_crc(d[checksum_byte + 1:checksum_byte + 8])
