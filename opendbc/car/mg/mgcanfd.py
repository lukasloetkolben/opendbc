from opendbc.car.crc import CRC8J1850


def mg_canfd_crc(dat: bytes | bytearray) -> int:
  crc = 0
  for byte in dat:
    crc = CRC8J1850[crc ^ byte]
  return crc


def mg_canfd_checksum(address: int, sig, d: bytearray) -> int:
  # frames are containers of 12 byte PDUs, the checksum covers the 7 PDU bytes after it
  checksum_byte = sig.start_bit // 8
  return mg_canfd_crc(d[checksum_byte + 1:checksum_byte + 8])
