import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, CanData, structs
from opendbc.car.rivian.carstate import CarState
from opendbc.car.rivian.fingerprints import FW_VERSIONS
from opendbc.car.rivian.riviancan import create_longitudinal
from opendbc.car.rivian.values import CAR, DBC, WMI, ModelLine, ModelYear, match_fw_to_car_fuzzy


class TestRivian(unittest.TestCase):
  def test_custom_fuzzy_fingerprinting(self):
    for platform in CAR:
      with self.subTest(platform=platform.name):
        for wmi in WMI:
          for line in ModelLine:
            for year in ModelYear:
              for bad in (True, False):
                vin = ["0"] * 17
                vin[:3] = wmi
                vin[3] = line.value
                vin[9] = year.value
                if bad:
                  vin[3] = "Z"
                vin = "".join(vin)

                matches = match_fw_to_car_fuzzy({}, vin, FW_VERSIONS)
                should_match = year in platform.config.years and not bad
                assert (matches == {platform}) == should_match, "Bad match"

  def test_rejected_long_echo_keeps_can_valid(self):
    # route c17ea97dc5472650/000000b6: the panda rejected a burst at startup (counters 1,1,1,1,1,1,2,2,3) and two frames
    # when the driver braked 2 min later (9, 10); counter-checking bus 192 took the car's CAN invalid -> canError
    CP = structs.CarParams(carFingerprint=CAR.RIVIAN_R1)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    bursts = [(1_000_000_000, [1, 1, 1, 1, 1, 1, 2, 2, 3]), (120_000_000_000, [9, 10])]

    def feed(cp):
      seen, valid = [], []
      for t0, counters in bursts:
        for i, cnt in enumerate(counters):
          addr, dat, _ = create_longitudinal(packer, cnt, 0.0, True)
          cp.update([(t0 + i * 10_000_000, [CanData(addr, dat, 192)])])
          seen += cp.vl_all["ACM_longitudinalRequest"]["ACM_longitudinalRequest_Counter"]
          valid.append(cp.can_valid)
      return seen, valid

    seen, valid = feed(CarState.get_can_parsers(CP)[Bus.loopback])
    assert all(valid)
    assert seen == [1, 1, 1, 1, 1, 1, 2, 2, 3, 9, 10]  # every rejected frame reaches the carcontroller's resend

    # the same frames with the counter checked, as before the fix: invalid at the brake press
    _, valid = feed(CANParser(DBC[CP.carFingerprint][Bus.pt], [("ACM_longitudinalRequest", float('nan'))], 192))
    assert not all(valid)
