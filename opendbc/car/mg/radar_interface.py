from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.mg.values import DBC

# LeadDist is measured from ~4 m behind the front bumper, TODO: confirm with a tape measurement
RADAR_DIST_OFFSET = 4.0


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)

    # The harness has no access to the raw radar points, only to the radar's filtered ACC target
    self.rcp = None if CP.radarUnavailable else CANParser(DBC[CP.carFingerprint][Bus.pt], [("RADAR_OBJ", 10)], 2)

  def update(self, can_strings):
    if self.rcp is None:
      return super().update(None)

    self.rcp.update(can_strings)
    if len(self.rcp.vl_all["RADAR_OBJ"]["LeadStatus"]) == 0:
      return None

    ret = structs.RadarData()
    if not self.rcp.can_valid:
      ret.errors.canError = True
      return ret

    msg = self.rcp.vl["RADAR_OBJ"]
    if msg["LeadStatus"] == 0:
      self.pts.clear()
    else:
      if not self.pts:
        self.pts[0] = structs.RadarData.RadarPoint()
        self.pts[0].trackId = self.track_id
        self.track_id += 1

      self.pts[0].dRel = msg["LeadDist"] - RADAR_DIST_OFFSET
      self.pts[0].yRel = msg["LeadLat"]
      self.pts[0].vRel = msg["LeadVrel"]

    ret.points = list(self.pts.values())
    return ret
