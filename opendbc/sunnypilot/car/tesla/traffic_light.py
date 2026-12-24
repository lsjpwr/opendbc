"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.can.parser import CANParser
from opendbc.car import structs
from opendbc.car.tesla.values import CANBUS

TrafficLight = structs.CarStateSP.TrafficLight

DAS_ROAD = 0x25D
TRAFFIC_LIGHT = 3  # DAS_roadControlType
SOURCES = {1: TrafficLight.Source.map, 2: TrafficLight.Source.vision, 3: TrafficLight.Source.mapAndVision}
COLORS = {1: TrafficLight.Color.red, 2: TrafficLight.Color.green, 3: TrafficLight.Color.yellow, 4: TrafficLight.Color.off}

MAX_AGE_NS = 1_000_000_000  # DAS_road repeats every 0.5 s while nothing changes
EMPTY_UPDATE_NS = 20_000_000  # how long card.py waits for a CAN packet before it updates without one
# the distance wraps: 254, 253 and 252 follow 0 as the car goes 1 to 3 m past the line, and a light that far away reads the same
AMBIGUOUS_DISTANCE = 252


class TrafficLightParser(CANParser):
  """The traffic light the Autopilot computer reports in DAS_road. For display only: the frame doesn't say whether the
  light is for the car's own lane, and it can flicker between colors at a standstill."""
  def __init__(self, dbc_name: str):
    # nan: a car that never sends DAS_road keeps canValid
    super().__init__(dbc_name, [("DAS_road", float("nan"))], CANBUS.autopilot_party)
    self.empty_updates = 0

  def update(self, strings, sendcan: bool = False):
    self.empty_updates = 0 if strings else self.empty_updates + 1
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]
    # CANParser decodes a frame of any length. Some cars are reported to send 8 bytes on this address, unchecked so far
    size = self.message_states[DAS_ROAD].size
    return super().update([(t, [f for f in frames if f[0] == DAS_ROAD and len(f[1]) == size]) for t, frames in strings], sendcan)

  def traffic_light(self) -> structs.CarStateSP.TrafficLight:
    road = self.vl["DAS_road"]
    ret = TrafficLight()
    ret.monoTime = self.ts_nanos["DAS_road"]["DAS_trafficLightColor"]
    # with CAN down no packet moves the time on, so the empty updates count as age
    age = self._last_update_nanos - ret.monoTime + self.empty_updates * EMPTY_UPDATE_NS
    ret.valid = ret.monoTime > 0 and age <= MAX_AGE_NS
    if ret.valid and road["DAS_roadControlType"] == TRAFFIC_LIGHT:
      ret.color = COLORS.get(int(road["DAS_trafficLightColor"]), TrafficLight.Color.none)
      ret.source = SOURCES.get(int(road["DAS_roadControlSource"]), TrafficLight.Source.none)
      if road["DAS_stopLineDist"] < AMBIGUOUS_DISTANCE:
        ret.stopLineDistance = road["DAS_stopLineDist"]
    return ret
