import math
import unittest

from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS
from opendbc.sunnypilot.car.tesla.traffic_light import DAS_ROAD, EMPTY_UPDATE_NS, MAX_AGE_NS

T0 = 10_000_000_000

# frames a Model Y Juniper with HW4 and basic Autopilot sent
RED_5M = bytes.fromhex("181c05394024")
GREEN_46M = bytes.fromhex("181c2e2a4604")
GREEN_254 = bytes.fromhex("081cfe024004")
NOTHING = bytes.fromhex("0000fe004000")
T_JUNCTION_7M = bytes.fromhex("18b407384600")


class TestTrafficLight(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, "TESLA_MODEL_Y"))

  def light(self, *frames, t=T0, bus=CANBUS.autopilot_party):
    return self.CI.update([(t, [(DAS_ROAD, dat, bus) for dat in frames])])[1].trafficLight

  def test_real_frames(self):
    for dat, color, source, distance in ((RED_5M, "red", "vision", 5), (GREEN_46M, "green", "vision", 46)):
      light = self.light(dat)
      self.assertEqual((light.valid, light.color, light.source, light.stopLineDistance, light.monoTime), (True, color, source, distance, T0))

  def test_no_distance_once_past_the_line(self):
    for raw in (252, 253, 254, 255):
      light = self.light(GREEN_254[:2] + bytes([raw]) + GREEN_254[3:])
      self.assertEqual((light.valid, light.color), (True, "green"))
      self.assertTrue(math.isnan(light.stopLineDistance), raw)
    self.assertEqual(self.light(GREEN_254[:2] + bytes([251]) + GREEN_254[3:]).stopLineDistance, 251)

  def test_no_light_is_a_valid_reading(self):
    self.light(RED_5M)
    for dat in (NOTHING, T_JUNCTION_7M):
      light = self.light(dat)
      self.assertEqual((light.valid, light.color, light.source), (True, "none", "none"))
      self.assertTrue(math.isnan(light.stopLineDistance))

  def test_every_color(self):
    for raw, color in enumerate(("none", "red", "green", "yellow", "off", "none", "none", "none")):
      dat = bytearray(RED_5M)
      dat[3] = (dat[3] & ~0x7) | raw
      self.assertEqual(self.light(bytes(dat)).color, color)

  def test_goes_stale(self):
    self.light(RED_5M)
    self.assertEqual(self.light(t=T0 + MAX_AGE_NS).color, "red")
    light = self.light(t=T0 + MAX_AGE_NS + 1)
    self.assertEqual((light.valid, light.color, light.source, light.monoTime), (False, "none", "none", T0))
    self.assertTrue(math.isnan(light.stopLineDistance))

  def test_goes_stale_with_can_down(self):
    # card.py keeps updating, with no packets at all
    self.light(RED_5M)
    for _ in range(MAX_AGE_NS // EMPTY_UPDATE_NS):
      self.assertTrue(self.CI.update([])[1].trafficLight.valid)
    self.assertFalse(self.CI.update([])[1].trafficLight.valid)
    self.assertTrue(self.light(RED_5M, t=T0 + 2 * MAX_AGE_NS).valid)

  def test_other_lengths_and_buses_are_ignored(self):
    for dat in (b"", RED_5M[:4], RED_5M + bytes(2)):
      self.assertFalse(self.light(dat).valid, len(dat))
    for bus in (CANBUS.party, CANBUS.vehicle, CANBUS.autopilot_party + 128):
      self.assertFalse(self.light(RED_5M, bus=bus).valid, bus)

  def test_a_car_without_the_message_keeps_can_valid(self):
    parser = self.CI.can_parsers["cam"]
    for t in range(T0, T0 + 60_000_000_000, 1_000_000_000):
      self.assertFalse(self.light(t=t).valid)
      self.assertTrue(parser.can_valid)
      self.assertFalse(parser.bus_timeout)

  def test_a_single_packet_outside_a_list(self):
    # panda_runner.py passes [time, frames]
    light = self.CI.update([T0, [(DAS_ROAD, RED_5M, CANBUS.autopilot_party)]])[1].trafficLight
    self.assertEqual(light.color, "red")


if __name__ == "__main__":
  unittest.main()
