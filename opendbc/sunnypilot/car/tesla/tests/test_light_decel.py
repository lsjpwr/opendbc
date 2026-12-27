import unittest

import numpy as np

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla import teslacan
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CarControllerParams


class TestLightDecel(unittest.TestCase):
  def test_light_decel_asks_for_more(self):
    for kph, accel, sent in ((50, -0.15, -0.197), (70, -0.30, -0.371), (90, -0.40, -0.482), (110, -0.30, -0.400)):
      with self.subTest(kph=kph, accel=accel):
        self.assertAlmostEqual(teslacan.boost_light_decel(accel, kph * CV.KPH_TO_MS), sent, places=3)

  def test_everything_else_is_untouched(self):
    accels = np.linspace(CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX, 1097)  # 0.005 steps
    for v_ego in np.arange(0, 60, 0.5):
      sent = np.array([teslacan.boost_light_decel(a, v_ego) for a in accels])
      with self.subTest(v_ego=v_ego):
        self.assertTrue(np.all(np.diff(sent) > 0))  # asking for more braking always sends more
        self.assertTrue(np.all((accels - sent >= 0) & (accels - sent <= 0.10 + 1e-9)))
        # positive and tiny commands, and braking the car already follows
        untouched = (accels >= -0.10) | (accels <= -0.021 * v_ego)
        np.testing.assert_array_equal(sent[untouched], accels[untouched])
        if v_ego < 4.5:  # the final approach to a stop
          np.testing.assert_array_equal(sent, accels)

  def test_sent_on_can(self):
    CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    CP.openpilotLongitudinalControl = True
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, "TESLA_MODEL_Y"))
    CI.CS.out.vEgo = 25.0

    for accel, sent in ((-0.40, -0.482), (-1.0, -1.0), (0.5, 0.5)):
      CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=accel))
      sends = []
      for _ in range(4):  # DAS_control goes out every fourth frame
        sends += CI.apply(CC.as_reader(), structs.CarControlSP(), 0)[1]
      raw = int.from_bytes(next(data for address, data, _ in sends if address == 0x2b9), "little")
      with self.subTest(accel=accel):
        self.assertAlmostEqual((raw & 0xFFF) * 0.1, (25.0 + sent) * CV.MS_TO_KPH, delta=0.06)  # DAS_setSpeed
        self.assertAlmostEqual((raw >> 35 & 0x1FF) * 0.04 - 15, sent, delta=0.021)  # DAS_accelMin
        self.assertAlmostEqual((raw >> 44 & 0x1FF) * 0.04 - 15, max(sent, 0), delta=0.021)  # DAS_accelMax


if __name__ == "__main__":
  unittest.main()
