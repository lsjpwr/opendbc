import unittest

from opendbc.car.tesla.carcontroller import get_safety_CP
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController

VM = VehicleModel(get_safety_CP())


class TestCoopSteering(unittest.TestCase):
  def test_same_direction_model_step_is_not_counted_twice(self):
    base, same = CoopSteeringCarController(), CoopSteeringCarController()
    expected = base.update_override_angle(0.0, 1.5, 10.0, VM) - 0.2
    self.assertAlmostEqual(same.update_override_angle(0.2, 1.5, 10.0, VM), expected)

  def test_opposing_model_step_grows_the_override(self):
    # 1.5 Nm is 1 Nm past the deadzone: half of STEER_OVERRIDE_TORQUE_RANGE
    base, opposing = CoopSteeringCarController(), CoopSteeringCarController()
    expected = base.update_override_angle(0.0, 1.5, 10.0, VM) + 0.5 * 0.2
    self.assertAlmostEqual(opposing.update_override_angle(-0.2, 1.5, 10.0, VM), expected)


if __name__ == "__main__":
  unittest.main()
