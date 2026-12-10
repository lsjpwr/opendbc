import unittest

from opendbc.car import structs
from opendbc.car.tesla.carcontroller import get_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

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

  def test_angle_control_enters_only_below_40_deg_s(self):
    CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    CP_SP = CarInterface.get_non_essential_params_sp(CP, "TESLA_MODEL_Y")
    CP_SP.flags |= TeslaFlagsSP.COOP_STEERING.value
    CI = CarInterface(CP, CP_SP)

    def control_type(lat_active: bool, steering_rate: float) -> int:
      CI.CS.out.steeringRateDeg = steering_rate
      sends = []
      for _ in range(2):  # DAS_steeringControl goes out every other frame
        sends += CI.apply(structs.CarControl(latActive=lat_active).as_reader(), structs.CarControlSP(), 0)[1]
      return next(data[2] >> 5 for address, data, _ in sends if address == 0x488)

    self.assertEqual(control_type(True, -50.0), 0)  # too fast to enter, turning either way
    self.assertEqual(control_type(True, 50.0), 0)  # the wheel turns too fast to enter
    self.assertEqual(control_type(True, 10.0), 1)  # ANGLE_CONTROL
    self.assertEqual(control_type(True, 50.0), 1)  # already steering
    self.assertEqual(control_type(False, 10.0), 0)


if __name__ == "__main__":
  unittest.main()
