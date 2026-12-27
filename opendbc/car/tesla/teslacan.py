from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams, TeslaFlags


def get_steer_ctrl_type(flags: int, ctrl_type: int) -> int:
  if flags & TeslaFlags.FSD_14:
    return {1: 2, 2: 1}.get(ctrl_type, ctrl_type)
  else:
    return ctrl_type


def boost_light_decel(accel: float, v_ego: float) -> float:
  # The car holds about -0.045 m/s^2 until a decel command passes about 0.014 * v_ego, then quickly catches up with it
  # (Model Y Juniper, Oct-Dec 2026 logs), so ask for a bit more there. Past 0.021 * v_ego it needs no help, and the capped
  # extra is too small for commands lighter than about 0.014 * v_ego - 0.10 (0.25 at 90 km/h): those still do little.
  # Commands down to -0.10 stay as they are and the extra fades in until -0.20: in simulation, starting closer to 0 or a
  # higher cap made the car switch between gas and brake more often.
  fade_in = min(max((-accel - 0.10) / 0.10, 0.0), 1.0)
  return accel - min(fade_in * max(0.014 * v_ego + 0.67 * accel, 0.0), 0.10)


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer
    self.jerk = 0.0

  def create_steering_control(self, angle, enabled, control_type):
    # On FSD 14+, ANGLE_CONTROL behavior changed to allow user winddown while actuating.
    # with openpilot, after overriding w/ ANGLE_CONTROL the wheel snaps back to the original angle abruptly,
    # so upstream's coop steering uses LANE_KEEP_ASSIST to match stock FSD. korea-dev's sends ANGLE_CONTROL
    # (coop_steering.py); get_steer_ctrl_type swaps the two on FSD_14 cars, and no fingerprint sets FSD_14.
    # see carstate.py for more details
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": 0,
      "DAS_steeringControlType": get_steer_ctrl_type(self.CP.flags, control_type if enabled else 0),
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active, cruise_override):
    accel = boost_light_decel(accel, v_ego)
    set_speed = min(max(v_ego + accel, 0) * CV.MS_TO_KPH, 400)

    # ramping max jerk fixes jerkiness after gas override when above max speed
    self.jerk = 0 if cruise_override else (self.jerk + CarControllerParams.JERK_RATE_UP * DT_CTRL * 4)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": CarControllerParams.JERK_LIMIT_MIN,
      "DAS_jerkMax": min(self.jerk, CarControllerParams.JERK_LIMIT_MAX), # ramping max jerk is enough for some reason
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF
