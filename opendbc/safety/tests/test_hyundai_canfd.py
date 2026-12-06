#!/usr/bin/env python3
from opendbc.testing import parameterized_class, parameterized
import unittest
import numpy as np

from opendbc.car.hyundai.carcontroller import ANGLE_SAFETY_BASELINE_MODEL
from opendbc.car.hyundai.values import HyundaiSafetyFlags, CAR, CarControllerParams
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.hyundai.values import ANGLE_MODEL_MASK, ANGLE_STEERING_MODEL_BY_CAR, encode_angle_model_id
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round, round_speed
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm, AngleSteeringLimitsVM
from opendbc.car.hyundai.interface import CarInterface
import opendbc.safety.tests.hyundai_common as hyundai_common

# All combinations of radar/camera-SCC and gas/hybrid/EV cars
ALL_GAS_EV_HYBRID_COMBOS = [
  # Radar SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # Camera SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CAMERA_SCC},
]


def round_angle(angle_deg: float, can_offset=0):
  scaled = angle_deg / 0.1
  scaled += can_offset
  return int(scaled) * 0.1


class TestHyundaiCanfdBase(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  MAX_RT_DELTA = 112

  DRIVER_TORQUE_ALLOWANCE = 250
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  PT_BUS = 0
  SCC_BUS = 2
  STEER_BUS = 0
  STEER_MSG = ""
  GAS_MSG = ("", "")
  BUTTONS_TX_BUS = 1

  def _torque_driver_msg(self, torque):
    values = {"MDPS_StrTqSnsrVal": torque}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"StrTqReqVal": torque, "ActToiSta": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _speed_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 3.6 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _vehicle_moving_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"DriverBraking": brake}
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": 1 if enable else 0}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None):
    if bus is None:
      bus = self.PT_BUS
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  def _acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def test_other_gas_msgs_ignored(self):
    # the gas messages share one RX slot, but only the configured one is parsed
    for msg, sig in (("ACCELERATOR", "ACCELERATOR_PEDAL"), ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"),
                     ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")):
      if msg != self.GAS_MSG[0]:
        self._reset_safety_hooks()
        self.assertTrue(self._rx(self.packer.make_can_msg_safety(msg, self.PT_BUS, {sig: 1})))
        self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_cruise_engaged_prev(self):
    super().test_cruise_engaged_prev()
    # driver override is engaged
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 2}))
    self.assertTrue(self.safety.get_cruise_engaged_prev())

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS, values)

  def _main_cruise_button_msg(self, enabled):
    return self._button_msg(0, enabled)


class TestHyundaiCanfdTorqueSteering(TestHyundaiCanfdBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdTorqueSteering":
      cls.packer = None
      raise unittest.SkipTest


def get_controller_params(car_name):
  CP = CarInterface.get_non_essential_params(car_name)
  CarInterface.get_non_essential_params_sp(CP, car_name)
  return CarControllerParams(CP)


class TestHyundaiCanfdAngleSteering(TestHyundaiCanfdBase, common.AngleSteeringSafetyTest):

  SAFETY_PARAM = 0
  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING
  ANGLE_ACTIVE_SIG = "LKAS_ANGLE_ACTIVE"

  PLATFORMS = {str(platform): platform for platform in CAR if
               str(platform) in ANGLE_STEERING_MODEL_BY_CAR and not CarInterface.get_non_essential_params(str(platform)).dashcamOnly}

  # Angle control limits
  BASELINE_PANDA_ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    360,  # degrees (safe upper bound for command, allowing some margin)
    MAX_ANGLE_RATE=5  # comfort rate limit for angle commands, in degrees per frame.
  )

  STEER_ANGLE_MAX = 360  # deg
  DEG_TO_CAN = 10
  ANGLE_SAFETY_THRESHOLD_PCT = -2.0  # Fail if difference is less than -2%

  # Hyundai uses get_max_angle_delta and get_max_angle for real lateral accel and jerk limits
  # TODO: integrate this into AngleSteeringSafetyTest
  ANGLE_RATE_BP = None
  ANGLE_RATE_UP = None
  ANGLE_RATE_DOWN = None

  # Real time limits
  LATERAL_FREQUENCY = 100  # Hz

  cnt_angle_cmd = 0

  def get_angle_limits(self, car_name):
    limits = get_controller_params(car_name)
    limits.ANGLE_LIMITS = self.BASELINE_PANDA_ANGLE_LIMITS
    return limits

  def get_baseline_limits(self):
    return self.get_angle_limits(ANGLE_SAFETY_BASELINE_MODEL)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True, gain: float = 0.0):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    values = {"ADAS_StrAnglReqVal": angle, self.ANGLE_ACTIVE_SIG: 2 if enabled else 1,
              "ADAS_ACIAnglTqRedcGainVal": gain}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"MDPS_EstStrAnglVal": angle}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _get_steer_cmd_angle_max(self, speed):
    baseline_vm = self.get_vm(ANGLE_SAFETY_BASELINE_MODEL)
    return get_max_angle_vm(max(speed, 1), baseline_vm, self.get_baseline_limits())

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdAngleSteering":
      cls.packer = None
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = self.SAFETY_PARAM_SP
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def get_vm(self, car_name):
    return VehicleModel(CarInterface.get_non_essential_params(car_name))

  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  def test_lateral_accel_limit(self):
    car_name = ANGLE_SAFETY_BASELINE_MODEL
    for speed in np.linspace(0, 40, 100):
      speed = round_speed(away_round(speed / 0.03125 * 3.6) * 0.03125 / 3.6)
      speed = max(speed, 1)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # at limit (safety tolerance adds 1)
        angl = get_max_angle_vm(speed, self.get_vm(car_name), self.get_angle_limits(car_name))
        max_angle = round_angle(get_max_angle_vm(speed, self.get_vm(car_name), self.get_angle_limits(car_name)), 1) * sign
        max_angle = np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))

        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)), f"{angl} -- {max_angle}")

        # above limit (offset 6 to reliably exceed C float tolerance)
        max_angle_raw = round_angle(get_max_angle_vm(speed, self.get_vm(car_name), self.get_angle_limits(car_name)), 6) * sign
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._tx(self._angle_cmd_msg(max_angle, True))

        # at low speeds max angle is above 360, so adding 1 has no effect
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)), f"should_tx: {should_tx}, max_angle: {max_angle}, speed: {speed}")

  @parameterized("car_name", sorted(PLATFORMS))
  def test_lateral_jerk_limit(self, car_name):
    # car_name = ANGLE_SAFETY_BASELINE_MODEL
    angle_model_id = ANGLE_STEERING_MODEL_BY_CAR.get(car_name, 0)
    self._safety_param_sp = self.SAFETY_PARAM_SP | encode_angle_model_id(angle_model_id)
    self._reset_safety_hooks()

    for speed in np.linspace(0, 40, 100):
      speed = round_speed(away_round(speed / 0.03125 * 3.6) * 0.03125 / 3.6)
      speed = max(speed, 1)
      for sign in (-1, 1):  # (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # Stay within limits
        # Up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.get_vm(car_name), self.get_angle_limits(car_name))) * sign
        sent = self._tx(self._angle_cmd_msg(max_angle_delta, True))
        self.assertTrue(sent)

        # Don't change
        self.safety.set_desired_angle_last(round(max_angle_delta * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rates
        # Up
        # TODO-SP: Why do I need to set a can_offset so high to pass the tests and why tesla only does +1? and why does it seem to differ based on the baseline?
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.get_vm(car_name), self.get_angle_limits(car_name)), 6) * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)), vars(self.get_angle_limits(car_name)))

        # Don't change
        self.safety.set_desired_angle_last(round(max_angle_delta * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # Recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_rt_limits(self):
    # TODO: remove and check all safety modes
    if self.LATERAL_FREQUENCY == -1:
      raise unittest.SkipTest("No real time limits")

    # Angle safety enforces real time limits by checking the message send frequency in a 250ms time window
    self.safety.set_timer(0)
    self.safety.set_controls_allowed(True)
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)  # 1.2x buffer

    for i in range(max_rt_msgs * 2):
      should_tx = i <= max_rt_msgs
      self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))

    # One under RT interval should do nothing
    self.safety.set_timer(common.RT_INTERVAL - 1)
    for _ in range(5):
      self.assertFalse(self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))

    # Increment timer and send 1 message to reset RT window
    self.safety.set_timer(common.RT_INTERVAL)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))
    for _ in range(5):
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))

  def test_torque_reduction_gain(self):
    # Valid gains when enabled
    for gain in [0.0, 0.5, 1.0]:
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True, gain=gain)),
                      f"gain={gain} should be allowed when enabled")

    # Reserved values (raw 251+) must fail even when enabled
    for gain in [1.004, 1.008, 1.02]:
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._angle_cmd_msg(0, True, gain=gain)),
                       f"gain={gain} (reserved) should be blocked")

    # Non-zero gain when disabled must fail
    for gain in [0.004, 0.5, 1.0]:
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._angle_cmd_msg(0, False, gain=gain)),
                       f"gain={gain} should be blocked when disabled")

    # Zero gain when disabled must pass
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False, gain=0.0)))

  @parameterized("car_name", sorted(PLATFORMS))
  def test_max_steering_angle_safety(self, car_name):
    """
    Test that ensures the current car's max steering angles are never more than 2%
    lower than the baseline car across all test speeds.
    """
    baseline_car = ANGLE_SAFETY_BASELINE_MODEL
    baseline_vm = self.get_vm(baseline_car)
    current_vm = self.get_vm(car_name)

    for speed in np.linspace(1, 40, 10):
      baseline_max_angle = get_max_angle_vm(speed, baseline_vm, self.get_baseline_limits())
      current_max_angle = get_max_angle_vm(speed, current_vm, self.get_angle_limits(car_name))

      # Skip if both exceed STEER_ANGLE_MAX (only_relevant_angles logic)
      if current_max_angle > self.STEER_ANGLE_MAX and baseline_max_angle > self.STEER_ANGLE_MAX:
        continue

      # Calculate percentage difference
      if baseline_max_angle != 0:
        angle_diff_pct = ((current_max_angle - baseline_max_angle) / baseline_max_angle) * 100
      else:
        angle_diff_pct = 0

      # Assert that difference is not dangerously low
      self.assertTrue(
        angle_diff_pct >= self.ANGLE_SAFETY_THRESHOLD_PCT,
        f"{car_name} max steering angle at {speed:.1f} m/s [{current_max_angle:.2f}°] is {angle_diff_pct:.2f}% " +
        f"lower than baseline {baseline_car} ({current_max_angle:.2f}° vs {baseline_max_angle:.2f}°). " +
        f"Must be >= {self.ANGLE_SAFETY_THRESHOLD_PCT}% to ensure safety." +
        f"Consider updating the baseline model to be {car_name} (which will lower the threshold for ALL models). " +
        f"Slip Factor: {repr(calc_slip_factor(current_vm))}"
      )

  @parameterized("car_name", sorted(PLATFORMS))
  def test_max_steering_angle_delta_safety(self, car_name):
    """
    Test that ensures the current car's max steering angle deltas are never more than 2%
    lower than the baseline car across all test speeds.
    """
    baseline_car = ANGLE_SAFETY_BASELINE_MODEL
    baseline_vm = self.get_vm(baseline_car)
    baseline_limits = get_controller_params(baseline_car)
    current_vm = self.get_vm(car_name)
    current_limits = get_controller_params(car_name)

    for speed in np.linspace(1, 40, 10):
      baseline_max_delta = get_max_angle_delta_vm(speed, baseline_vm, baseline_limits)
      current_max_delta = get_max_angle_delta_vm(speed, current_vm, current_limits)

      # Calculate percentage difference
      if baseline_max_delta != 0:
        delta_diff_pct = ((current_max_delta - baseline_max_delta) / baseline_max_delta) * 100
      else:
        delta_diff_pct = 0

      # Assert that difference is not dangerously low
      self.assertTrue(
        delta_diff_pct >= self.ANGLE_SAFETY_THRESHOLD_PCT,
        f"{car_name} max steering angle delta at {speed:.1f} m/s is {delta_diff_pct:.2f}% " +
        f"lower than {baseline_car} ({current_max_delta:.4f} vs {baseline_max_delta:.4f} deg/frame). " +
        f"Must be >= {self.ANGLE_SAFETY_THRESHOLD_PCT}% to ensure safety." +
        f"Consider updating the baseline model to be {car_name} (which will lower the threshold for ALL models)." +
        f"Slip Factor: {repr(calc_slip_factor(current_vm))}"
      )

  @parameterized("car_name", sorted(PLATFORMS))
  def test_valid_angle_model_extraction(self, car_name):
    """
    Ensures that the safety layer correctly extracts and assigns the expected
    angle steering model ID from the safety_param_sp bitmask for every supported platform.
    """
    angle_model_id = ANGLE_STEERING_MODEL_BY_CAR.get(car_name, 0)
    self._safety_param_sp = self.SAFETY_PARAM_SP | encode_angle_model_id(angle_model_id)
    self._reset_safety_hooks()
    self.assertEqual(self.safety.get_hyundai_angle_model_id(), angle_model_id)

  def test_out_of_bounds_angle_model_fallback(self):
    """
    Verifies that passing an unknown or out of bounds angle model ID
    via safety_param_sp safely defaults to the baseline fallback model (ID 0).
    """
    model_count = len(ANGLE_STEERING_MODEL_BY_CAR)
    self._safety_param_sp = self.SAFETY_PARAM_SP | encode_angle_model_id(model_count + 1)
    self._reset_safety_hooks()
    self.assertEqual(self.safety.get_hyundai_angle_model_id(), 0)

  def test_angle_model_bitmask_isolation(self):
    """
    Tests that bits [0:10] and bit 15 in safety_param_sp are properly ignored.
    Verifies the shift and mask logic works regardless of other flags being set.
    """
    test_id = 2  # HYUNDAI_IONIQ_5_PE

    # 0x87FF sets every bit to 1 EXCEPT bits 11-14.
    noise_mask = 0x87FF
    param_with_noise = encode_angle_model_id(test_id) | noise_mask

    self._safety_param_sp = param_with_noise
    self._reset_safety_hooks()

    self.assertEqual(self.safety.get_hyundai_angle_model_id(), test_id)

  def test_angle_model_does_not_overlap_flags(self):
    flags = [v for k, v in vars(HyundaiSafetyFlagsSP).items() if k.isupper()]
    for model_id in range(ANGLE_MODEL_MASK + 1):
      param = encode_angle_model_id(model_id)
      self.assertLess(param | sum(flags), 2 ** 15)
      for flag in flags:
        self.assertFalse(param & flag)


class TestHyundaiCanfdLFASteeringBase(TestHyundaiCanfdTorqueSteering):

  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0)}  # LFA, LFAHDA_CLUSTER
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0]}

  STEER_MSG = "LFA"
  BUTTONS_TX_BUS = 2
  EXTRA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ in ("TestHyundaiCanfdLFASteering", "TestHyundaiCanfdLFASteeringAltButtons"):
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteering(TestHyundaiCanfdLFASteeringBase):
  pass
class TestHyundaiCanfdLFASteeringAltButtonsBase(TestHyundaiCanfdLFASteeringBase):

  EXTRA_SAFETY_PARAM: int

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=1):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons.
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))

  def test_acc_cancel(self):
    # FIXME: the CANFD_ALT_BUTTONS cars are the only ones that use SCC_CONTROL to cancel, why can't we use buttons?
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringAltButtons(TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass


class TestHyundaiCanfdLKASteeringEV(TestHyundaiCanfdTorqueSteering):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4)}  # LKAS, CAM_0x2A4
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
# TODO: Handle ICE and HEV configurations once we see cars that use the new messages
class TestHyundaiCanfdLKASteeringAltEVBase(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}  # LKAS_ALT, CAM_0x362
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


class TestHyundaiCanfdLKASteeringAltEVTorque(TestHyundaiCanfdLKASteeringAltEVBase, TestHyundaiCanfdTorqueSteering):
  pass


class TestHyundaiCanfdLKASteeringAltAngle(TestHyundaiCanfdAngleSteering):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")

  # Angle steering does not use torque — override inherited torque tests
  def test_steer_safety_check(self):
    pass

  def test_non_realtime_limit_up(self):
    pass

  def test_steer_req_bit(self):
    pass

  def test_steer_req_bit_frames(self):
    pass

  def test_steer_req_bit_multi_invalid(self):
    pass

  def test_steer_req_bit_realtime(self):
    pass

  def test_against_torque_driver(self):
    pass

  def test_realtime_limits(self):
    pass


class TestHyundaiCanfdLKASteeringAltAngleAltButtons(TestHyundaiCanfdLKASteeringAltAngle):
  """
    LKA steering (LKAS_ALT) + angle steering + CRUISE_BUTTONS_ALT (0x1AA) on E-CAN, e.g. 2026 Palisade (LX3).
    The RX checks must be satisfied by 0x1AA and not by 0x1CF.
  """

  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING
  MAX_WRONG_COUNTERS = common.MAX_WRONG_COUNTERS
  # upstream allows cruise buttons on CRUISE_BUTTONS_ALT for LKA steering cars with alt buttons
  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0], [0x1AA, 1]]

  def setUp(self):
    self.packer = common.CANPackerSafety("hyundai_canfd_generated")
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = self.SAFETY_PARAM_SP  # _reset_safety_hooks re-applies this
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, HyundaiSafetyFlags.CANFD_LKA_STEER_MSG |
                                 HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                                 HyundaiSafetyFlags.CANFD_ALT_BUTTONS)
    self.safety.init_tests()

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _std_button_msg(self, buttons, main_button=0):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS, values)

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _std_gas_msg(self, gas):
    """ACCELERATOR_BRAKE_ALT with the packer's default +1 counter"""
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _rx_checked_msgs(self, button_msg=None, gas_msg=None):
    """Receive every RX-checked message once (all with valid checksums and counters unless overridden)."""
    button_msg = button_msg or self._button_msg
    gas_msg = gas_msg or self._user_gas_msg
    self._rx(gas_msg(0))
    self._rx(self._user_brake_msg(0))
    self._rx(self._speed_msg(0))
    self._rx(self._torque_driver_msg(0))
    self._rx(button_msg(0))
    self._rx(self._pcm_status_msg(False))

  def test_rx_checks_satisfied_by_alt_buttons(self):
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

  def test_rx_checks_not_satisfied_by_std_buttons(self):
    # 0x1CF is not the checked button message on this configuration, so 0x1AA must be seen
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(button_msg=self._std_button_msg)
    self.assertFalse(self.safety.safety_config_valid())

  def test_gas_counter_step(self):
    # without the half-rate flag, a +2 counter on ACCELERATOR_BRAKE_ALT must still be rejected
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {})  # skip a counter value -> +2
      self._rx(self._std_gas_msg(0))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())


class TestHyundaiCanfdLKASteeringAltAngleHalfRateCounters(TestHyundaiCanfdLKASteeringAltAngleAltButtons):
  """
    2026 Palisade (LX3): as above, plus the gateway relays ACCELERATOR_BRAKE_ALT (0x100) at half rate so its
    counter advances by 2 per received frame. The check stays exact at +2: +1 frames are rejected.
  """

  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_HALF_RATE_COUNTERS
  HALF_RATE_ADDRS: tuple[int, ...] = (0x100,)

  def _rx_check_msg(self, addr, bus, values=None):
    # the generic RX-check tests build consecutive frames; these messages step their counter by 2 on this car
    if addr in self.HALF_RATE_ADDRS:
      self.packer.make_can_msg_safety(addr, bus, {})
    return super()._rx_check_msg(addr, bus, values)

  def _user_gas_msg(self, gas):
    # the car only delivers every other frame: burn one packer counter value so the counter moves by 2
    self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {})
    return self._std_gas_msg(gas)

  def test_gas_counter_step(self):
    # +2 accepted
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    # +1 (the packer default) rejected, and controls drop out
    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx(self._std_gas_msg(0))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

    # repeated frame (counter +0) rejected as well
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())
    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx(self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {"COUNTER": 7}))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_half_rate_flag_not_applied_without_alt_buttons(self):
    # the half-rate variant is only wired up together with alt buttons; alone it must fall back to the standard checks
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, HyundaiSafetyFlags.CANFD_LKA_STEER_MSG |
                                 HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT)
    self.safety.init_tests()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(button_msg=self._std_button_msg, gas_msg=self._std_gas_msg)
    self.assertTrue(self.safety.safety_config_valid())
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(button_msg=self._std_button_msg)  # +2 gas counter
    self.assertFalse(self.safety.safety_config_valid())


class TestHyundaiCanfdLKASteeringAltAngleWheelButtons(TestHyundaiCanfdLKASteeringAltAngleHalfRateCounters):
  """
    2026 Palisade (LX3): as above, plus the buttons come from WHEEL_BUTTONS_ALT (0x10B, 25 Hz, checksum, +2 counter)
    as a button-ID byte (RES 0x01, SET 0x02, gap 0x03, knob/CANCEL 0x04, main 0x08, LFA 0x80). The 0x1AA button fields
    are ignored and 0x1AA stays RX-checked for liveness only. The gap code (0x03) is not mapped to any button.
  """

  SAFETY_PARAM_SP = (HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_HALF_RATE_COUNTERS |
                     HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS)
  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0], [0x10B, 1]]
  HALF_RATE_ADDRS = (0x100, 0x10B)

  def _wheel_buttons_msg(self, values):
    # the car steps the counter by 2: burn one packer counter value per frame
    self.packer.make_can_msg_safety("WHEEL_BUTTONS_ALT", self.PT_BUS, {})
    return self.packer.make_can_msg_safety("WHEEL_BUTTONS_ALT", self.PT_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None):
    # RES, SET, the knob (CANCEL) and main have codes; anything else has none and is sent as no button
    values = {
      "RES_ACCEL_BTN": 1 if buttons == hyundai_common.Buttons.RESUME else 0,
      "SET_DECEL_BTN": 1 if buttons == hyundai_common.Buttons.SET else 0,
      "CANCEL_BTN": 1 if buttons == hyundai_common.Buttons.CANCEL else 0,
      "MAIN_BTN": main_button,
    }
    return self._wheel_buttons_msg(values)

  def _alt_buttons_msg(self, buttons, main_button=0, lda_button=0):
    """CRUISE_BUTTONS_ALT (0x1AA), whose button fields are dead on this car"""
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
      "LDA_BTN": lda_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _lkas_button_msg(self, enabled):
    return self._wheel_buttons_msg({"LFA_BTN": enabled})

  def _rx_checked_msgs(self, button_msg=None, gas_msg=None, alt_buttons=True, wheel_buttons=True):
    button_msg = button_msg or self._button_msg
    gas_msg = gas_msg or self._user_gas_msg
    self._rx(gas_msg(0))
    self._rx(self._user_brake_msg(0))
    self._rx(self._speed_msg(0))
    self._rx(self._torque_driver_msg(0))
    if alt_buttons:
      self._rx(self._alt_buttons_msg(0))
    if wheel_buttons:
      self._rx(button_msg(0))
    self._rx(self._pcm_status_msg(False))

  def _reset_buttons(self):
    for _ in range(hyundai_common.PREV_BUTTON_SAMPLES):
      self._rx(self._button_msg(hyundai_common.Buttons.NONE))

  def test_enable_control_allowed_from_cruise(self):
    # RES, SET, the knob and main are decodable; every other code must not count as a recent press
    for main_button in (0, 1):
      for btn in range(8):
        self._reset_buttons()
        self._rx(self._pcm_status_msg(False))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._button_msg(btn, main_button=main_button))
        self._rx(self._pcm_status_msg(True))
        controls_allowed = btn in (hyundai_common.Buttons.RESUME, hyundai_common.Buttons.SET, hyundai_common.Buttons.CANCEL) or bool(main_button)
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed(), (btn, main_button))

  def test_knob_resume_allows_controls(self):
    # route 69fb86b6677ce882/00000104: the driver pushes the speed knob in and the car re-engages at the stored
    # speed. Without this code decoded, controls were never allowed and openpilot sat in lateral-only.
    self._reset_buttons()
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._wheel_buttons_msg({"CANCEL_BTN": 1}))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_knob_code_cannot_be_injected(self):
    # the knob code grants a button interaction, so it must stay untransmittable whatever the state
    for controls_allowed in (True, False):
      for cruise_engaged in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._pcm_status_msg(cruise_engaged))
        msg = self._wheel_buttons_msg({"CANCEL_BTN": 1})
        self.assertFalse(self._tx(msg), (controls_allowed, cruise_engaged))

  def test_gap_code_ignored(self):
    # 0x03 (RES and SET bits together) is the gap button and must not enable
    self._reset_buttons()
    self._rx(self._pcm_status_msg(False))
    self._rx(self._wheel_buttons_msg({"RES_ACCEL_BTN": 1, "SET_DECEL_BTN": 1}))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_alt_buttons_fields_ignored(self):
    # button fields in 0x1AA are dead on this car and must not count as a press or as the MADS button
    self._reset_buttons()
    self._rx(self._pcm_status_msg(False))
    self._rx(self._alt_buttons_msg(hyundai_common.Buttons.SET, main_button=1, lda_button=1))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.safety.get_mads_button_press(), 0)
    self._rx(self._lkas_button_msg(True))
    self.assertEqual(self.safety.get_mads_button_press(), 1)
    self._rx(self._alt_buttons_msg(0, lda_button=1))
    self.assertEqual(self.safety.get_mads_button_press(), 1)

  def test_rx_checks_require_both_button_msgs(self):
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    # 0x10B must be present (setUp re-installs the hooks, which clears the per-message "seen" state)
    self.setUp()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(wheel_buttons=False)
    self.assertFalse(self.safety.safety_config_valid())

    # 0x1AA still must be present (nothing removed)
    self.setUp()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(alt_buttons=False)
    self.assertFalse(self.safety.safety_config_valid())

  def test_wheel_buttons_counter_step(self):
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    # +1 counter (packer default) rejected and controls drop out
    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx(self.packer.make_can_msg_safety("WHEEL_BUTTONS_ALT", self.PT_BUS, {}))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_wheel_buttons_checksum(self):
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      msg = self._wheel_buttons_msg({"RES_ACCEL_BTN": 1})
      msg.data[10] = 0  # corrupt the payload after the checksum was computed
      self._rx(msg)
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_wheel_buttons_real_frames(self):
    # consecutive WHEEL_BUTTONS_ALT frames as logged from the car (route 69fb86b6677ce882/00000008--c7bfd877d8, LFA
    # press at t=142.76 s): the panda must accept the car's own checksum and +2 counter, and see the LFA bit
    real_frames = [
      "a5c7f400000000000000002000000000",
      "4d7af600000000000000802000000000",
      "73abf800000000000000802000000000",
      "1aebfa00000000000000802000000000",
    ]
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())
    self.safety.set_mads_button_press(-1)
    for i, frame in enumerate(real_frames):
      self.assertTrue(self._rx(common.make_msg(self.PT_BUS, 0x10b, 16, bytes.fromhex(frame))))
      self.assertEqual(self.safety.get_mads_button_press(), 0 if i == 0 else 1)
    self.assertTrue(self.safety.safety_config_valid())

  def test_button_sends(self):
    # RES on WHEEL_BUTTONS_ALT only while controls are allowed; the cruise button (0x08, turns ACC off) only while
    # cruise is engaged as well. CRUISE_BUTTONS (0x1CF) stays in the TX list from the common LKA-steer set and keeps
    # its standard rule (the car ignores it); 0x1AA is never sent.
    for cruise_engaged in (False, True):
      self._rx(self._pcm_status_msg(cruise_engaged))
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self.assertEqual(controls_allowed, self._tx(self._wheel_buttons_msg({"RES_ACCEL_BTN": 1})), (cruise_engaged, controls_allowed))
        self.assertEqual(controls_allowed and cruise_engaged, self._tx(self._wheel_buttons_msg({"MAIN_BTN": 1})), (cruise_engaged, controls_allowed))
        self.assertEqual(controls_allowed, self._tx(self._std_button_msg(hyundai_common.Buttons.RESUME)))
        for btn in range(8):
          self.assertFalse(self._tx(self._alt_buttons_msg(btn)))

  def test_wheel_buttons_tx_codes(self):
    # with cruise engaged and controls allowed, exactly 0x01 and exactly 0x08 pass; nothing else does
    self._rx(self._pcm_status_msg(True))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._wheel_buttons_msg({"RES_ACCEL_BTN": 1})))
    self.assertTrue(self._tx(self._wheel_buttons_msg({"MAIN_BTN": 1})))
    for values in ({}, {"SET_DECEL_BTN": 1}, {"LFA_BTN": 1}, {"RES_ACCEL_BTN": 1, "SET_DECEL_BTN": 1},
                   {"RES_ACCEL_BTN": 1, "MAIN_BTN": 1}, {"RES_ACCEL_BTN": 1, "LFA_BTN": 1}, {"MAIN_BTN": 1, "LFA_BTN": 1}):
      self.assertFalse(self._tx(self._wheel_buttons_msg(values)), values)
    # any other bit of byte 10 (e.g. the unused 0x04 position) is refused too
    for base in ({"RES_ACCEL_BTN": 1}, {"MAIN_BTN": 1}):
      msg = self._wheel_buttons_msg(base)
      msg.data[10] |= 0x04
      self.assertFalse(self._tx(msg))

  def test_wheel_buttons_cruise_off_never_engages(self):
    # the cruise button is a toggle on the car: with ACC off it would engage, so it must be refused then
    self._rx(self._pcm_status_msg(False))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._wheel_buttons_msg({"MAIN_BTN": 1})))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self._tx(self._wheel_buttons_msg({"MAIN_BTN": 1})))
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._wheel_buttons_msg({"MAIN_BTN": 1})))

  def test_wheel_buttons_tx_refused_without_flag(self):
    # the 0x1AA-only configuration must not accept a 0x10B send at all
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_HALF_RATE_COUNTERS)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, HyundaiSafetyFlags.CANFD_LKA_STEER_MSG |
                                 HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                                 HyundaiSafetyFlags.CANFD_ALT_BUTTONS)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._wheel_buttons_msg({"RES_ACCEL_BTN": 1})))

  def test_wheel_buttons_flag_requires_alt_buttons_and_half_rate(self):
    # without the half-rate flag the wheel-buttons set is not installed: 0x10B is neither required nor read,
    # and 0x1AA is decoded as on any other alt-buttons car
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, HyundaiSafetyFlags.CANFD_LKA_STEER_MSG |
                                 HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                                 HyundaiSafetyFlags.CANFD_ALT_BUTTONS)
    self.safety.init_tests()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(gas_msg=self._std_gas_msg, wheel_buttons=False)
    self.assertTrue(self.safety.safety_config_valid())

    self._rx(self._pcm_status_msg(False))
    self._rx(self._button_msg(hyundai_common.Buttons.SET))  # 0x10B: not read in this configuration
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._alt_buttons_msg(hyundai_common.Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())


class _TellurideHybridRXChecks:
  """Shared checks for the opt-in 2027 Telluride hybrid receive configuration.

  The gas RX check is ACCELERATOR_ALT (0x105, 32 B, bus 1) at ~50 Hz with COUNTER advancing by exactly 2 per frame.
  HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX is only honoured on the LKA-steering path with the hybrid gas signal
  and without the LX3 half-rate counter flag.
  """

  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")
  HALF_RATE_ADDRS: tuple[int, ...] = (0x105,)
  MAX_WRONG_COUNTERS = common.MAX_WRONG_COUNTERS

  def _gas_frame(self, counter):
    """ACCELERATOR_ALT with an explicit counter and the packer's valid checksum"""
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {"COUNTER": counter, self.GAS_MSG[1]: 0})

  def _std_gas_msg(self, gas):
    """ACCELERATOR_ALT with the packer's default +1 counter"""
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {self.GAS_MSG[1]: gas})

  def _user_gas_msg(self, gas):
    # the car delivers every other frame: burn one packer counter value so the counter moves by 2
    self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, {})
    return self._std_gas_msg(gas)

  def _rx_check_msg(self, addr, bus, values=None):
    # the generic RX-check tests build consecutive frames; this message steps its counter by 2 on this car
    if addr in self.HALF_RATE_ADDRS:
      self.packer.make_can_msg_safety(addr, bus, {})
    return super()._rx_check_msg(addr, bus, values)

  def _rx_checked_msgs(self, button_msg=None, gas_msg=None):
    """Receive every RX-checked message once (valid checksums and counters unless overridden)."""
    button_msg = button_msg or self._button_msg
    gas_msg = gas_msg or self._user_gas_msg
    self._rx(gas_msg(0))
    self._rx(self._user_brake_msg(0))
    self._rx(self._speed_msg(0))
    self._rx(self._torque_driver_msg(0))
    self._rx(button_msg(0))
    self._rx(self._pcm_status_msg(False))

  def _gas_rx_check_index(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    for i in range(cfg.rx_checks_len):
      if cfg.rx_checks[i].msg[0].addr == 0x105:
        return i
    raise AssertionError("no 0x105 RX check")

  def test_rx_checks_satisfied_by_telluride_gas(self):
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

  def test_gas_counter_step(self):
    # +2 accepted
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    # +1 (the packer default) rejected, and controls drop out
    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx(self._std_gas_msg(0))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

    # repeated frame (counter +0) rejected as well
    self._reset_safety_hooks()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())
    self.safety.set_controls_allowed(True)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx(self._gas_frame(7))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_counter_wrap(self):
    self._reset_safety_hooks()
    self.safety.set_timer(0)
    idx = self._gas_rx_check_index()

    # the 254 -> 0 -> 2 wrap observed on the car validates; the first frame has nothing to follow, so it is one
    # wrong step from the reset last_counter (tolerated by the MAX_WRONG_COUNTERS debounce)
    for counter, wrong in ((252, 1), (254, 0), (0, 0), (2, 0)):
      self.assertTrue(self._rx(self._gas_frame(counter)), counter)
      self.assertEqual(wrong, self.safety.safety_a.state.rx_status[idx].wrong_counters, counter)

  def test_wrong_bus_length_and_id_ignored_then_stale(self):
    self.safety.set_timer(0)
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    # these frames do not match the 0x105 check: they do not refresh it and do not invalidate it on their own
    idx = self._gas_rx_check_index()
    last_timestamp = self.safety.safety_a.state.rx_status[idx].last_timestamp
    for msg in (self.packer.make_can_msg_safety("ACCELERATOR_ALT", 0, {self.GAS_MSG[1]: 0}),
                self.packer.make_can_msg_safety("ACCELERATOR_ALT", 2, {self.GAS_MSG[1]: 0}),
                common.make_msg(self.PT_BUS, 0x105, 24),
                common.make_msg(self.PT_BUS, 0x104, 32)):
      self.assertTrue(self._rx(msg))
      self.assertEqual(last_timestamp, self.safety.safety_a.state.rx_status[idx].last_timestamp)
    self.assertTrue(self.safety.safety_config_valid())

    # the missing valid traffic is caught by the 1 s stale check instead (strictly greater than 1 s)
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_000)
    self.safety.safety_tick()
    self.assertTrue(self.safety.get_controls_allowed())

    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_001)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_config_valid())

  def test_flag_requires_hybrid_gas_and_no_half_rate(self):
    # outside the intended path the flag must not change the RX checks, so the Telluride +2 stream cannot validate
    for param, param_sp in (
      (self.SAFETY_PARAM & ~HyundaiSafetyFlags.HYBRID_GAS, self.SAFETY_PARAM_SP),
      (self.SAFETY_PARAM | HyundaiSafetyFlags.HYBRID_GAS,
       self.SAFETY_PARAM_SP | HyundaiSafetyFlagsSP.CANFD_HALF_RATE_COUNTERS),
    ):
      with self.subTest(param=param, param_sp=param_sp):
        self.safety.set_current_safety_param_sp(param_sp)
        self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
        self.safety.init_tests()
        for _ in range(self.MAX_WRONG_COUNTERS + 1):
          self._rx_checked_msgs()
        self.assertFalse(self.safety.safety_config_valid())


class TestHyundaiCanfdLKASteeringTellurideHybridRX(_TellurideHybridRXChecks, TestHyundaiCanfdLKASteeringAltAngle):
  """
    Exercise the Telluride accelerator RX flag alongside the generic 0x1CF button configuration.
    This tests flag composition, not the Telluride's physical wheel buttons.
  """

  SAFETY_PARAM = (HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                  HyundaiSafetyFlags.HYBRID_GAS)
  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX


class TestHyundaiCanfdLKASteeringAltButtonsTellurideHybridRX(_TellurideHybridRXChecks,
                                                            TestHyundaiCanfdLKASteeringAltAngleAltButtons):
  """Same as above with CRUISE_BUTTONS_ALT (0x1AA): the button check stays the one the platform already selects."""

  SAFETY_PARAM = (HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                  HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.HYBRID_GAS)
  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX

  def setUp(self):
    super().setUp()
    # the inherited setUp installs the LX3 flag set, which has no gas signal; reinstall this platform's flags
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()


class TestHyundaiCanfdLKASteeringTellurideHybridAltWheelButtons(_TellurideHybridRXChecks,
                                                               TestHyundaiCanfdLKASteeringAltAngleWheelButtons):
  """
    2027 Telluride (LQ2) normal-interface posture: LKA steering + angle steering + hybrid
    ACCELERATOR_ALT (0x105, +2) + CRUISE_BUTTONS_ALT (0x1AA, liveness) + WHEEL_BUTTONS_ALT (0x10B,
    the real buttons). This is the only branch that installs the 0x10B RX check without the LX3
    half-rate 0x100 gas flag.
  """

  SAFETY_PARAM = (HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                  HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.HYBRID_GAS)
  SAFETY_PARAM_SP = (HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX |
                     HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS)
  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0], [0x10B, 1]]
  HALF_RATE_ADDRS = (0x105, 0x10B)

  def setUp(self):
    super().setUp()
    # the inherited setUp installs the LX3 half-rate flag set; reinstall this platform's flags
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()

  def _rx_check_msg(self, addr, bus, values=None):
    # both 0x105 and 0x10B step their counter by 2 on this car
    if addr in self.HALF_RATE_ADDRS:
      self.packer.make_can_msg_safety(addr, bus, {})
    return common.CarSafetyTest._rx_check_msg(self, addr, bus, values)

  def _rx_checked_msgs(self, button_msg=None, gas_msg=None, alt_buttons=True, wheel_buttons=True):
    button_msg = button_msg or self._button_msg
    gas_msg = gas_msg or self._user_gas_msg
    self._rx(gas_msg(0))
    self._rx(self._user_brake_msg(0))
    self._rx(self._speed_msg(0))
    self._rx(self._torque_driver_msg(0))
    if alt_buttons:
      self._rx(self._alt_buttons_msg(0))
    if wheel_buttons:
      self._rx(button_msg(0))
    self._rx(self._pcm_status_msg(False))

  def test_rx_checks_require_telluride_hybrid_gas_and_wheel_buttons(self):
    # all three parts are required together: 0x105 (+2), 0x1AA liveness and 0x10B buttons
    self.setUp()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    self.setUp()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(wheel_buttons=False)
    self.assertFalse(self.safety.safety_config_valid())

    self.setUp()
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(alt_buttons=False)
    self.assertFalse(self.safety.safety_config_valid())

  def test_telluride_flag_without_wheel_button_flag_keeps_alt_buttons(self):
    # flag composition: Telluride hybrid + alt buttons, but no wheel-button request, must keep the
    # existing 0x1AA posture and never read 0x10B as a button.
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING |
                                            HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()

    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs(wheel_buttons=False)
    self.assertTrue(self.safety.safety_config_valid())

    self._rx(self._pcm_status_msg(False))
    self._rx(self._wheel_buttons_msg({"SET_DECEL_BTN": 1}))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._alt_buttons_msg(hyundai_common.Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_lfa_button_off_then_next_press_is_a_new_edge(self):
    # First-milestone button-OFF path: 0x10B bit 87 released must report NOT_PRESSED so a later
    # press is a fresh MADS rising edge. This is the decode the panda and carstate both rely on.
    for _ in range(self.MAX_WRONG_COUNTERS + 1):
      self._rx_checked_msgs()
    self.assertTrue(self.safety.safety_config_valid())

    self.safety.set_mads_button_press(-1)
    self._rx(self._lkas_button_msg(True))
    self.assertEqual(self.safety.get_mads_button_press(), 1)
    self._rx(self._lkas_button_msg(False))
    self.assertEqual(self.safety.get_mads_button_press(), 0)
    self._rx(self._lkas_button_msg(True))
    self.assertEqual(self.safety.get_mads_button_press(), 1)


CAMERA_SCC_COMBOS = [c for c in ALL_GAS_EV_HYBRID_COMBOS if c["EXTRA_SAFETY_PARAM"] & HyundaiSafetyFlags.CAMERA_SCC]


class HyundaiCanfdLFAAltAngleBase(TestHyundaiCanfdLKASteeringAltAngle):

  TX_MSGS = [[0xCB, 0], [0x1A0, 0], [0x1CF, 2], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xCB, 0x161, 0x162), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0xCB, 0x161, 0x162]}

  PT_BUS = 0
  SCC_BUS = 2
  STEER_MSG = "LFA_ALT"
  BUTTONS_TX_BUS = 2
  ANGLE_ACTIVE_SIG = "ADAS_ActvACILvl2Sta"
  SAFETY_PARAM_SP = HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CCNC | HyundaiSafetyFlagsSP.CANFD_LFA_ALT_STEER
  EXTRA_SAFETY_PARAM: int

  STEER_ANGLE_MAX = 175  # deg
  BASELINE_PANDA_ANGLE_LIMITS = AngleSteeringLimitsVM(175, MAX_ANGLE_RATE=5)

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM

  def test_lfa_alt_unused_signals(self):
    self.safety.set_controls_allowed(True)
    for sig in ("ADAS_ActvACISta", "FCA_ESA_ActvSta", "FCA_ESA_TqBstGainVal"):
      for active in (1, 2):
        ok = self.packer.make_can_msg_safety("LFA_ALT", 0, {"ADAS_ActvACILvl2Sta": active})
        bad = self.packer.make_can_msg_safety("LFA_ALT", 0, {"ADAS_ActvACILvl2Sta": active, sig: 0.004 if "Gain" in sig else 1})
        self.assertTrue(self._tx(ok))
        self.assertFalse(self._tx(bad), sig)

  def test_lfa_not_sendable(self):
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("LFA", 0, {})))
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 0, {})))

  def test_lfa_alt_requires_angle_ccnc(self):
    lfa_alt = self.packer.make_can_msg_safety("LFA_ALT", 0, {"ADAS_ActvACILvl2Sta": 1})
    for param, param_sp in ((self.SAFETY_PARAM, self.SAFETY_PARAM_SP & ~HyundaiSafetyFlagsSP.CCNC),
                            (self.SAFETY_PARAM, self.SAFETY_PARAM_SP & ~HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING),
                            (self.SAFETY_PARAM & ~HyundaiSafetyFlags.CAMERA_SCC, self.SAFETY_PARAM_SP),
                            (self.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG, self.SAFETY_PARAM_SP)):
      self.safety.set_current_safety_param_sp(param_sp)
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param)
      self.safety.init_tests()
      self.assertFalse(self._tx(lfa_alt), (param, param_sp))


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFAAltAngle(HyundaiCanfdLFAAltAngleBase):

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFAAltAngle":
      cls.packer = None
      raise unittest.SkipTest


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFAAltAngleLong(hyundai_common.HyundaiLongitudinalBase, HyundaiCanfdLFAAltAngleBase):

  RELAY_MALFUNCTION_ADDRS = {0: (0xCB, 0x1A0, 0x161, 0x162), 2: (0x1CF, 0xEA)}
  FWD_BLACKLISTED_ADDRS = {0: [0x1CF, 0xEA], 2: [0xCB, 0x1A0, 0x161, 0x162]}

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)
  DISABLED_ECU_ACTUATION_MSG = (0x1a0, 0)

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFAAltAngleLong":
      cls.packer = None
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0):
    values = {"aReqRaw": accel, "aReqValue": accel}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=False)

  def test_button_sends(self):
    for btn in range(8):
      for main_btn in (0, 1):
        self.assertTrue(self._tx(self._button_msg(btn, main_button=main_btn, bus=self.BUTTONS_TX_BUS)))


class HyundaiCanfdLKASteeringAltButtonsMixin:
  packer: common.CANPackerSafety
  PT_BUS: int

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS if bus is None else bus, values)

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)
class TestHyundaiCanfdLKASteeringAltButtonsHybrid(HyundaiCanfdLKASteeringAltButtonsMixin, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CANFD_ALT_BUTTONS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x1AA, 1]]
  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")
class TestHyundaiCanfdLKASteeringAltAltButtonsHybrid(HyundaiCanfdLKASteeringAltButtonsMixin, TestHyundaiCanfdLKASteeringAltEVTorque):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT | \
                 HyundaiSafetyFlags.CANFD_ALT_BUTTONS

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0], [0x1AA, 1]]
  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")
class TestHyundaiCanfdLKASteeringLongEV(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x51, 0], [0x730, 1], [0x12a, 1], [0x160, 1],
             [0x1e0, 1], [0x1a0, 1], [0x1ea, 1], [0x200, 1], [0x345, 1], [0x1da, 1]]

  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4), 1: (0x1a0,)}  # LKAS, CAM_0x2A4, SCC_CONTROL

  DISABLED_ECU_UDS_MSG = (0x730, 1)

  STEER_MSG = "LFA"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  STEER_BUS = 1

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)
# Tests longitudinal for ICE, hybrid, EV cars with LFA steering
class TestHyundaiCanfdLFASteeringLongBase(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLFASteeringBase):

  FWD_BLACKLISTED_ADDRS = {2: [0x12a, 0x1e0, 0x1a0, 0x160]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1a0, 0x160)}  # LFA, LFAHDA_CLUSTER, SCC_CONTROL, ADRV_0x160

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=not self.EXTRA_SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC)
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLong(TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLong":
      raise unittest.SkipTest
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongAltButtons(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNC(TestHyundaiCanfdLFASteeringBase):

  TX_MSGS = [[0x12A, 0], [0x1E0, 0], [0x1CF, 2], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x161, 0x162), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0x12A, 0x1E0, 0x161, 0x162]}

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNC":
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.CCNC
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def test_ccnc_tx_msgs(self):
    for msg, bus in (("CCNC_0x161", 0), ("CCNC_0x162", 0), ("MDPS", 2)):
      self.assertTrue(self._tx(self.packer.make_can_msg_safety(msg, bus, {})))


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNCLong(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringCCNC):

  TX_MSGS = [[0x12A, 0], [0x1E0, 0], [0x1CF, 2], [0x1A0, 0], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1A0, 0x161, 0x162), 2: (0x1CF, 0xEA)}
  FWD_BLACKLISTED_ADDRS = {0: [0x1CF, 0xEA], 2: [0x12A, 0x1E0, 0x1A0, 0x161, 0x162]}

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNCLong":
      raise unittest.SkipTest

  def test_button_sends(self):
    for btn in range(8):
      for main_btn in (0, 1):
        self.assertTrue(self._tx(self._button_msg(btn, main_button=main_btn, bus=self.BUTTONS_TX_BUS)))


RADAR_SCC_COMBOS = [c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 0]


@parameterized_class(RADAR_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNCRadarLong(TestHyundaiCanfdLFASteeringLongBase):

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNCRadarLong":
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.CCNC
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

if __name__ == "__main__":
  unittest.main()
