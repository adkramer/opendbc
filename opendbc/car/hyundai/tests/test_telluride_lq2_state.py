"""Host verification of the Telluride LQ2 normal control interface.

These tests use the real ``get_params`` / ``get_params_sp`` -> ``CarInterface`` ->
``CI.update`` -> ``CI.apply`` path. Synthetic frames exercise the gate and decoder.

Nothing here configures a panda, builds firmware, or sends CAN to a vehicle.
"""

import unittest

from opendbc.can import CANParser, CANPacker
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.hyundai.tests.telluride_common import CANDIDATE, supported_interface
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type
_PACKER = CANPacker("hyundai_canfd_generated")


def _frame(name, counter, bus=1, **values):
  msg = _PACKER.dbc.name_to_msg[name]
  if "COUNTER" in msg.sigs:
    values.setdefault("COUNTER", counter)
  addr, dat, bus = _PACKER.make_can_msg(name, bus, values)
  return CanData(addr, dat, bus)


def _packet(n, gear=4, brake=0, wheels=(10.0, 10.0, 10.0, 10.0), steer=0.0, torque=0.0, gas=0.0,
            button=0, main_mode=0, acc_mode=0, cruise_standstill=0, distance_setting=0,
            v_set=255, distance_unit=1, hda=0, lfa_icon=0, relay_active=1, relay_gain=0.0,
            seatbelt=1, door=0, lat_accel=0.0, include_cb=True, include_cam=True):
  fl, fr, rl, rr = wheels
  frames = [
    _frame("GEAR_SHIFTER", n * 2, GEAR=gear),
    _frame("TCS", n, DriverBraking=brake, ACCEnable=0, ACC_REQ=0, aBasis=0),
    _frame("WHEEL_SPEEDS", n, WHL_SpdFLVal=fl, WHL_SpdFRVal=fr, WHL_SpdRLVal=rl, WHL_SpdRRVal=rr),
    _frame("STEERING_SENSORS", n, STEERING_ANGLE=steer, STEERING_RATE=0.0),
    _frame("MDPS", n, MDPS_EstStrAnglVal=steer, MDPS_StrTqSnsrVal=torque, MDPS_OutTqVal=0.0,
           MDPS_LkaFailSta=0, MDPS_ADAS_AciFltSig_Lv2=0, MDPS_ADASAciActvSta_Lv2=2 if relay_active == 2 else 1),
    _frame("IMU_01_10ms", n, IMU_LatAccelVal=lat_accel),
    _frame("ACCELERATOR_ALT", n * 2, ACCELERATOR_PEDAL=gas),
    _frame("WHEEL_BUTTONS_ALT", n * 2,
           RES_ACCEL_BTN=int(bool(button & 0x01)), SET_DECEL_BTN=int(bool(button & 0x02)),
           CANCEL_BTN=int(bool(button & 0x04)), MAIN_BTN=int(bool(button & 0x08)),
           LFA_BTN=int(bool(button & 0x80))),
    _frame("SCC_CONTROL", n, MainMode_ACC=main_mode, ACCMode=acc_mode,
           CRUISE_STANDSTILL=cruise_standstill, DISTANCE_SETTING=distance_setting, VSetDis=v_set),
    _frame("CRUISE_BUTTONS_ALT", n, DISTANCE_UNIT=distance_unit),
    _frame("SEATBELTS_ALT", n, DRIVER_SEATBELT=seatbelt),
    _frame("DOORS_ALT", n, DRIVER_DOOR=door),
    _frame("BLINKERS_ALT", n, LEFT_LAMP=0, RIGHT_LAMP=0, LEFT_ACTIVE=0, RIGHT_ACTIVE=0),
    _frame("LFAHDA_CLUSTER", n, HDA_ICON=hda, LFA_ICON=lfa_icon),
    _frame("FR_CMR_02_100ms", n, ISLW_SpdCluMainDis=0),
  ]
  if include_cb:
    frames.append(_frame("LFA_ALT", n, ADAS_ActvACILvl2Sta=relay_active,
                         ADAS_StrAnglReqVal=steer, ADAS_ACIAnglTqRedcGainVal=relay_gain))
  if include_cam:
    frames += [
      _frame("LKAS_ALT", n, bus=2, LKAS_ANGLE_ACTIVE=1),
      _frame("CAM_0x362", n, bus=2),
    ]
  return frames


def _lkas_alt(can_sends):
  frames = [CanData(addr, dat, bus) for addr, dat, bus in can_sends if addr == 0x110]
  if not frames:
    return None
  parser = CANParser("hyundai_canfd_generated", [(0x110, 100.0)], 0)
  parser.update([(0, frames)])
  return dict(parser.vl[0x110])


def _servo(lat_active=True, cancel=False, resume=False):
  cc = structs.CarControl(
    enabled=False, latActive=lat_active, longActive=False,
    cruiseControl=structs.CarControl.CruiseControl(cancel=cancel, resume=resume),
    actuators=structs.CarControl.Actuators(steeringAngleDeg=8.0, accel=0.0),
  ).as_reader()
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available, cc_sp.mads.enabled, cc_sp.mads.active = True, True, True
  return cc, cc_sp


class TestTellurideLQ2NormalInterface(unittest.TestCase):
  def setUp(self):
    self.CarInterface, self.CP, self.CP_SP = supported_interface()
    self.CI = self.CarInterface(self.CP, self.CP_SP)

  def _update(self, n, t=None, **kwargs):
    t = (1_000_000_000 if t is None else t) + n * 20_000_000
    return self.CI.update([(t, _packet(n, **kwargs))])

  def _warm(self, **kwargs):
    for n in range(8):
      cs, sp = self._update(n, **kwargs)
    return cs, sp

  def test_params_and_safety_config(self):
    self.assertEqual(self.CarInterface.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(self.CI.CC.__class__.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(self.CP.brand, "hyundai")
    self.assertFalse(self.CP.dashcamOnly)
    self.assertFalse(self.CP.openpilotLongitudinalControl)
    self.assertTrue(self.CP.pcmCruise)
    self.assertEqual(self.CP.steerControlType, structs.CarParams.SteerControlType.angle)
    self.assertEqual(self.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.hyundaiCanfd)
    # LKA steer + LKA_ALT + alt buttons + hybrid gas
    self.assertEqual(self.CP.safetyConfigs[0].safetyParam,
                     HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
                     HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.HYBRID_GAS)
    # angle model 0 (explicit baseline fallback) + Telluride hybrid RX + wheel buttons
    self.assertEqual(self.CP_SP.safetyParam,
                     HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX |
                     HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS)
    self.assertTrue(int(self.CP.flags) & int(HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS))
    self.assertTrue(int(self.CP.flags) & int(HyundaiFlags.CANFD_ALT_BODY_MSGS))
    self.assertEqual(set(self.CI.can_parsers), {Bus.pt, Bus.cam})
    self.assertEqual(self.CI.can_parsers[Bus.pt].bus, 1)
    self.assertEqual(self.CI.can_parsers[Bus.cam].bus, 2)

  def test_unsupported_fingerprint_is_dashcam_nooutput(self):
    CP = self.CarInterface.get_params(CANDIDATE, gen_empty_fingerprint(), [], False, False, False)
    CP_SP = self.CarInterface.get_params_sp(CP, CANDIDATE, gen_empty_fingerprint(), [], False, False, False)
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    CI = self.CarInterface(CP, CP_SP)
    cc, cc_sp = _servo(True)
    self.assertEqual(CI.apply(cc, cc_sp, 0)[1], [])

  def test_decodes_verified_signals(self):
    cs, _ = self._warm(gear=4, brake=1, wheels=(20.0, 20.0, 20.0, 20.0), steer=123.4, torque=210.0,
                       gas=0.2, main_mode=1, acc_mode=1, v_set=45, distance_unit=1,
                       hda=1, lfa_icon=2, relay_active=2, relay_gain=0.5, seatbelt=1, door=0)
    self.assertTrue(cs.canValid)
    self.assertEqual(str(cs.gearShifter), "drive")
    self.assertTrue(cs.brakePressed)
    self.assertTrue(cs.gasPressed)
    self.assertAlmostEqual(cs.steeringAngleDeg, 123.4, places=1)
    self.assertAlmostEqual(cs.steeringTorque, 210.0, places=0)
    self.assertTrue(cs.steeringPressed)
    self.assertTrue(cs.cruiseState.available)
    self.assertTrue(cs.cruiseState.enabled)
    self.assertAlmostEqual(cs.cruiseState.speed, 45 * CV.MPH_TO_MS, delta=1e-5)
    self.assertTrue(self.CI.CS.telluride_stock_acc_engaged)
    self.assertTrue(self.CI.CS.telluride_hda_active)

  def test_button_off_edges_and_unverified_knob_code(self):
    steps = (
      (0x00, []),
      (0x80, [(True, ButtonType.lkas)]),
      (0x00, [(False, ButtonType.lkas)]),
      (0x01, [(True, ButtonType.accelCruise)]),
      (0x00, [(False, ButtonType.accelCruise)]),
      (0x02, [(True, ButtonType.decelCruise)]),
      (0x00, [(False, ButtonType.decelCruise)]),
      (0x03, [(True, ButtonType.gapAdjustCruise)]),
      (0x00, [(False, ButtonType.gapAdjustCruise)]),
      (0x08, [(True, ButtonType.mainCruise)]),
      (0x00, [(False, ButtonType.mainCruise)]),
      (0x04, []),  # inherited LX3 CANCEL code, never observed on LQ2: not a button here
      (0x00, []),
    )
    for n, (button, expected) in enumerate(steps):
      cs, _ = self._update(n, button=button)
      self.assertEqual([(e.pressed, e.type) for e in cs.buttonEvents], expected, hex(button))

    # Releasing LFA makes the next press a fresh edge (the panda's MADS OFF/ON path).
    cs, _ = self._update(len(steps), button=0x80)
    self.assertEqual([(e.pressed, e.type) for e in cs.buttonEvents], [(True, ButtonType.lkas)])

  def test_gate_blocks_while_stock_acc_or_hda_engaged(self):
    for name, kwargs in (("acc", {"main_mode": 1, "acc_mode": 1, "v_set": 45}),
                         ("hda", {"main_mode": 1, "acc_mode": 4, "v_set": 45, "hda": 1})):
      with self.subTest(name=name):
        self.setUp()
        cs, sp = self._warm(**kwargs)
        self.assertTrue(cs.canValid)
        self.assertTrue(self.CI.CS.telluride_lateral_blocked)
        self.assertTrue(sp.stockLateralActive)
        cc, cc_sp = _servo(True)
        _, sends = self.CI.apply(cc, cc_sp, 2_000_000_000)
        self.assertFalse([s for s in sends if s[0] in (0x10B, 0x1CF, 0x1AA, 0x1A0)])
        msg = _lkas_alt(sends)
        self.assertIsNotNone(msg)
        self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 1)
        self.assertEqual(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)

  def test_gate_allows_lateral_when_acc_and_hda_off(self):
    cs, sp = self._warm(main_mode=1, acc_mode=4, v_set=45, steer=5.0, relay_active=1)
    self.assertTrue(cs.canValid)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)
    self.assertFalse(sp.stockLateralActive)
    cc, cc_sp = _servo(True)
    _, sends = self.CI.apply(cc, cc_sp, 2_000_000_000)
    self.assertFalse([s for s in sends if s[0] in (0x10B, 0x1CF, 0x1AA, 0x1A0)])
    msg = _lkas_alt(sends)
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)
    self.assertGreater(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)

  def test_gate_fails_closed_on_stale_or_missing_feedback(self):
    self._warm(main_mode=1, acc_mode=4, v_set=45)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)

    # No CAN at +1 s: the E-CAN feedback is stale even though the parser's 10 s per-message
    # liveness has not expired, so the platform gate must block.
    cs, sp = self.CI.update([(3_000_000_000, [])])
    self.assertTrue(self.CI.CS.telluride_lateral_blocked)
    self.assertIn("stale feedback", self.CI.CS.telluride_lateral_block_reason)
    self.assertTrue(sp.stockLateralActive)

    # Missing 0xCB or camera 0x110 specifically, with everything else still live.
    for name, kwargs in (("cb", {"include_cb": False}), ("cam", {"include_cam": False})):
      with self.subTest(name=name):
        self.setUp()
        self._warm(main_mode=1, acc_mode=4, v_set=45)
        self.assertFalse(self.CI.CS.telluride_lateral_blocked)
        cs, _ = self.CI.update([(2_000_000_000, _packet(10, main_mode=1, acc_mode=4, v_set=45, **kwargs))])
        self.assertTrue(self.CI.CS.telluride_lateral_blocked)
        self.assertIn("stale feedback", self.CI.CS.telluride_lateral_block_reason)

  def test_cancel_and_resume_are_not_spoofed(self):
    self._warm(main_mode=1, acc_mode=4, v_set=45)
    cc, cc_sp = _servo(True, cancel=True, resume=True)
    _, sends = self.CI.apply(cc, cc_sp, 2_000_000_000)
    self.assertFalse([s for s in sends if s[0] in (0x10B, 0x1CF, 0x1AA, 0x1A0)])

  def test_feedback_frames_parse(self):
    # Synthetic 0xCB/0x1A0/0x1E0 frames exercise the same parser path the gate consumes.
    frames = _packet(0, main_mode=1, acc_mode=4, v_set=45, hda=1, relay_active=2, relay_gain=0.5)

    cb = CANParser("hyundai_canfd_generated", [(0xCB, 100.0)], 1)
    cb.update([(1_000_000_000, [f for f in frames if f.address == 0xCB])])
    self.assertGreater(cb.ts_nanos[0xCB]["COUNTER"], 0)
    self.assertEqual(int(cb.vl[0xCB]["ADAS_ActvACILvl2Sta"]), 2)

    acc = CANParser("hyundai_canfd_generated", [(0x1A0, 50.0)], 1)
    acc.update([(1_000_000_000, [f for f in frames if f.address == 0x1A0])])
    self.assertEqual(int(acc.vl[0x1A0]["ACCMode"]), 4)

    hda = CANParser("hyundai_canfd_generated", [(0x1E0, 20.0)], 1)
    hda.update([(1_000_000_000, [f for f in frames if f.address == 0x1E0])])
    self.assertEqual(int(hda.vl[0x1E0]["HDA_ICON"]), 1)


if __name__ == "__main__":
  unittest.main()
