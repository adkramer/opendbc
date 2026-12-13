"""Host verification of the Telluride LQ2 normal control interface.

These tests use the real ``get_params`` / ``get_params_sp`` -> ``CarInterface`` ->
``CI.update`` -> ``CI.apply`` path. Synthetic frames exercise the gate and decoder.

Nothing here configures a panda, builds firmware, or sends CAN to a vehicle.
"""

import unittest

from opendbc.can import CANParser, CANPacker
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.carcontroller import compute_torque_reduction_gain, get_angle_safety_cp
from opendbc.car.hyundai.tests.telluride_common import CANDIDATE, SUPPORTED_FINGERPRINT, supported_interface
from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.hyundai.adrv_relay import HOLD_FRAMES, PERSIST_FRAMES, PRESSED_GRACE_FRAMES
from opendbc.sunnypilot.car.hyundai.values import (HyundaiFlagsSP, HyundaiSafetyFlagsSP, HyundaiAngleSteeringModel,
                                                   ANGLE_MODEL_MASK, ANGLE_MODEL_SHIFT, encode_angle_model_id)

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
            relay_angle=None, seatbelt=1, door=0, lat_accel=0.0, include_cb=True, include_cam=True,
            mdps_active=None):
  fl, fr, rl, rr = wheels
  mdps_active = (2 if relay_active == 2 else 1) if mdps_active is None else mdps_active
  frames = [
    _frame("GEAR_SHIFTER", n * 2, GEAR=gear),
    _frame("TCS", n, DriverBraking=brake, ACCEnable=0, ACC_REQ=0, aBasis=0),
    _frame("WHEEL_SPEEDS", n, WHL_SpdFLVal=fl, WHL_SpdFRVal=fr, WHL_SpdRLVal=rl, WHL_SpdRRVal=rr),
    _frame("STEERING_SENSORS", n, STEERING_ANGLE=steer, STEERING_RATE=0.0),
    _frame("MDPS", n, MDPS_EstStrAnglVal=steer, MDPS_StrTqSnsrVal=torque, MDPS_OutTqVal=0.0,
           MDPS_LkaFailSta=0, MDPS_ADAS_AciFltSig_Lv2=0, MDPS_ADASAciActvSta_Lv2=mdps_active),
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
                         ADAS_StrAnglReqVal=steer if relay_angle is None else relay_angle,
                         ADAS_ACIAnglTqRedcGainVal=relay_gain))
  if include_cam:
    frames += [
      _frame("LKAS_ALT", n, bus=2, LKAS_ANGLE_ACTIVE=1),
      _frame("CAM_0x362", n, bus=2),
    ]
  return frames


def _bad_checksum(frame):
  """Same frame with one data byte flipped: the parser drops it, so its signal timestamps never advance."""
  dat = bytearray(frame.dat)
  dat[-1] ^= 0x01
  return CanData(frame.address, bytes(dat), frame.src)


def _lkas_alt(can_sends):
  frames = [CanData(addr, dat, bus) for addr, dat, bus in can_sends if addr == 0x110]
  if not frames:
    return None
  parser = CANParser("hyundai_canfd_generated", [(0x110, 100.0)], 0)
  parser.update([(0, frames)])
  return dict(parser.vl[0x110])


def _servo(lat_active=True, cancel=False, resume=False, steering_angle_deg=8.0):
  cc = structs.CarControl(
    enabled=False, latActive=lat_active, longActive=False,
    cruiseControl=structs.CarControl.CruiseControl(cancel=cancel, resume=resume),
    actuators=structs.CarControl.Actuators(steeringAngleDeg=steering_angle_deg, accel=0.0),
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
    # Telluride hybrid RX + wheel buttons + the Palisade LX3 proxy encoded in angle-model bits [11:14]
    self.assertEqual(self.CP_SP.safetyParam,
                     HyundaiSafetyFlagsSP.CANFD_ANGLE_STEERING | HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX |
                     HyundaiSafetyFlagsSP.CANFD_ALT_WHEEL_BUTTONS |
                     encode_angle_model_id(HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3))
    self.assertEqual((self.CP_SP.safetyParam >> ANGLE_MODEL_SHIFT) & ANGLE_MODEL_MASK,
                     HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3)
    self.assertTrue(int(self.CP.flags) & int(HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS))
    self.assertTrue(int(self.CP.flags) & int(HyundaiFlags.CANFD_ALT_BODY_MSGS))
    # The relay monitor is enabled, but none of the LX3 HDA-road / stock-LFA-takeover behavior is.
    self.assertTrue(int(self.CP_SP.flags) & int(HyundaiFlagsSP.CANFD_ADRV_RELAY_WATCHDOG))
    self.assertFalse(int(self.CP_SP.flags) & int(HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER))
    self.assertEqual(set(self.CI.can_parsers), {Bus.pt, Bus.cam})
    self.assertEqual(self.CI.can_parsers[Bus.pt].bus, 1)
    self.assertEqual(self.CI.can_parsers[Bus.cam].bus, 2)

  def test_unsupported_fingerprint_is_dashcam_nooutput(self):
    CP = self.CarInterface.get_params(CANDIDATE, gen_empty_fingerprint(), [], False, False, False)
    CP_SP = self.CarInterface.get_params_sp(CP, CANDIDATE, gen_empty_fingerprint(), [], False, False, False)
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    self.assertEqual((CP_SP.safetyParam >> ANGLE_MODEL_SHIFT) & ANGLE_MODEL_MASK,
                     HyundaiAngleSteeringModel.BASELINE)
    CI = self.CarInterface(CP, CP_SP)
    cc, cc_sp = _servo(True)
    self.assertEqual(CI.apply(cc, cc_sp, 0)[1], [])

  def test_unsupported_angle_fingerprint_keeps_baseline_model(self):
    # Even when the message set still looks like LKA angle steering (LFA_ALT present), an unsupported
    # LQ2 (here: no matching firmware) must stay noOutput and must not get the supported path's
    # Palisade proxy. The base interface leaves the model at 0 in that case.
    CP = self.CarInterface.get_params(CANDIDATE, SUPPORTED_FINGERPRINT, [], False, False, False)
    CP_SP = self.CarInterface.get_params_sp(CP, CANDIDATE, SUPPORTED_FINGERPRINT, [], False, False, False)
    self.assertTrue(CP.dashcamOnly)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    self.assertEqual((CP_SP.safetyParam >> ANGLE_MODEL_SHIFT) & ANGLE_MODEL_MASK,
                     HyundaiAngleSteeringModel.BASELINE)
    CI = self.CarInterface(CP, CP_SP)
    cc, cc_sp = _servo(True)
    self.assertEqual(CI.apply(cc, cc_sp, 0)[1], [])

  def test_angle_safety_vm_tracks_explicit_and_selected_models(self):
    # The host clamp uses the same physics as the panda's encoded model. Model 0 and an explicitly
    # selected Sportage (1) map to the existing baseline; the LQ2 supported path selects Palisade (11).
    for model, expected in ((HyundaiAngleSteeringModel.BASELINE, CAR.KIA_SPORTAGE_HEV_2026),
                            (HyundaiAngleSteeringModel.KIA_SPORTAGE_HEV_2026, CAR.KIA_SPORTAGE_HEV_2026),
                            (HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3, CAR.HYUNDAI_PALISADE_LX3)):
      with self.subTest(model=model):
        self.assertEqual(get_angle_safety_cp(model).carFingerprint, expected)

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
    self.assertEqual(self.CI.CS.telluride_lfa_icon, 2)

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

  def _apply_active_lkas(self):
    cc, cc_sp = _servo(True)
    _, sends = self.CI.apply(cc, cc_sp, 2_000_000_000)
    # Stock ACC/HDA/lane buttons stay untouched: only our LKAS request and the lane-line suppressor.
    self.assertEqual({s[0] for s in sends} - {0x110, 0x362}, set())
    msg = _lkas_alt(sends)
    self.assertIsNotNone(msg)
    return msg

  def test_gate_allows_lateral_with_stock_acc_engaged(self):
    cs, sp = self._warm(main_mode=1, acc_mode=1, v_set=45, steer=5.0, relay_active=1)
    self.assertTrue(cs.canValid)
    self.assertTrue(self.CI.CS.telluride_stock_acc_engaged)
    self.assertFalse(self.CI.CS.telluride_hda_active)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)
    self.assertFalse(sp.stockLateralActive)
    msg = self._apply_active_lkas()
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)
    self.assertGreater(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)

  def test_brake_acc_cancel_does_not_pause_lateral(self):
    # The car cancels ACC with the brake: ACCMode 1 -> 4 while MainMode_ACC stays on. That is a
    # stock-longitudinal event only; it must not make the vehicle gate drop lateral. The inherited
    # MADS main-off behavior is a separate 0x08 edge and is untouched.
    self._warm(main_mode=1, acc_mode=1, v_set=45)
    cs, sp = self._update(9, main_mode=1, acc_mode=4, v_set=45, brake=1)
    self.assertTrue(cs.canValid)
    self.assertTrue(cs.brakePressed)
    self.assertFalse(cs.cruiseState.enabled)
    self.assertTrue(cs.cruiseState.available)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)
    self.assertFalse(sp.stockLateralActive)
    msg = self._apply_active_lkas()
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)

  def test_hda_icon_alone_does_not_yield(self):
    # LQ2 factory data: HDA_ICON lit while LFA/0xCB had already been steering for 14.6 s and kept
    # steering after it cleared. If the ADAS ECU relays our command faithfully, the icon is not an
    # authority signal and must not pause lateral. The relay watchdog is the gate.
    cs, sp = self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2, steer=5.0, relay_active=1)
    self.assertTrue(cs.canValid)
    self.assertTrue(self.CI.CS.telluride_hda_active)
    self.assertEqual(self.CI.CS.telluride_lfa_icon, 2)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)
    self.assertFalse(sp.stockLateralActive)
    msg = self._apply_active_lkas()
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)

  def test_gate_allows_lateral_when_acc_and_hda_off(self):
    # ACC-off rollback: the previous milestone's allowed state must stay allowed and unchanged.
    cs, sp = self._warm(main_mode=1, acc_mode=4, v_set=45, steer=5.0, relay_active=1)
    self.assertTrue(cs.canValid)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)
    self.assertFalse(sp.stockLateralActive)
    msg = self._apply_active_lkas()
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)
    self.assertGreater(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)

  def _drive_acc_to_hda(self, n, relay, frames, lat_active=True, button=0, include_cb=True,
                        corrupt_cb=False, torque=0.0, mdps_active=None, wheel_speed_kph=10.0,
                        steering_angle_deg=8.0):
    """One 100 Hz step with the previous controller output relayed on 0xCB.

    ``relay`` is ``None`` for a faithful one-frame-late echo, or ``(angle, gain, active)`` for a
    substitution. Returns the last CarState and the last send list.
    """
    cs = sp = sends = None
    for _ in range(frames):
      n += 1
      if relay is None:
        cmd_angle, cmd_gain, cmd_active = self.CI.CS.op_lat_cmd
        relay_frame = (cmd_angle, cmd_gain, 2 if cmd_active else 1)
      else:
        relay_frame = relay
      t = 1_000_000_000 + n * 20_000_000
      packet = _packet(n, main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2,
                        button=button, steer=self.CI.CS.op_lat_cmd[0], torque=torque,
                        wheels=(wheel_speed_kph,) * 4,
                       relay_angle=relay_frame[0], relay_gain=relay_frame[1],
                       relay_active=relay_frame[2], include_cb=include_cb, mdps_active=mdps_active)
      if corrupt_cb:
        packet = [_bad_checksum(f) if f.address == 0x0CB else f for f in packet]
      cs, sp = self.CI.update([(t, packet)])
      cc, cc_sp = _servo(lat_active, steering_angle_deg=steering_angle_deg)
      _, sends = self.CI.apply(cc, cc_sp, t)
    return n, cs, sp, sends

  def test_acc_to_hda_faithful_relay_keeps_lateral(self):
    # ACC engaged and the HDA icon lit, but Kia keeps relaying 0x110 to 0xCB. The relay matches our
    # command through the gain ramp, so nothing should fault and LKAS stays active.
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    _, cs, sp, sends = self._drive_acc_to_hda(20, None, 300)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertFalse(cs.steerFaultTemporary)
    self.assertFalse(sp.stockLateralActive)
    self.assertEqual({s[0] for s in sends} - {0x110, 0x362}, set())
    msg = _lkas_alt(sends)
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)
    self.assertGreater(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)
    self.assertEqual(int(msg["LFA_BUTTON"]), 0)  # no Palisade-style stock-LFA spoof

  def test_controller_uses_lq2_handoff_blend(self):
    # At 10 m/s, settle on the light-touch shelf, then push and release.
    def step(n, frames, torque):
      next_n, cs, _, sends = self._drive_acc_to_hda(n, None, frames, torque=torque, wheel_speed_kph=36.0)
      msg = _lkas_alt(sends)
      self.assertAlmostEqual(cs.vEgoRaw, 10.0, places=2)
      self.assertFalse(cs.steerFaultTemporary)
      self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)
      return next_n, msg["ADAS_ACIAnglTqRedcGainVal"], msg["ADAS_StrAnglReqVal"]

    self._warm(main_mode=1, acc_mode=4, v_set=45, steer=5.0, relay_active=1, wheels=(36.0,) * 4)
    n, shelf, angle = step(8, 240, 150.0)
    self.assertAlmostEqual(shelf, compute_torque_reduction_gain(150.0, 10.0, True, shelf), delta=0.001)
    n, first_push, push_angle = step(n, 1, 350.0)
    self.assertAlmostEqual(push_angle, angle, delta=0.1)
    self.assertGreater(shelf - first_push, 0.0)
    self.assertLessEqual(shelf - first_push, 0.0161)  # 0.014 limit plus CAN quantization
    n, gain, _ = step(n, 80, 350.0)
    common = lx3 = 0.6
    for _ in range(400):
      common = compute_torque_reduction_gain(350.0, 10.0, True, common)
      lx3 = compute_torque_reduction_gain(350.0, 10.0, True, lx3, fast_handoff=True)
    self.assertAlmostEqual(gain, common + 0.8 * (lx3 - common), delta=0.008)
    n, first_release, _ = step(n, 1, 150.0)
    self.assertAlmostEqual(first_release - gain, 0.004, delta=0.0001)
    _, recovered, _ = step(n, 220, 150.0)
    self.assertAlmostEqual(recovered, shelf, delta=0.001)

  def test_high_speed_request_is_clamped_to_panda_angle_model_limit(self):
    # The supported path selects panda angle model 11 (Palisade LX3 physics), whose highway angle
    # bound is slightly tighter than the Telluride host model. If the controller kept its larger
    # host limit the panda would drop the frame and the ADRV relay would drop lateral. It must
    # instead send a valid clamped command: still active, still nonzero gain, at or below the limit.
    v = 40.0
    limits = CarControllerParams(self.CP)
    model = (self.CP_SP.safetyParam >> ANGLE_MODEL_SHIFT) & ANGLE_MODEL_MASK
    self.assertEqual(model, HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3)
    lq2_max = get_max_angle_vm(v, VehicleModel(self.CP), limits)
    panda_max = get_max_angle_vm(v, VehicleModel(get_angle_safety_cp(model)), limits)
    self.assertLessEqual(panda_max, lq2_max)

    # Hold a request that is clearly beyond the panda's bound.
    request = panda_max + 2.0
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2, wheels=(v * CV.MS_TO_KPH,) * 4)
    _, cs, _, sends = self._drive_acc_to_hda(20, None, 400, steering_angle_deg=request,
                                             wheel_speed_kph=v * CV.MS_TO_KPH)
    self.assertAlmostEqual(cs.vEgoRaw, v, places=1)
    self.assertFalse(cs.steerFaultTemporary)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)

    msg = _lkas_alt(sends)
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 2)  # still steering, not the None failsafe
    self.assertGreater(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)  # gain was not zeroed
    sent = msg["ADAS_StrAnglReqVal"]
    self.assertLessEqual(abs(sent), panda_max + 0.1)  # within the panda's model
    self.assertGreater(abs(sent), panda_max - 0.5)  # held at the limit, not dropped to 0

  def test_acc_to_hda_substituted_relay_yields_and_holds(self):
    # Same ACC/HDA state, but the ADAS ECU substitutes its own angle/gain. The watchdog must trip,
    # raise steerFaultTemporary, and the controller must emit an inactive LKAS frame even though the
    # caller still requests lateral. A sustained substitution must not auto-rearm.
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, cs, sp, sends = self._drive_acc_to_hda(20, None, 300)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)

    nn, cs, sp, sends = self._drive_acc_to_hda(nn, (0.0, 0.20, 2), 40)
    self.assertTrue(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertTrue(cs.steerFaultTemporary)
    self.assertFalse(sp.stockLateralActive)
    msg = _lkas_alt(sends)
    self.assertEqual(int(msg["LKAS_ANGLE_ACTIVE"]), 1)
    self.assertEqual(msg["ADAS_ACIAnglTqRedcGainVal"], 0.0)
    self.assertFalse(self.CI.CS.op_lat_cmd[2])

    # The substitute is still holding 0xCB active with its own gain: the 5 s hold must not run down.
    nn, cs, sp, sends = self._drive_acc_to_hda(nn, (0.0, 0.50, 2), HOLD_FRAMES * 4)
    self.assertTrue(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

    # It finally releases the relay and the watchdog hold runs out, but the app's lateral permission
    # was never dropped. The car path must stay inactive: recovery alone does not re-arm.
    nn, cs, sp, sends = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), HOLD_FRAMES)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertTrue(self.CI.CC.telluride_reentry_required)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

  def test_authority_loss_requires_fresh_lfa_after_recovery(self):
    # Regression: relay fault -> recovery with MADS latActive still high must not re-arm, and only a
    # fresh driver LFA press through a low-permission app state may clear the car-side gate.
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, _, sends = self._drive_acc_to_hda(20, None, 300)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 2)

    nn, cs, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.20, 2), 40)
    self.assertTrue(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertTrue(self.CI.CC.telluride_reentry_required)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

    # A press made while the authority is still lost is ignored, and so is a latActive false/true
    # pulse without any driver press after the relay releases.
    nn, _, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.20, 2), 1, button=0x80)
    self.assertTrue(self.CI.CC.telluride_reentry_required)
    nn, _, _, _ = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), HOLD_FRAMES, button=0)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)
    nn, _, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), 1, lat_active=False)
    nn, _, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), 1, lat_active=True)
    self.assertTrue(self.CI.CC.telluride_reentry_required)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

    # A press with stale high permission still does not clear it.
    nn, _, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), 1, lat_active=True, button=0x80)
    self.assertTrue(self.CI.CC.telluride_reentry_required)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

    # Normal app transition: permission low, then a fresh driver press. That clears the latch.
    nn, _, _, _ = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), 1, lat_active=False, button=0)
    nn, _, _, sends = self._drive_acc_to_hda(nn, (0.0, 0.0, 1), 1, lat_active=False, button=0x80)
    self.assertFalse(self.CI.CC.telluride_reentry_required)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)
    nn, _, _, sends = self._drive_acc_to_hda(nn, None, 1, lat_active=True, button=0)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 2)

  def test_gate_fails_closed_on_stale_or_missing_feedback(self):
    self._warm(main_mode=1, acc_mode=4, v_set=45)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)

    # No CAN at +1 s: the E-CAN feedback is stale even though the parser's 10 s per-message
    # liveness has not expired, so the platform gate must block.
    cs, sp = self.CI.update([(3_000_000_000, [])])
    self.assertTrue(self.CI.CS.telluride_lateral_blocked)
    self.assertIn("stale feedback", self.CI.CS.telluride_lateral_block_reason)
    self.assertTrue(sp.stockLateralActive)
    # Trusted feedback that disappears is a fault, so lateral cannot silently resume when the bus returns.
    self.assertTrue(cs.steerFaultTemporary)

    # Missing 0xCB or camera 0x110 specifically, with everything else still live.
    for name, kwargs in (("cb", {"include_cb": False}), ("cam", {"include_cam": False})):
      with self.subTest(name=name):
        self.setUp()
        self._warm(main_mode=1, acc_mode=4, v_set=45)
        self.assertFalse(self.CI.CS.telluride_lateral_blocked)
        cs, _ = self.CI.update([(2_000_000_000, _packet(10, main_mode=1, acc_mode=4, v_set=45, **kwargs))])
        self.assertTrue(self.CI.CS.telluride_lateral_blocked)
        self.assertIn("stale feedback", self.CI.CS.telluride_lateral_block_reason)

  def test_no_feedback_at_startup_blocks_without_steer_fault(self):
    cs, sp = self.CI.update([(1_000_000_000, [])])
    self.assertFalse(cs.canValid)
    self.assertTrue(self.CI.CS.telluride_lateral_blocked)
    self.assertTrue(sp.stockLateralActive)
    # The gate is closed, but the car has not been trusted yet: no "Steering Assist Temporarily
    # Unavailable" alert on every cold start.
    self.assertFalse(cs.steerFaultTemporary)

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

  # --- display-only COMMA STEERING telemetry: carStateSP.commaSteeringConfirmed ---

  def test_comma_steering_defaults_false_and_fingerprint_is_not_evidence(self):
    self.assertFalse(structs.CarStateSP().commaSteeringConfirmed)
    # The supported LQ2 fingerprint, HDA/ACC on and 0xCB active are all present, but the controller has
    # not produced an output yet, so there is no positive match.
    cs, sp = self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2,
                        relay_active=2, relay_gain=0.85, steer=5.0)
    self.assertTrue(cs.canValid)
    self.assertFalse(sp.commaSteeringConfirmed)
    self.assertFalse(self.CI.CS.out_sp.commaSteeringConfirmed)

  def test_comma_steering_confirms_only_a_faithful_active_relay(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    _, cs, sp, sends = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(cs.canValid)
    self.assertTrue(self.CI.CS.op_lat_cmd[2])
    self.assertTrue(sp.commaSteeringConfirmed)
    self.assertTrue(self.CI.CS.out_sp.commaSteeringConfirmed)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 2)

  def test_comma_steering_false_without_a_positive_match(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    # 0xCB stays active with our angle but carries the ADRV's own gain: a substitution, not our output.
    cmd_angle, cmd_gain, _ = self.CI.CS.op_lat_cmd
    nn, _, sp, _ = self._drive_acc_to_hda(nn, (cmd_angle, 0.20, 2), 1)
    self.assertFalse(sp.commaSteeringConfirmed)
    # Our angle and gain with an inactive 0xCB are also not a positive match.
    nn, _, sp, _ = self._drive_acc_to_hda(nn, (cmd_angle, cmd_gain, 1), 1)
    self.assertFalse(sp.commaSteeringConfirmed)

  def test_comma_steering_false_on_driver_override(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    nn, cs, sp, _ = self._drive_acc_to_hda(nn, None, 12, torque=500.0)
    self.assertTrue(cs.steeringPressed)
    self.assertFalse(sp.commaSteeringConfirmed)

    # After the release and the watchdog's override grace, a faithful relay confirms again.
    nn, _, sp, _ = self._drive_acc_to_hda(nn, None, PRESSED_GRACE_FRAMES + 10)
    self.assertTrue(sp.commaSteeringConfirmed)

  def test_comma_steering_false_on_stale_or_invalid_relay(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    # 0xCB missing for three frames (60 ms): the badge's own freshness bound has expired even though the
    # platform's generic 10-frame liveness gate has not dropped lateral.
    nn, _, sp, _ = self._drive_acc_to_hda(nn, None, 3, include_cb=False)
    self.assertFalse(sp.commaSteeringConfirmed)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)

    # Checksum-invalid 0xCB frames are dropped by the parser, so their signal timestamps do not advance.
    nn, _, sp, _ = self._drive_acc_to_hda(nn, None, 1)
    self.assertTrue(sp.commaSteeringConfirmed)
    nn, _, sp, _ = self._drive_acc_to_hda(nn, None, 3, corrupt_cb=True)
    self.assertFalse(sp.commaSteeringConfirmed)
    self.assertFalse(self.CI.CS.telluride_lateral_blocked)

  def test_comma_steering_needs_fresh_mdps_angle_control_active(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    nn, _, sp, _ = self._drive_acc_to_hda(nn, None, 1, mdps_active=1)
    self.assertFalse(sp.commaSteeringConfirmed)

  def test_comma_steering_false_when_output_is_withheld_after_app_latactive(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    # App lateral permission stays high, but the relay substitution trips the authority fault and the
    # controller withholds the LKAS output. The badge must follow the real output, not the app request.
    nn, cs, sp, sends = self._drive_acc_to_hda(nn, (0.0, 0.20, 2), PERSIST_FRAMES)
    self.assertTrue(self.CI.CS.adrv_relay_watchdog.fault)
    self.assertFalse(self.CI.CS.op_lat_cmd[2])
    self.assertFalse(sp.commaSteeringConfirmed)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)

  def test_comma_steering_false_when_app_does_not_request_lateral(self):
    self._warm(main_mode=1, acc_mode=1, v_set=45, hda=1, lfa_icon=2)
    nn, _, sp, _ = self._drive_acc_to_hda(20, None, 300)
    self.assertTrue(sp.commaSteeringConfirmed)

    nn, _, sp, sends = self._drive_acc_to_hda(nn, None, 3, lat_active=False)
    self.assertFalse(sp.commaSteeringConfirmed)
    self.assertEqual(int(_lkas_alt(sends)["LKAS_ANGLE_ACTIVE"]), 1)


if __name__ == "__main__":
  unittest.main()
