"""Normal-interface integration for the 2027 Kia Telluride (LQ2), hybrid, HDA2.

This is the real Hyundai CAN-FD control path, not a recognition-only MOCK:
``get_car`` -> ``CarInterface.get_params`` -> ``CI.update`` -> ``CI.apply`` uses the standard
Hyundai ``CarState``/``CarController`` with Telluride-specific message selection.

Supported configuration (the exact observed car, verified from read-only vehicle traffic):
  * CAN-FD, LKA steering: camera LKAS_ALT (0x110) on the camera bus (2), ADAS ECU LFA_ALT
    (0xCB) on E-CAN (1), MDPS 0xEA. The MDPS is what steers; 0xCB is the authority channel.
  * Accelerator: ACCELERATOR_ALT (0x105, 32 B, E-CAN, ~50 Hz, COUNTER +2). ACCELERATOR (0x35)
    and the 32 B ACCELERATOR_BRAKE_ALT (0x100) are absent.
  * Buttons: WHEEL_BUTTONS_ALT (0x10B, 16 B, 25 Hz, COUNTER +2) button-ID byte: RES 0x01,
    SET 0x02, gap 0x03, main 0x08, LFA 0x80. CRUISE_BUTTONS (0x1CF) is absent; the 0x1AA
    button fields never move. The knob/CANCEL code 0x04 has never been observed on this car.
  * Body/feedback: SEATBELTS_ALT (0x3E0), DOORS_ALT (0x3E2), BLINKERS_ALT (0x3E3),
    SCC_CONTROL (0x1A0), LFAHDA_CLUSTER (0x1E0), CCNC 0x161/0x162.
  * Stock longitudinal only (no ADAS ECU firmware in the fingerprint): openpilotLongitudinalControl
    is forced off, pcmCruise is true.

Second milestone: stock ACC and HDA2 are not lateral gates; relay fidelity is. Lateral is allowed
while the ADAS ECU is actually relaying our request:
  * Stock ACC and HDA2 remain entirely factory-controlled. The Telluride controller sends no
    cruise/lane button, no SCC_CONTROL/ACCELERATOR frame and no LFA_ALT (0xCB). Only LKAS_ALT
    (0x110) and the CAM_0x362 lane-line suppressor leave the comma.
  * Stock ACC being engaged is not a lateral gate. HDA_ICON being lit is not a lateral gate
    either: in the passive HDA capture HDA_ICON was lit for 29.4 s while factory LFA (LFA_ICON=2
    and 0xCB active) had already started 14.6 s earlier and continued 8.1 s after; the steering path
    did not change when the icon lit. HDA_ICON is kept as telemetry only.
  * The authority gate is the relay. The existing AdrvRelayWatchdog compares the angle/gain we put
    on 0x110 with LFA_ALT (0xCB), the signal the MDPS follows. If a sustained mismatch shows that
    the ADAS ECU is substituting its own request, ``steerFaultTemporary`` is raised and the
    controller independently turns the LKAS frame inactive. No stock button is spoofed to take the
    wheel back, and no Palisade-only HDA-road pre-yield or LFA takeover is enabled.
  * Feedback liveness still fails closed. Missing/stale camera or E-CAN signals pause lateral via
    the generic ``CarStateSP.stockLateralActive`` path. If feedback had been valid and is then
    lost, ``steerFaultTemporary`` is raised as well, so a sustained loss needs a fresh engagement
    rather than silently resuming when the bus returns.

Recovery after a relay fault is explicit: the watchdog hold (5 s at 100 Hz) only runs down while
0xCB is idle (inactive, or active with no torque-reduction gain of its own), so a sustained
substitution never auto-rearms. Once the relay is idle the fault clears, but the controller keeps
the LKAS frame inactive even if the app's lateral permission stayed high. Re-entry requires a fresh
driver LFA press after a clean frame with permission already low; a press made during the loss, a
latActive false/true pulse with no press, or a press while permission is still high does not clear
it. Releasing ACC or braking is not a recovery action.

Unsupported configurations are not presented as ready. Any other LQ2 fingerprint/message set
falls back to ``dashcamOnly`` + the panda ``noOutput`` safety model from ``_get_params``.

Observed in read-only car logs: active ACC-off commands were echoed on 0xCB within 0.2 deg p95
(about 3,500 samples replayed against the unmodified watchdog: no faults). That is ACC-off
active-relay evidence only. It does not show what the LQ2 ADAS ECU does with comma 0x110 while
stock ACC/HDA is engaged. If it substitutes its own request, the watchdog is the detector and
lateral yields.

Still unverified on a vehicle (state this, do not assume):
  * Relay behavior while stock ACC and/or HDA2 is engaged. A faithful relay means lateral can
    stay active through the icon; a substitution means it drops. No active-comma LQ2 log covers
    either case yet.
  * Whether the LQ2 stock lane centering can be switched off, and by which message. The LX3 LFA
    button spoof is not evidenced here and is deliberately not enabled, so there is no automatic
    hand-back from factory HDA2: the driver has to re-engage after the stock system releases.
  * The LQ2 angle model. No LQ2 model has been measured, so the supported path selects the existing
    Palisade LX3 panda model (id 11) as a local candidate proxy. That is neither a Telluride
    measurement nor a proven LQ2 limit. A measured wheelbase/steering ratio/slip factor and a
    dedicated panda model id are required to replace it.
  * Brake/cancel/override behavior with comma lateral active, steering tracking and authority.
"""

from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.carcontroller import CarController as HyundaiCarController
from opendbc.car.hyundai.carstate import CarState as HyundaiCarState
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface as HyundaiCarInterface
from opendbc.car.hyundai.values import CAR, Buttons, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import (HyundaiFlagsSP, HyundaiSafetyFlagsSP, HyundaiAngleSteeringModel,
                                                  ANGLE_MODEL_MASK, ANGLE_MODEL_SHIFT, encode_angle_model_id)

ButtonType = structs.CarState.ButtonEvent.Type

CANDIDATE = str(CAR.KIA_TELLURIDE_LQ2)

# The exact supported message set and payload lengths. These are the messages the normal Hyundai
# CarState/Controller actually reads on this platform; a missing message or a different length
# would make the gate invalid (and canValid false), so it is also the "is this the car we wired"
# boundary. A wrong-length fingerprint is not upgraded into a control path.
_REQUIRED_ECAN = {
  0x0A0: 24,  # WHEEL_SPEEDS
  0x0CB: 24,  # LFA_ALT feedback from the ADAS ECU, the channel the MDPS follows
  0x0EA: 24,  # MDPS (steering angle/torque/status)
  0x0FA: 32,  # hybrid present (drives the 0x105 accelerator decode)
  0x105: 32,  # ACCELERATOR_ALT, +2 counter
  0x10B: 16,  # WHEEL_BUTTONS_ALT, +2 counter
  0x125: 16,  # STEERING_SENSORS
  0x130: 16,  # GEAR_SHIFTER, +2 counter
  0x161: 32,  # CCNC_0x161
  0x162: 32,  # CCNC_0x162
  0x175: 24,  # TCS
  0x1A0: 32,  # SCC_CONTROL (stock ACC state)
  0x1AA: 16,  # CRUISE_BUTTONS_ALT (liveness; its button fields are dead on this car)
  0x1E0: 16,  # LFAHDA_CLUSTER (HDA/LFA indicators)
  0x3E0: 24,  # SEATBELTS_ALT
  0x3E2: 16,  # DOORS_ALT
  0x3E3: 16,  # BLINKERS_ALT
  0x04A: 32,  # IMU_01_10ms (angle steering lateral acceleration)
}
_REQUIRED_CAM = {
  0x110: 32,  # LKAS_ALT, camera side of the LKA-steering path
  0x362: 32,  # CAM_0x362 lane data, used by the existing LFA suppressor
}
# Messages that must be absent for the selected posture; if one appears, the platform is a
# different Telluride variant and the control wiring is not the validated one.
_FORBIDDEN_ECAN = (0x100, 0x1CF, 0x411, 0x413)
# Optional observed message: the standard CarState reads it only when the fingerprint has it.
# If present it must still be the observed length.
_OPTIONAL_ECAN = {0x1FA: 32}  # FR_CMR_02_100ms speed-limit source

# Feedback signals must be live, not just "last known". The timeout is the same 10 / nominal-rate
# convention the CANParser uses for explicitly declared messages, applied to the rates measured on
# the recorded car: 0x110/0xCB 100 Hz, 0x1A0 50 Hz, 0x1E0 20 Hz, 0x10B 25 Hz.
_FEEDBACK_RATES = {
  0x110: 100.0,
  0x0CB: 100.0,
  0x1A0: 50.0,
  0x1E0: 20.0,
  0x10B: 25.0,
}

# Display-only freshness bound for the post-gate command and 100 Hz relay and MDPS feedback.
_COMMA_STEERING_MAX_AGE_NS = 50_000_000


def _enum_raw(value) -> int:
  # capnp dynamic enums expose .raw, Python IntEnums are already ints
  return int(getattr(value, "raw", value))


def _exact_fw_matches(car_fw) -> bool:
  """Camera and radar must match exactly; EPS is optional but must match when it answered."""
  expected = FW_VERSIONS[CAR.KIA_TELLURIDE_LQ2]
  seen: dict[tuple[int, int, int], set[bytes]] = {}
  eps_present = False
  for fw in car_fw:
    key = (_enum_raw(fw.ecu), int(fw.address), int(fw.subAddress))
    seen.setdefault(key, set()).add(bytes(fw.fwVersion))
    if _enum_raw(fw.ecu) == int(structs.CarParams.Ecu.eps):
      eps_present = True

  for (ecu, address, sub_address), versions in expected.items():
    key = (int(ecu), int(address), 0 if sub_address is None else int(sub_address))
    if int(ecu) == int(structs.CarParams.Ecu.eps) and not eps_present:
      continue  # optional when the car did not answer
    if not (seen.get(key, set()) & {bytes(v) for v in versions}):
      return False
  return True


def _telluride_supported(fingerprint: dict[int, dict[int, int]], car_fw) -> bool:
  """True only for the exact observed LQ2 hybrid/E-CAN/camera message set and firmware."""
  if not car_fw or not _exact_fw_matches(car_fw):
    return False

  cam_bus = CanBus(None, fingerprint).CAM
  ecan_bus = CanBus(None, fingerprint, lka_steering=True).ECAN
  ecan = fingerprint.get(ecan_bus, {})
  cam = fingerprint.get(cam_bus, {})
  return (
    all(ecan.get(addr) == length for addr, length in _REQUIRED_ECAN.items())
    and all(cam.get(addr) == length for addr, length in _REQUIRED_CAM.items())
    and all(addr not in ecan or ecan[addr] == length for addr, length in _OPTIONAL_ECAN.items())
    and not any(addr in ecan for addr in _FORBIDDEN_ECAN)
    and 0x110 not in ecan
  )


class CarState(HyundaiCarState):
  """Hyundai CAN-FD CarState with the LQ2 counter step and the relay-authority gate.

  Stock ACC/HDA state is decoded for diagnostics and tests, but neither gates lateral: the relay
  watchdog (enabled by HyundaiFlagsSP.CANFD_ADRV_RELAY_WATCHDOG) is the authority signal.

  Driver override signal path (signal-level; the LQ2 vehicle-level response is unverified):
  MDPS 0xEA ``MDPS_StrTqSnsrVal`` (bits 80-92, offset 4095) -> ``CarState.steeringTorque`` ->
  ``update_steering_pressed`` at the 175 angle-car threshold -> ``compute_torque_reduction_gain``.
  The panda rx hook stores the same 0xEA torque as ``safety.torque_driver``, but the angle TX
  check (``steer_angle_cmd_checks_vm``) does not consume it. The intended physical authority is
  the MDPS/EPS with openpilot reducing its gain; that response has not been measured on LQ2.
  """

  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    # 0x10B RES+SET (0x03) is the gap button on LQ2 (verified by DISTANCE_SETTING changes).
    # This opt-in keeps every other CAN-FD Hyundai's button mapping unchanged.
    self.map_gap_button = True
    self.telluride_lateral_blocked = True
    self.telluride_lateral_block_reason = "not initialized"
    self.telluride_stock_acc_engaged = True
    self.telluride_hda_active = True
    self.telluride_lfa_icon = 0
    # only a loss after the feedback has been trusted once is a fault; before the first valid frame the
    # car is simply not ready and must not raise a steering alert
    self.telluride_feedback_ever_valid = False
    # Safe default if apply() is reached before the first update(); the normal update overwrites
    # this with the camera's last CAM_0x362 frame.
    self.lfa_block_msg = {f"BYTE{i}": 0 for i in range(3, 32) if i != 7} | {"COUNTER": 0}

  def get_can_parsers_canfd(self, CP):
    parsers = super().get_can_parsers_canfd(CP)
    pt = parsers[Bus.pt]
    # LQ2 delivers GEAR_SHIFTER (0x130) and ACCELERATOR_ALT (0x105) at ~50 Hz with the COUNTER
    # advancing by 2 per frame. This is the Telluride hybrid posture: it is deliberately not the
    # LX3 CANFD_HALF_RATE_COUNTERS flag, which would select the absent 0x100 gas check in the panda.
    for msg in (self.gear_msg_canfd, self.accelerator_msg_canfd):
      pt.set_counter_step(msg, 2)
    return parsers

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    ret, ret_sp = super().update(can_parsers)
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    # The standard CAN-FD decoder maps WHEEL_BUTTONS_ALT bit 82 (byte 10 code 0x04) to CANCEL, which
    # is the LX3 speed-knob behavior. That code has never been observed on this car and its meaning
    # is unverified here, so it must not count as a driver interaction or produce a cancel event.
    if self.CP.flags & HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS:
      for i, button in enumerate(self.cruise_buttons):
        if button == Buttons.CANCEL:
          self.cruise_buttons[i] = Buttons.NONE
      ret.buttonEvents = [structs.CarState.ButtonEvent(pressed=bool(e.pressed), type=e.type)
                          for e in ret.buttonEvents if e.type != ButtonType.cancel]
      ret.blockPcmEnable = not self.recent_button_interaction()

    # Verified feedback/liveness signals. Reading them adds them to the parser, so can_valid below
    # covers them: a stale 0x110/0xCB/0x1E0 blocks lateral instead of being treated as "off".
    hda_icon = int(cp.vl["LFAHDA_CLUSTER"]["HDA_ICON"])
    lfa_icon = int(cp.vl["LFAHDA_CLUSTER"]["LFA_ICON"])
    cp.vl["LFA_ALT"]
    cp_cam.vl["LKAS_ALT"]

    # Diagnostics only, deliberately not gates. LQ2 factory logs show LFA_ICON=2/0xCB active before,
    # during and after the 29.4 s HDA_ICON window, and LFA/0xCB were already steering 14.6 s before
    # the icon lit, so HDA_ICON does not identify who commands the MDPS. The relay watchdog does.
    self.telluride_stock_acc_engaged = bool(ret.cruiseState.enabled)
    self.telluride_hda_active = hda_icon == 1
    self.telluride_lfa_icon = lfa_icon

    now_ns = cp._last_update_nanos
    stale = [hex(addr) for addr, rate in _FEEDBACK_RATES.items()
             if addr != 0x110 and
             (cp.ts_nanos.get(addr, {}).get("COUNTER", 0) == 0 or
              now_ns - cp.ts_nanos[addr]["COUNTER"] > (10.0 / rate) * 1e9)]
    # 0x110 is read from the camera parser; a 0x110 frame on E-CAN is not the camera-side signal.
    cam_now_ns = cp_cam._last_update_nanos
    cam_ts = cp_cam.ts_nanos.get(0x110, {}).get("COUNTER", 0)
    if cam_ts == 0 or cam_now_ns - cam_ts > (10.0 / _FEEDBACK_RATES[0x110]) * 1e9:
      stale.append(hex(0x110) + "@cam")

    if not cp.can_valid:
      reason = "E-CAN feedback invalid"
    elif not cp_cam.can_valid:
      reason = "camera feedback invalid"
    elif stale:
      reason = "stale feedback: " + ", ".join(stale)
    else:
      reason = ""

    self.telluride_lateral_blocked = bool(reason)
    self.telluride_lateral_block_reason = reason or "ok"
    if not self.telluride_lateral_blocked:
      self.telluride_feedback_ever_valid = True
    elif self.telluride_feedback_ever_valid:
      # Feedback that was trusted and then went missing/stale is a fault, not a silent pause: the app
      # soft-disables and a fresh engagement is required. Before the first valid frame this stays a
      # plain NO_ENTRY so startup never raises "Steering Assist Temporarily Unavailable".
      ret.steerFaultTemporary = True
    # Generic MADS pause field: lateral must yield while a verified input is missing. Stock ACC/HDA
    # no longer reach this branch; relay authority is handled by the watchdog fault instead.
    ret_sp.stockLateralActive = self.telluride_lateral_blocked
    ret_sp.commaSteeringConfirmed = self._comma_steering_confirmed(cp, ret)
    return ret, ret_sp

  def _comma_steering_confirmed(self, cp, ret) -> bool:
    """Match a recent post-gate command to live Kia relay and MDPS feedback for display."""
    if self.CP.dashcamOnly or self.CP.carFingerprint != CAR.KIA_TELLURIDE_LQ2:
      return False
    if not self.op_lat_cmd[2] or ret.steeringPressed or ret.steerFaultTemporary or ret.steerFaultPermanent or self.telluride_lateral_blocked:
      return False

    now_ns = cp._last_update_nanos
    # CAN receive and controller output can straddle each other between card cycles.
    if self.op_lat_cmd_ns <= 0 or abs(now_ns - self.op_lat_cmd_ns) > _COMMA_STEERING_MAX_AGE_NS:
      return False
    # Signal timestamps only advance on frames the parser accepted (checksum and counter happy), so these also
    # establish that the corroborating frames themselves are checksum-valid, not just that the bus is alive.
    relay_ts = cp.ts_nanos.get("LFA_ALT", {}).get("ADAS_ActvACILvl2Sta", 0)
    mdps_ts = cp.ts_nanos.get("MDPS", {}).get("MDPS_ADASAciActvSta_Lv2", 0)
    for ts in (relay_ts, mdps_ts):
      if ts <= 0 or not 0 <= now_ns - ts <= _COMMA_STEERING_MAX_AGE_NS:
        return False

    if int(cp.vl["MDPS"]["MDPS_ADASAciActvSta_Lv2"]) != 2:
      return False
    return self.adrv_relay_watchdog.confirmed


class CarController(HyundaiCarController):
  """Normal Hyundai controller with the Telluride stock-longitudinal and authority constraints."""

  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    # A real authority/feedback loss while lateral is being commanded must not re-arm just because
    # the app's lateral permission stayed high: steerFaultTemporary can be suppressed while the driver
    # holds the wheel and stockLateralActive silently resumes when it clears. This latch gates the
    # actual LKAS frame until a fresh driver LFA press arrives after a clean frame with permission
    # already low; a pre-recovery press, a latActive false/true pulse alone, or a press while
    # permission is still high do not clear it.
    self.telluride_reentry_required = False
    self.telluride_reentry_armed = False

  def update(self, CC, CC_SP, CS, now_nanos):
    builder = CC.as_builder()

    # No stock ACC/lane button spoofing. A cancel would have to become either an unverified 0x10B
    # 0x04 or the 0x08 main toggle; neither is wired until validated on the car. This also keeps a
    # brake-initiated ACC cancel entirely on the factory side.
    builder.cruiseControl.cancel = False
    builder.cruiseControl.resume = False

    # The watchdog's fault has to gate the frame we actually put on the bus, not only the app's
    # CC.latActive request. A stale/missing feedback gate already produces the same inactive frame.
    relay_fault = bool(getattr(getattr(CS, "adrv_relay_watchdog", None), "fault", False))
    feedback_blocked = bool(getattr(CS, "telluride_lateral_blocked", True))
    authority_lost = feedback_blocked or relay_fault

    # Only accept an LFA press after a clean frame has already been observed (so a press made during
    # the loss cannot count), and only while the app's lateral permission is actually low (so a press
    # arriving with stale high permission still cannot clear the latch).
    fresh_lfa_press = any(be.type == ButtonType.lkas and be.pressed for be in CS.out.buttonEvents)
    if (self.telluride_reentry_required and self.telluride_reentry_armed and fresh_lfa_press
        and not authority_lost and not CC.latActive):
      self.telluride_reentry_required = False
      self.telluride_reentry_armed = False

    was_commanded = bool(getattr(CS, "op_lat_cmd", (0.0, 0.0, False))[2])
    if authority_lost and (was_commanded or self.telluride_reentry_required):
      self.telluride_reentry_required = True
      self.telluride_reentry_armed = False
    elif self.telluride_reentry_required:
      self.telluride_reentry_armed = True

    if authority_lost or self.telluride_reentry_required:
      # Inactive posture: no angle/gain request and no "openpilot enabled" status.
      builder.latActive = False
      builder.enabled = False

    actuators, sends = super().update(builder.as_reader(), CC_SP, CS, now_nanos)

    # Hard passive boundary: an unsupported LQ2 (dashcamOnly / noOutput) must emit nothing at all,
    # even if a caller builds a CarControl directly. The normal supported path never hits this.
    if self.CP.dashcamOnly or any(c.safetyModel == structs.CarParams.SafetyModel.noOutput for c in self.CP.safetyConfigs):
      return actuators, []

    return actuators, sends


class CarInterface(HyundaiCarInterface):
  """Real Hyundai interface for LQ2, but only for the exact verified configuration."""

  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    if candidate != CANDIDATE:
      raise ValueError(f"{__name__} only supports {CANDIDATE}")

    ret = HyundaiCarInterface._get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs)

    if not _telluride_supported(fingerprint, car_fw):
      # Do not present a different LQ2 as ready: keep the passive/no-output boundary instead of
      # flipping dashcamOnly or leaving an active Hyundai safety config with unsatisfiable checks.
      # This also covers manual/fuzzy fingerprints and missing/wrong-length messages.
      ret.dashcamOnly = True
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
      ret.openpilotLongitudinalControl = False
      ret.alphaLongitudinalAvailable = False
      ret.pcmCruise = True
      carlog.warning("Detected %s: unsupported LQ2 message set (dashcam / noOutput)", candidate)
      return ret

    ecan = fingerprint.get(CanBus(None, fingerprint, lka_steering=True).ECAN, {})
    # Buttons are read from WHEEL_BUTTONS_ALT; body messages from the LX3-generation alt set.
    ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value | HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS.value
    if all(addr in ecan for addr in (0x3E0, 0x3E2, 0x3E3)):
      ret.flags |= HyundaiFlags.CANFD_ALT_BODY_MSGS.value

    # Stock longitudinal only; the LKA-steering angle path also forces these in _get_params_sp.
    ret.openpilotLongitudinalControl = False
    ret.alphaLongitudinalAvailable = False
    ret.pcmCruise = True
    ret.dashcamOnly = False
    # The supported message set is wired, but two vehicle-level facts are still unverified. Log them
    # rather than letting a working interface imply they were measured.
    carlog.warning("Detected %s: LQ2 development control path; angle model is the Palisade LX3 " +
                   "proxy (id 11, not measured/proven); 0x110->0xCB relay verified only for active " +
                   "ACC-off commands; stock-ACC/HDA relay behavior is unverified", candidate)
    return ret

  @staticmethod
  def _get_params_sp(stock_cp, ret: structs.CarParamsSP, candidate, fingerprint, car_fw, alpha_long, is_release_sp, docs) -> structs.CarParamsSP:
    ret = HyundaiCarInterface._get_params_sp(stock_cp, ret, candidate, fingerprint, car_fw, alpha_long, is_release_sp, docs)

    if candidate == CANDIDATE and _telluride_supported(fingerprint, car_fw) and stock_cp.flags & HyundaiFlags.HYBRID:
      # The panda hybrid gas check must accept ACCELERATOR_ALT (0x105, +2). The wheel-button RX set
      # is selected in hyundai_canfd.h only for this flag + alt buttons + wheel buttons; without it
      # the car's own 0x105 stream cannot satisfy controls_allowed.
      ret.safetyParam |= HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX

    if candidate == CANDIDATE and _telluride_supported(fingerprint, car_fw):
      # Watch the 0x110 -> 0xCB relay, but do not enable the LX3 HDA-road gate, stock-LFA button
      # takeover or hidden LFA status. Those rely on LX3 route findings that are not evidenced on
      # LQ2; a faithful relay lets lateral stay active through the HDA icon and a substitution is
      # caught by the watchdog instead.
      ret.flags |= HyundaiFlagsSP.CANFD_ADRV_RELAY_WATCHDOG.value

      # The LQ2 geometry is not measured. On this supported, angle-steering path only, select the
      # existing Palisade LX3 panda model (id 11) as a local candidate proxy. The panda's C table is
      # unchanged and the id still means "Palisade physics", not a validated LQ2 model. Unsupported
      # fingerprints keep the base model-0 encoding; they are noOutput anyway.
      if ret.flags & HyundaiFlagsSP.CANFD_ANGLE_STEERING:
        ret.safetyParam &= ~(ANGLE_MODEL_MASK << ANGLE_MODEL_SHIFT)
        ret.safetyParam |= encode_angle_model_id(HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3)

    return ret
