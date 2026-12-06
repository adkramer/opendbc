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

First milestone (deliberate, and the only mode wired here):
  * Lateral is allowed only while stock ACC is NOT engaged (ACCMode 0/4) and HDA is not active.
    When either is engaged, the normal MADS ``CC.latActive`` request is turned into an inactive
    steering frame and the generic ``CarStateSP.stockLateralActive`` flag is raised.
  * No stock cruise/lane button is ever spoofed: cancel/resume requests are suppressed in the
    Telluride controller. The LQ2 cancel code is unverified, and the 0x08 main button is a toggle
    that can only be used as an ACC-off request after on-car validation.
  * All inputs fail closed. The gate needs a live, valid camera bus (0x110 and 0x362), a live
    E-CAN (including 0xCB feedback and 0x10B buttons) and a decoded SCC/HDA state.

Unsupported configurations are not presented as ready. Any other LQ2 fingerprint/message set
falls back to ``dashcamOnly`` + the panda ``noOutput`` safety model from ``_get_params``.

Still unverified on a vehicle (state this, do not assume):
  * Whether the LQ2 ADAS ECU relays our 0x110 onto 0xCB at all. The passive logs only show that
    the ADAS ECU can drive 0xCB itself while the camera's 0x110 is inactive.
  * The LQ2 angle model. The panda is explicitly given the existing baseline fallback (model 0),
    not a Telluride measurement and not a proven LQ2 limit. A measured wheelbase/steering
    ratio/slip factor and a panda model id are required to replace it.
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
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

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
  """Hyundai CAN-FD CarState with the LQ2 counter step and the first-milestone stock gate.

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
    cp.vl["LFA_ALT"]
    cp_cam.vl["LKAS_ALT"]

    self.telluride_stock_acc_engaged = bool(ret.cruiseState.enabled)
    self.telluride_hda_active = hda_icon == 1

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
    elif self.telluride_stock_acc_engaged:
      reason = "stock ACC engaged"
    elif self.telluride_hda_active:
      reason = "stock HDA active"
    else:
      reason = ""

    self.telluride_lateral_blocked = bool(reason)
    self.telluride_lateral_block_reason = reason or "ok"
    # Generic MADS field: the stock system owns the wheel, so openpilot lateral must yield.
    ret_sp.stockLateralActive = self.telluride_lateral_blocked
    return ret, ret_sp


class CarController(HyundaiCarController):
  """Normal Hyundai controller with two Telluride first-milestone constraints."""

  def update(self, CC, CC_SP, CS, now_nanos):
    builder = CC.as_builder()

    # No stock ACC/lane button spoofing in this milestone. A cancel would have to become either an
    # unverified 0x10B 0x04 or the 0x08 main toggle; neither is wired until validated on the car.
    builder.cruiseControl.cancel = False
    builder.cruiseControl.resume = False

    if getattr(CS, "telluride_lateral_blocked", True):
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
    carlog.warning("Detected %s: LQ2 development control path; angle model is panda baseline fallback " +
                   "(not measured/proven), ADRV 0x110->0xCB relay behavior is unverified on a vehicle", candidate)
    return ret

  @staticmethod
  def _get_params_sp(stock_cp, ret: structs.CarParamsSP, candidate, fingerprint, car_fw, alpha_long, is_release_sp, docs) -> structs.CarParamsSP:
    ret = HyundaiCarInterface._get_params_sp(stock_cp, ret, candidate, fingerprint, car_fw, alpha_long, is_release_sp, docs)

    if candidate == CANDIDATE and _telluride_supported(fingerprint, car_fw) and stock_cp.flags & HyundaiFlags.HYBRID:
      # The panda hybrid gas check must accept ACCELERATOR_ALT (0x105, +2). The wheel-button RX set
      # is selected in hyundai_canfd.h only for this flag + alt buttons + wheel buttons; without it
      # the car's own 0x105 stream cannot satisfy controls_allowed.
      ret.safetyParam |= HyundaiSafetyFlagsSP.CANFD_TELLURIDE_HYBRID_RX

    # Angle model fallback, exact path: the base uses ANGLE_STEERING_MODEL_BY_CAR.get(candidate, 0)
    # (LQ2 is intentionally absent -> 0), and the panda's hyundai_get_angle_model_id() clamps any
    # out-of-range id to HYUNDAI_ANGLE_MODEL_BASELINE (0). That baseline is an existing fallback
    # (KIA_SPORTAGE_HEV_2026 physics), NOT a measured or proven LQ2 model.
    return ret

  def apply(self, c: structs.CarControl, c_sp: structs.CarControlSP, now_nanos: int | None = None):
    if getattr(self.CS, "telluride_lateral_blocked", True) and c.latActive:
      builder = c.as_builder()
      builder.latActive = False
      c = builder.as_reader()
    return super().apply(c, c_sp, now_nanos)
