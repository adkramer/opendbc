import numpy as np
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.common.filter_simple import FirstOrderFilter

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs, rate_limit
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance, apply_steer_angle_limits_vm
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR
from opendbc.car.interfaces import CarControllerBase

from opendbc.sunnypilot.car.hyundai.ccnc import CcncCarController
from opendbc.sunnypilot.car.hyundai.escc import EsccCarController
from opendbc.sunnypilot.car.hyundai.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.hyundai.lfa_alt import LFA_ALT_ANGLE_LIMITS, create_lfa_alt
from opendbc.sunnypilot.car.hyundai.longitudinal.controller import LongitudinalController
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController
from opendbc.sunnypilot.car.hyundai.mads import MadsCarController
from opendbc.sunnypilot.car.hyundai.stock_lfa import StockLfaDisabler
from opendbc.sunnypilot.car.hyundai.values import (HyundaiFlagsSP, HyundaiAngleSteeringModel, ANGLE_MODEL_MASK, ANGLE_MODEL_SHIFT,
                                                   ANGLE_STEERING_MODEL_BY_CAR)

VisualAlert = structs.CarControl.HUDControl.VisualAlert
ButtonType = structs.CarState.ButtonEvent.Type
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# On some HKG CAN and CAN FD non-CANFD_ALT_BUTTONS, the cancel button (CF_Clu_CruiseSwState / CRUISE_BUTTONS = 4) is
# a pause/resume toggle, not a dedicated cancel. Firing it mid-brake inadvertently can cause a re-enable attempt
# and triggers the "SCC Conditions Not Met" alert. Delaying the button send lets factory SCC disengage
# naturally on brake press. We send ~100 ms later if it fails to do so, or if we want to cancel for another reason.
CANCEL_BUTTON_DELAY_FRAMES = 10

MAX_ANGLE_RATE = 5
ANGLE_SAFETY_BASELINE_MODEL = "KIA_SPORTAGE_HEV_2026"
# Reverse of the interface's angle model map: panda angle model id -> the platform whose physics the
# panda's table encodes. Unknown/out-of-range ids clamp to model 0 in the panda, hence the fallback.
ANGLE_SAFETY_MODEL_BY_ID = {model_id: car_name for car_name, model_id in ANGLE_STEERING_MODEL_BY_CAR.items()}


def get_angle_safety_cp(angle_model_id: int):
  """CarParams for the physics the panda enforces for this angle model id."""
  from opendbc.car.hyundai.interface import CarInterface
  return CarInterface.get_non_essential_params(ANGLE_SAFETY_MODEL_BY_ID.get(angle_model_id, ANGLE_SAFETY_BASELINE_MODEL))


def get_baseline_safety_cp():
  return get_angle_safety_cp(HyundaiAngleSteeringModel.BASELINE)


def compute_torque_reduction_gain(steering_torque, v_ego, lat_active, last_gain, fast_handoff=False, *, handoff_blend=None):
  if lat_active:
    ceiling = np.interp(v_ego, [0.5, 1.5], [1.0, 0.85])
    shelf = np.interp(v_ego, [2, 11], [0.45, 0.6])
    floor = np.interp(v_ego, [2, 22], [0.1, 0.3])
    bp1 = np.interp(v_ego, [2, 11], [75, 125])
    bp2 = np.interp(v_ego, [2, 11], [125, 150])
    bp3 = np.interp(v_ego, [2, 11], [175, 275])
    bp4 = np.interp(v_ego, [2, 22], [400, 700])
    target = np.interp(abs(steering_torque), [bp1, bp2, bp3, bp4], [ceiling, shelf, shelf, floor])

    if fast_handoff or handoff_blend is not None:
      # LX3: with the stock floor (0.1 at 4.5 mph rising to 0.3 at 49 mph) the EPS still held 18-28 % of its authority
      # against 400-600 unit overrides on route 69fb86b6677ce882/00000017--e353e21886, which still felt stiff. Use the
      # stock table's low-speed floor at every speed; it only differs from stock above 2 m/s (4.5 mph).
      lx3_floor = 0.1
      # HyundaiFlags.CANFD_FAST_OVERRIDE_HANDOFF (2026 Palisade LX3): same ceiling/shelf and the same nudge
      # region (bp1/bp2), but the drop from the shelf starts just above the steerOverride threshold and reaches the
      # floor well before the stock 400-700 units (first tune: bp3 180-200, bp4 240-360). On route 69fb86b6677ce882/00000011--6f004f6f07
      # the driver's overrides peaked at 300-470 units while the stock curve still left the gain at 0.25-0.40,
      # which felt stiff; hands-off torque on that drive stayed below ~190 units (p99), so the shelf is untouched
      # for resting hands. Cost: torque spikes above ~200 (rough road) now cut authority sooner and the recovery
      # ramp (+0.004/frame) is unchanged, so a brief spike costs up to ~0.5 s of reduced assist.
      # Retuned after route 69fb86b6677ce882/0000020f--b70c2d26da (was bp3 180-200, bp4 240-360): that curve reached
      # the floor so early that openpilot held 10 % authority for 75 % of the time above 2 m/s^2 of lateral
      # acceleration, so the driver ended up steering every real curve alone. The drop now starts just above the
      # LX3's 200-unit steerOverride threshold and reaches the floor by 290-420 units, roughly a fifth later, still
      # well short of the stock 400-700. Floor, shelf, ceiling and ramp rates are unchanged.
      # bp3 is capped at the stock breakpoint, which is lower below ~11 mph, so this curve is never stiffer than the
      # one every other angle-steering car uses.
      lx3_bp3 = min(np.interp(v_ego, [2, 11], [205, 225]), bp3)
      lx3_bp4 = np.interp(v_ego, [2, 22], [290, 420])
      lx3_target = np.interp(abs(steering_torque), [bp1, bp2, lx3_bp3, lx3_bp4], [ceiling, shelf, shelf, lx3_floor])
      if fast_handoff:
        target = lx3_target
      else:
        # Softer handoff: move only ``handoff_blend`` of the way from the common curve to the LX3 curve.
        target += handoff_blend * (lx3_target - target)

  else:
    target = 0.0
  gain = rate_limit(target, last_gain, -0.014, 0.004)
  return round(gain / 0.004) * 0.004


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


def parse_tq_rdc_gain(val):
  """
  Returns the float value divided by 100 if val is not None, else returns None.
  """
  if val is not None:
    return float(val) / 100
  return None


def parse_scaled_value(val, scale=10):
  if val is not None:
    return float(val) / scale
  return None


class CarController(CarControllerBase, CcncCarController, EsccCarController, LeadDataCarController, LongitudinalController, MadsCarController,
                    IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    CcncCarController.__init__(self, CP, CP_SP)
    EsccCarController.__init__(self, CP, CP_SP)
    MadsCarController.__init__(self)
    LeadDataCarController.__init__(self, CP)
    LongitudinalController.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    if self.lfa_alt_steering:
      self.params.ANGLE_LIMITS = LFA_ALT_ANGLE_LIMITS
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0
    self.angle_filter = FirstOrderFilter(0.0, 0.2, DT_CTRL)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(CP)
    # The panda checks the angle request against the physics of its selected angle model. Apply the
    # same model here (alongside the Telluride model) before sending: a request outside the panda's
    # bounds is dropped, which the relay watchdog then sees as an authority loss.
    self.angle_safety_vm = None
    angle_model = (CP_SP.safetyParam >> ANGLE_MODEL_SHIFT) & ANGLE_MODEL_MASK
    if CP.carFingerprint == CAR.KIA_TELLURIDE_LQ2:
      self.angle_safety_vm = VehicleModel(get_angle_safety_cp(angle_model))
    self.apply_angle_last = 0

    self.accel_last = 0
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.cancel_counter = 0

    self.stock_lfa = StockLfaDisabler()
    self.stock_lfa_button = False

    self.apply_angle_last = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    EsccCarController.update_escc(self, CS)
    LeadDataCarController.update_lead_data(self, CC_SP)
    MadsCarController.update_mads(self, self.CP, CC, CC_SP, self.frame)
    if self.frame % 5 == 0:
      LongitudinalController.update_longitudinal(self, CC, CS)

    actuators = CC.actuators
    hud_control = CC.hudControl

    # steering torque
    if not self.CP_SP.flags & HyundaiFlagsSP.CANFD_ANGLE_STEERING:
      self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                         self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                         MAX_ANGLE_CONSECUTIVE_FRAMES)
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # angle control
    else:
      v_ego_raw = CS.out.vEgoRaw
      desired_angle = float(np.clip(actuators.steeringAngleDeg, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX, self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))

      self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5, 10, 20], [0.2, 0.1, 0.0])))
      desired_angle = self.angle_filter.update(desired_angle)

      apply_angle = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, v_ego_raw, CS.out.steeringAngleDeg,
                                                CC.latActive, self.params, self.VM, safety_vm=self.angle_safety_vm)

      apply_torque = compute_torque_reduction_gain(CS.out.steeringTorque, v_ego_raw, CC.latActive, self.apply_torque_last,
                                                   fast_handoff=bool(self.CP.flags & HyundaiFlags.CANFD_FAST_OVERRIDE_HANDOFF),
                                                   handoff_blend=self.params.HANDOFF_BLEND)
      apply_steer_req = CC.latActive and apply_torque != 0

      # Failsafe if we detected we'd violate safety
      if apply_angle is None:
        apply_torque = 0
        apply_angle = CS.out.steeringAngleDeg
        apply_steer_req = False

      # After we've used the last angle wherever we needed it, we now update it.
      self.apply_angle_last = apply_angle

      if not CC.latActive:
        self.apply_angle_last = float(np.clip(CS.out.steeringAngleDeg, -self.params.ANGLE_LIMITS.STEER_ANGLE_MAX, self.params.ANGLE_LIMITS.STEER_ANGLE_MAX))
        self.angle_filter.x = self.apply_angle_last

    if not CC.latActive:
      apply_torque = 0

    self.apply_torque_last = apply_torque
    # for the ADRV relay watchdog in carstate_ext (angle-steering cars): what we are about to put on the bus, and when.
    # This is the post-gate command: an authority/reentry gate above has already forced latActive false.
    CS.op_lat_cmd = (self.apply_angle_last, self.apply_torque_last, bool(apply_steer_req))
    CS.op_lat_cmd_ns = now_nanos

    # 2026 Palisade LX3: the car's own lane centering switches itself on when the ADRV arms HDA and then stays on for
    # the rest of the drive, because the only input that toggles it is the camera's LKAS_ALT.LFA_BUTTON, which panda
    # blocks. Spoof that button while it is on and openpilot wants the wheel. MADS enabled (not latActive) is the
    # intent signal on purpose: it survives the relay watchdog's fault, which is exactly when we need to press. See
    # stock_lfa.py for the rules and the evidence.
    self.stock_lfa_button = False
    if self.CP_SP.flags & HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER:
      lfa_pressed = any(be.type == ButtonType.lkas and be.pressed for be in CS.out.buttonEvents)
      self.stock_lfa_button = self.stock_lfa.update(CS.stock_lfa_icon, CS.stock_hda_window, CC_SP.mads.enabled,
                                                   lfa_pressed)
      driver = self.stock_lfa.driver_request
      CS.stock_lfa_take_back = self.stock_lfa.take_back
      # a driver take-back and an auto-suppress request get different alerts; the driver's own press wins
      CS.stock_lfa_requested = self.stock_lfa.requested and driver
      CS.stock_lfa_failed = self.stock_lfa.failed and driver
      CS.stock_lfa_auto_requested = self.stock_lfa.requested and not driver
      CS.stock_lfa_auto_failed = self.stock_lfa.failed and self.stock_lfa.auto_request and not driver

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not ((self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) or self.ESCC.enabled) and \
            self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC))
      can_sends.extend(CcncCarController.update_ccnc(self, CS, CC))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, self.CAN))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = self.tuning.actual_accel

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning,
                                              self.lkas_icon))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      self.lead_data, hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP,
                                                      CS.main_cruise_enabled, self.tuning, self.ESCC))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled, self.lfa_icon))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP, self.ESCC))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and not self.ESCC.enabled:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl

    # steering control
    if self.lfa_alt_steering:
      can_sends.append(create_lfa_alt(self.packer, self.CAN, apply_steer_req, self.apply_angle_last, apply_torque))
    else:
      lx3 = bool(self.CP_SP.flags & HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER)
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CP_SP, self.CAN, CC.enabled, apply_steer_req, apply_torque,
                                                             self.apply_angle_last, self.lkas_icon, hide_lfa_status=lx3,
                                                             lfa_off_when_inactive=lx3, lfa_button=self.stock_lfa_button))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))

    # LFA and HDA icons
    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long) and not self.ccnc_lfa_steering:
      can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled, self.lfa_icon))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    if self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not self.ccnc_lfa_steering:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                         set_speed_in_units, hud_control, self.lead_data, CS.main_cruise_enabled, self.tuning))
        self.accel_last = accel
    else:
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS:
            # LX3: the SCC_CONTROL cancel frame is not in this configuration's panda TX list (it was blocked on every
            # cancel), and the car has no cancel button code: the cruise button (0x08) turns ACC main off while
            # engaged. Send it after the usual delay so a brake cancel that is already in progress never triggers it.
            # Never while the ADRV relay watchdog is faulted: that fault means the stock system holds the steering,
            # and turning ACC off does not give it back. On route 69fb86b6677ce882/0000005e--ef39be0c84 this fired
            # twice (1025.9 s and 1164.6 s) and switched the driver's own ACC off 0.2 s after they pressed cruise,
            # while the stock lane centering kept steering regardless.
            if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES and not CS.adrv_relay_watchdog.fault:
              for i in range(1, 7):
                can_sends.append(hyundaicanfd.create_wheel_buttons_alt(self.packer, self.CAN, int(CS.buttons_counter) + 2 * i, Buttons.CANCEL))
              self.last_button_frame = self.frame
          elif self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and not lka_steering:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          elif not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_WHEEL_BUTTONS:
            # LX3: spoof a ~0.24 s RES press on WHEEL_BUTTONS_ALT (6 frames at the message's 25 Hz), continuing the
            # car's +2 counter sequence. The panda only passes byte 10 == 0x01 while controls are allowed.
            for i in range(1, 7):
              can_sends.append(hyundaicanfd.create_wheel_buttons_alt(self.packer, self.CAN, int(CS.buttons_counter) + 2 * i, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame
          elif self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends
