"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.hyundai.values import HyundaiFlags, CAR
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.car.hyundai.adrv_relay import AdrvRelayWatchdog

MDPS_ACI_FAULT_DEBOUNCE_FRAMES = 10  # 0.1 s at 100 Hz; the auto start-stop blips last one frame


class CarStateExt:
  cruise_btns_msg_canfd: str

  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.aBasis = 0.0
    self.msg_161 = {}
    self.msg_162 = {}
    self.mdps = {}
    self.cruise_buttons_msg = {}
    self.lfa_alt = {}

    # last lateral command the CarController sent: (angle deg, torque-reduction gain, active). Written by the
    # controller each frame so the ADRV relay watchdog below can compare it with what the MDPS actually received.
    self.op_lat_cmd = (0.0, 0.0, False)
    self.op_lat_cmd_ns = 0  # when that command was produced, so telemetry can require it to be recent
    self.adrv_relay_watchdog = AdrvRelayWatchdog()
    self.mdps_aci_fault_frames = 0

    # read by the CarController: LFA_ICON is the car's own lane centering state (0 = off) and stock_hda_window is the
    # raw "ADAS ECU shows HDA on this road with ACC engaged" window
    self.stock_lfa_icon = 0
    self.stock_hda_window = False
    # written by the CarController from StockLfaDisabler: the request worked and the gate can release, plus the four
    # UI states (a driver take-back or an auto-suppress request, each either in flight or out of attempts)
    self.stock_lfa_take_back = False
    self.stock_lfa_requested = False
    self.stock_lfa_failed = False
    self.stock_lfa_auto_requested = False
    self.stock_lfa_auto_failed = False

  def update_speed_limit(self, cp, cp_cam) -> float:
    speed_limit = 0

    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        bus = cp if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else cp_cam
        speed_limit = bus.vl["FR_CMR_02_100ms"]["ISLW_SpdCluMainDis"]
    else:
      nav, cam = 0, 0
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        nav = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      if self.CP_SP.flags & HyundaiFlagsSP.HAS_LKAS12:
        cam = cp_cam.vl["LKAS12"]["CF_Lkas_TsrSpeed_Display_Clu"]

      speed_limit = cam if cam not in (0, 255) else nav

    if speed_limit in (0, 255):
      speed_limit = 0

    return speed_limit

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser], speed_conv: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS13"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      cruise_msg = "LABEL11" if self.CP.flags & HyundaiFlags.EV else \
                   "E_CRUISE_CONTROL" if self.CP.flags & HyundaiFlags.HYBRID else \
                   "EMS16"
      cruise_available_sig = "CC_React" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_M"
      cruise_enabled_sig = "CC_ACT" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_S"
      cruise_speed_msg = "E_EMS11" if self.CP.flags & HyundaiFlags.EV else \
                         "ELECT_GEAR" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "EMS_H12" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "LVR12"
      cruise_speed_sig = "Cruise_Limit_Target" if self.CP.flags & HyundaiFlags.EV else \
                         "SLC_SET_SPEED" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "SLD_VS" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "CF_Lvr_CruiseSet"
      ret.cruiseState.available = cp.vl[cruise_msg][cruise_available_sig] != 0
      ret.cruiseState.enabled = cp.vl[cruise_msg][cruise_enabled_sig] != 0
      ret.cruiseState.speed = cp.vl[cruise_speed_msg][cruise_speed_sig] * speed_conv
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False

      if not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_NO_FCA:
        cp_cruise = cp if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_RADAR_FCA else cp_cam

        aeb_src = "FCA11"
        aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
        aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src]["FCA_CmdAct"] != 0
        ret.stockFcw = aeb_warning and not aeb_braking
        ret.stockAeb = aeb_warning and aeb_braking

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_conv

  def update_canfd_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser],
                       speed_factor: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.CCNC and not self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.msg_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.msg_162 = copy.copy(cp_cam.vl["CCNC_0x162"])
      self.mdps = copy.copy(cp.vl["MDPS"])
      self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
      # reading a message adds it to the parser, and one the car doesn't send is never valid
      if not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        self.cruise_buttons_msg = copy.copy(cp.vl["CRUISE_BUTTONS"])
      if self.CP_SP.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER:
        self.lfa_alt = copy.copy(cp_cam.vl["LFA_ALT"])

    if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_factor

    takeover = bool(self.CP_SP.flags & HyundaiFlagsSP.CANFD_ADRV_LATERAL_TAKEOVER)
    relay_watchdog = takeover or bool(self.CP_SP.flags & HyundaiFlagsSP.CANFD_ADRV_RELAY_WATCHDOG)

    if takeover:
      # 1. LX3 HDA-road gate. There is no longer a blanket "stock ACC is engaged" gate: openpilot steers through stock
      #    cruise on this car, and only yields inside an HDA window, which it then takes back (see stock_lfa.py).
      #    ret_sp.stockLateralActive is therefore never set here. the ADRV lights HDA_ICON in LFAHDA_CLUSTER (0x1E0, E-CAN, 20 Hz) within ~0.1 s of ACC
      #    engaging whenever its navigation says the road qualifies for HDA, and it then takes the steering itself as
      #    soon as speed passes ~11 mph (route 69fb86b6677ce882/00000050: icon at +0.11 s, takeover at +14.8 s /
      #    11.3 mph; route /00000018: icon at +0.1 s, takeover at +0.2-1.0 s at 15-30 mph). On roads where the icon
      #    stays dark (routes /00000035, /00000037) it never takes over. Yield lateral while the icon is lit with ACC
      #    engaged so the handoff is clean instead of a watchdog trip.
      hda_window = ret.cruiseState.enabled and cp.vl["LFAHDA_CLUSTER"]["HDA_ICON"] == 1
      self.stock_hda_window = hda_window
      self.stock_lfa_icon = int(cp.vl["LFAHDA_CLUSTER"]["LFA_ICON"])
      # an LFA press while we are yielding is the driver asking for the wheel back (see stock_lfa.py). Once the stock
      # system has let go, stop pausing lateral even though the ADAS ECU still shows HDA on this road, otherwise nobody
      # would be steering.
      hda_road = hda_window and not self.stock_lfa_take_back
      ret_sp.hdaRoadActive = hda_road
      ret_sp.stockLfaOffRequested = self.stock_lfa_requested
      ret_sp.stockLfaOffFailed = self.stock_lfa_failed
      ret_sp.stockLfaAutoSuppressing = self.stock_lfa_auto_requested
      ret_sp.stockLfaAutoSuppressFailed = self.stock_lfa_auto_failed

    if relay_watchdog:
      # 2. Relay watchdog: LFA_ALT (0xCB) on E-CAN is what the MDPS steers to. Normally it is a byte-faithful relay of
      #    our last LKAS_ALT. If it stops matching while we are commanding, we have lost authority: raise the
      #    steer-unavailable fault so lateral drops with an alert. See adrv_relay.py for the thresholds and evidence.
      #    The LX3 takeover gate above is deliberately not implied by CANFD_ADRV_RELAY_WATCHDOG: a car that only needs
      #    the authority monitor must not inherit the HDA-road pause or the stock-LFA button takeover.
      relay = cp.vl["LFA_ALT"]
      cmd_angle, cmd_gain, cmd_active = self.op_lat_cmd
      relay_fault = self.adrv_relay_watchdog.update(cmd_angle, cmd_gain, cmd_active,
                                                    relay["ADAS_StrAnglReqVal"], relay["ADAS_ACIAnglTqRedcGainVal"],
                                                    relay["ADAS_ActvACILvl2Sta"] == 2, ret.steeringPressed)
      ret.steerFaultTemporary = ret.steerFaultTemporary or relay_fault

    if takeover:
      # 3. MDPS_ADAS_AciFltSig_Lv2 blips for a single frame during engine auto start-stop restarts at standstill: on
      #    route 69fb86b6677ce882/00000035--a701ae3a3f both blips (490.43 and 589.84 s, 0 mph, ACC stop-and-go) sit
      #    0.3 s before the same set of ECU status bits that flip at every engine restart, and each produced an
      #    audible "Steering Assist Temporarily Unavailable". No documented engine-state signal exists in the CAN-FD
      #    DBC to gate on, so require the flag to persist for 0.1 s instead; the genuine 1.9 s fault at MDPS power-up
      #    still comes through. MDPS_LkaFailSta is not debounced.
      aci_fault = cp.vl["MDPS"]["MDPS_ADAS_AciFltSig_Lv2"] != 0
      self.mdps_aci_fault_frames = self.mdps_aci_fault_frames + 1 if aci_fault else 0
      lka_fail = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0
      ret.steerFaultTemporary = lka_fail or (self.mdps_aci_fault_frames >= MDPS_ACI_FAULT_DEBOUNCE_FRAMES) or ret.steerFaultTemporary
