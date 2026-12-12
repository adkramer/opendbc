"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class HyundaiSafetyFlagsSP:
  DEFAULT = 0
  ESCC = 1
  LONG_MAIN_CRUISE_TOGGLEABLE = 2
  HAS_LDA_BUTTON = 4
  NON_SCC = 8
  CCNC = 16
  CANFD_TELLURIDE_HYBRID_RX = 32  # ACCELERATOR_ALT (0x105) counter advances by 2 per frame (2027 Telluride hybrid)
  CANFD_LFA_ALT_STEER = 64
  CANFD_ANGLE_STEERING = 128
  CANFD_HALF_RATE_COUNTERS = 256  # ACCELERATOR_BRAKE_ALT (0x100) counter advances by 2 per frame (2026 Palisade LX3)
  CANFD_ALT_WHEEL_BUTTONS = 512  # buttons (LFA/RES/SET/main) come from WHEEL_BUTTONS_ALT (0x10B), not 0x1AA (2026 Palisade LX3)


# Angle steering vehicle model IDs — encoded in safety_param_sp bits [11:14]. Bit 15 stays unused: CarParamsSP.safetyParam is Int16.
# Must stay in sync with the C enum in hyundai_canfd_angle_models.h.
ANGLE_MODEL_SHIFT = 11
ANGLE_MODEL_MASK = 0xF


class HyundaiAngleSteeringModel:
  BASELINE = 0                    # fallback: uses KIA_SPORTAGE_HEV_2026; not a validation for other platforms
  KIA_SPORTAGE_HEV_2026 = 1      # baseline vehicle
  HYUNDAI_IONIQ_5_PE = 2
  KIA_EV6_2025 = 3
  KIA_EV9 = 4
  GENESIS_GV80_2025 = 5
  HYUNDAI_SANTA_FE_HEV_5TH = 6
  HYUNDAI_IONIQ_9 = 7
  KIA_SORENTO_HEV_4TH_LFA2 = 8
  GENESIS_GV70_E_2ND_GEN = 9
  HYUNDAI_AZERA_HEV_7TH = 10
  HYUNDAI_PALISADE_LX3 = 11


# Mapping from CAR platform name → angle steering model ID.
# Platforms not in this map will use BASELINE (0) on the panda.
ANGLE_STEERING_MODEL_BY_CAR: dict[str, int] = {
  "KIA_SPORTAGE_2026":                  HyundaiAngleSteeringModel.KIA_SPORTAGE_HEV_2026,
  "KIA_SPORTAGE_HEV_2026":              HyundaiAngleSteeringModel.KIA_SPORTAGE_HEV_2026,
  "HYUNDAI_IONIQ_5_PE":                 HyundaiAngleSteeringModel.HYUNDAI_IONIQ_5_PE,
  "KIA_EV6_2025":                       HyundaiAngleSteeringModel.KIA_EV6_2025,
  "KIA_EV9":                            HyundaiAngleSteeringModel.KIA_EV9,
  "GENESIS_GV80_2025":                  HyundaiAngleSteeringModel.GENESIS_GV80_2025,
  "HYUNDAI_SANTA_FE_HEV_5TH_GEN":      HyundaiAngleSteeringModel.HYUNDAI_SANTA_FE_HEV_5TH,
  "HYUNDAI_IONIQ_9":                    HyundaiAngleSteeringModel.HYUNDAI_IONIQ_9,
  "KIA_SORENTO_HEV_4TH_GEN_LFA2":      HyundaiAngleSteeringModel.KIA_SORENTO_HEV_4TH_LFA2,
  "GENESIS_GV70_ELECTRIFIED_2ND_GEN":   HyundaiAngleSteeringModel.GENESIS_GV70_E_2ND_GEN,
  "HYUNDAI_AZERA_HEV_7TH_GEN":         HyundaiAngleSteeringModel.HYUNDAI_AZERA_HEV_7TH,
  "HYUNDAI_PALISADE_LX3":               HyundaiAngleSteeringModel.HYUNDAI_PALISADE_LX3,
  # 2027 Kia Telluride (LQ2) is deliberately NOT listed: there is no measured LQ2 wheelbase,
  # steer ratio or slip factor, so it takes the generic .get(candidate, 0) BASELINE fallback
  # (same as KIA_SPORTAGE_HEV_2026) in the interface and the panda's unknown-id clamp. Do not add
  # an entry here until an LQ2 model id and measurement exist; the fallback is not a validation.
}


def encode_angle_model_id(model_id: int) -> int:
  """Encode an angle steering model ID into the safety_param_sp bit field."""
  return (model_id & ANGLE_MODEL_MASK) << ANGLE_MODEL_SHIFT


class HyundaiFlagsSP(IntFlag):
  """
    Flags for Hyundai specific quirks within sunnypilot.
  """
  ENHANCED_SCC = 1
  HAS_LFA_BUTTON = 2  # Deprecated in favor of HyundaiFlags.HAS_LDA_BUTTON
  LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE = 2 ** 2
  ENABLE_RADAR_TRACKS_DEPRECATED = 2 ** 3
  LONG_TUNING_DYNAMIC = 2 ** 4
  LONG_TUNING_PREDICTIVE = 2 ** 5
  NON_SCC = 2 ** 6
  NON_SCC_RADAR_FCA = 2 ** 7  # most with FCA come from the camera
  NON_SCC_NO_FCA = 2 ** 8  # not all have FCA
  SPEED_LIMIT_AVAILABLE = 2 ** 9  # platforms with speed limit data available
  HAS_LKAS12 = 2 ** 10
  CCNC = 2 ** 11
  CANFD_LFA_ALT_STEER = 2 ** 13  # angle steering straight to the MDPS on LFA_ALT, no ADAS ECU in between
  CANFD_ANGLE_STEERING = 2 ** 14
  # The ADAS ECU (ADRV) relays our LKAS_ALT (A-CAN 0x110) to the MDPS as LFA_ALT (E-CAN 0xCB) and, once stock ACC is
  # engaged, arms HDA and substitutes its own lateral request on 0xCB. openpilot lateral must yield while stock ACC is
  # engaged and watch the relay. Seen on the 2026 Palisade (LX3), route 69fb86b6677ce882/00000018--30cfc70d81.
  CANFD_ADRV_LATERAL_TAKEOVER = 2 ** 12
  # Monitor the same 0x110 -> 0xCB relay without the LX3 HDA-road gate, stock-LFA button takeover or hidden LFA status.
  # Used by the 2027 Telluride (LQ2), where the car's own LFA_ICON/0xCB can be active before, during and after the HDA
  # icon, so the icon alone is not evidence that stock steering owns the wheel. When the relay stops matching our
  # command, that is the authority loss and lateral must yield.
  CANFD_ADRV_RELAY_WATCHDOG = 2 ** 15
