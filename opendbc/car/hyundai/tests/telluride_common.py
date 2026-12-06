"""Shared Telluride LQ2 test inputs.

The fingerprint is the verified message set from read-only vehicle traffic: CAN-FD LKA
steering (camera 0x110), ADAS LFA_ALT 0xCB, wheel buttons 0x10B, hybrid ACCELERATOR_ALT
0x105, the LX3-generation alt body messages and SCC/HDA, with the observed payload lengths.
The firmware list is the exact camera/radar/EPS byte strings from FW_VERSIONS; camera and
radar are required and EPS is optional but must match when it answered. This is not a
fingerprint used for recognition (that stays firmware-only); it selects the normal control
interface in tests.
"""

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams

CANDIDATE = str(CAR.KIA_TELLURIDE_LQ2)

SUPPORTED_FINGERPRINT = {
  0: {0x100: 24, 0x110: 32, 0x362: 32},
  1: {
    0x04A: 32, 0x0A0: 24, 0x0CB: 24, 0x0EA: 24, 0x0FA: 32, 0x105: 32, 0x10B: 16,
    0x125: 16, 0x130: 16, 0x161: 32, 0x162: 32, 0x175: 24, 0x1A0: 32, 0x1AA: 16,
    0x1E0: 16, 0x1FA: 32, 0x3E0: 24, 0x3E2: 16, 0x3E3: 16,
  },
  2: {0x110: 32, 0x362: 32},
}


def exact_car_fw(include_eps: bool = True) -> list[CarParams.CarFw]:
  out = []
  for (ecu, address, sub_address), versions in FW_VERSIONS[CAR.KIA_TELLURIDE_LQ2].items():
    if not include_eps and ecu == CarParams.Ecu.eps:
      continue
    for version in versions:
      out.append(CarParams.CarFw(ecu=ecu, address=address, subAddress=sub_address or 0,
                                 fwVersion=version, brand="hyundai"))
  return out


def supported_interface():
  CarInterface = interfaces[CANDIDATE]
  car_fw = exact_car_fw()
  CP = CarInterface.get_params(CANDIDATE, SUPPORTED_FINGERPRINT, car_fw, False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CANDIDATE, SUPPORTED_FINGERPRINT, car_fw, False, False, False)
  return CarInterface, CP, CP_SP
