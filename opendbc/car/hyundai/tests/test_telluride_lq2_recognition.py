"""Offline verification of the Telluride LQ2 recognition-only candidate.

Uses an exact firmware-only fixture (including the F100 prefix and trailing spaces), with no
route files or vehicle identifiers required.
"""

import unittest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

Ecu = CarParams.Ecu


def _car_fw(ecu, address, fw):
  return CarParams.CarFw(ecu=ecu, fwVersion=fw, brand="hyundai", address=address, subAddress=0)


# One shared fixture: both observed captures returned the same three firmware responses.
_FW = [
  _car_fw(Ecu.fwdCamera, 0x7c4, b'\xf1\x00LQ2 MFC  AT USA LHD 1.00 1.01 99211-P8000 251118'),
  _car_fw(Ecu.fwdRadar, 0x7d0, b'\xf1\x00LQ__ RDR -----      1.00 1.01 99110-P8000         '),
  _car_fw(Ecu.eps, 0x7d4, b'\xf1\x00LQH MDPS R 1.00 1.02 57700XL000  2631_LQ2aH_RLN102'),
]


class TestTellurideLQ2Recognition(unittest.TestCase):
  def test_exact_fw_match(self):
    exact, matches = match_fw_to_car(_FW, VIN_UNKNOWN, allow_fuzzy=False)
    self.assertTrue(exact)
    self.assertEqual(matches, {str(CAR.KIA_TELLURIDE_LQ2)})

  def test_exact_fw_match_without_eps(self):
    camera, radar, _ = _FW
    candidate = str(CAR.KIA_TELLURIDE_LQ2)
    exact, matches = match_fw_to_car([camera, radar], VIN_UNKNOWN, allow_fuzzy=False)
    self.assertTrue(exact)
    self.assertEqual(matches, {candidate})
    for fw in ([camera], [radar], [camera, radar, _car_fw(Ecu.eps, 0x7d4, b"\xf1\x00different")]):
      with self.subTest(fw=fw):
        _, matches = match_fw_to_car(fw, VIN_UNKNOWN, allow_fuzzy=False)
        self.assertNotIn(candidate, matches)

  def test_recognition_only_runtime(self):
    candidate = str(CAR.KIA_TELLURIDE_LQ2)
    CarInterface = interfaces[candidate]

    # No active Hyundai interface: the MOCK controller is used, with a read-only Telluride
    # CarState that parses bus 1 but never enables control.
    self.assertEqual(CarInterface.CarState.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(CarInterface.CarController.__module__, "opendbc.car.mock.carcontroller")

    CP = CarInterface.get_non_essential_params(candidate)
    CP_SP = CarInterface.get_params_sp(CP, candidate, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(CP.brand, "mock")
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.alphaLongitudinalAvailable)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, CarParams.SafetyModel.noOutput)

    # A recognized platform cannot emit a CAN command even with control enabled in CarControl.
    CI = CarInterface(CP, CP_SP)
    self.assertEqual(set(CI.can_parsers), {Bus.pt})
    self.assertEqual(CI.can_parsers[Bus.pt].bus, 1)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    _, sent = CI.apply(CC, structs.CarControlSP(), 0)
    self.assertEqual(sent, [])


if __name__ == "__main__":
  unittest.main()
