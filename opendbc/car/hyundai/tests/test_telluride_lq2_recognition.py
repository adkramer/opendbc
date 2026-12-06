"""Offline verification of Telluride LQ2 firmware recognition and the dispatch boundary.

Uses an exact firmware-only fixture (including the F100 prefix and trailing spaces), with no
route files or vehicle identifiers required.
"""

import copy
import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.values import CAR
from opendbc.car.hyundai.tests.telluride_common import SUPPORTED_FINGERPRINT, exact_car_fw
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

Ecu = CarParams.Ecu


def _car_fw(ecu, address, fw):
  return CarParams.CarFw(ecu=ecu, fwVersion=fw, brand="hyundai", address=address, subAddress=0)


# One shared fixture: the observed captures returned these exact three firmware responses.
_FW = [
  _car_fw(Ecu.fwdCamera, 0x7c4, b'\xf1\x00LQ2 MFC  AT USA LHD 1.00 1.01 99211-P8000 251118'),
  _car_fw(Ecu.fwdRadar, 0x7d0, b'\xf1\x00LQ__ RDR -----      1.00 1.01 99110-P8000         '),
  _car_fw(Ecu.eps, 0x7d4, b'\xf1\x00LQH MDPS R 1.00 1.02 57700XL000  2631_LQ2aH_RLN102'),
]
_CAMERA, _RADAR, _EPS = _FW


def _params(car_fw, fingerprint=SUPPORTED_FINGERPRINT):
  candidate = str(CAR.KIA_TELLURIDE_LQ2)
  CarInterface = interfaces[candidate]
  CP = CarInterface.get_params(candidate, fingerprint, car_fw, False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, car_fw, False, False, False)
  return CarInterface, CP, CP_SP


class TestTellurideLQ2Recognition(unittest.TestCase):
  def test_exact_fw_match(self):
    exact, matches = match_fw_to_car(_FW, VIN_UNKNOWN, allow_fuzzy=False)
    self.assertTrue(exact)
    self.assertEqual(matches, {str(CAR.KIA_TELLURIDE_LQ2)})

  def test_exact_fw_match_without_eps(self):
    candidate = str(CAR.KIA_TELLURIDE_LQ2)
    exact, matches = match_fw_to_car([_CAMERA, _RADAR], VIN_UNKNOWN, allow_fuzzy=False)
    self.assertTrue(exact)
    self.assertEqual(matches, {candidate})
    for fw in ([_CAMERA], [_RADAR]):
      with self.subTest(fw=fw):
        _, matches = match_fw_to_car(fw, VIN_UNKNOWN, allow_fuzzy=False)
        self.assertNotIn(candidate, matches)

    # EPS is optional but must match when it answered.
    _, matches = match_fw_to_car([_CAMERA, _RADAR, _car_fw(Ecu.eps, 0x7d4, b"\xf1\x00different")],
                                 VIN_UNKNOWN, allow_fuzzy=False)
    self.assertNotIn(candidate, matches)

  def test_normal_interface_for_verified_fw_and_lengths(self):
    CarInterface, CP, CP_SP = _params(exact_car_fw())
    self.assertEqual(CarInterface.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(CarInterface.CarState.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(CarInterface.CarController.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(CP.brand, "hyundai")
    self.assertFalse(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.alphaLongitudinalAvailable)
    self.assertTrue(CP.pcmCruise)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, CarParams.SafetyModel.hyundaiCanfd)

  def test_optional_eps_absent_stays_active(self):
    _, CP, _ = _params(exact_car_fw(include_eps=False))
    self.assertFalse(CP.dashcamOnly)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, CarParams.SafetyModel.hyundaiCanfd)

  def _assert_passive(self, car_fw, fingerprint=SUPPORTED_FINGERPRINT):
    CarInterface, CP, CP_SP = _params(car_fw, fingerprint)
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.alphaLongitudinalAvailable)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, CarParams.SafetyModel.noOutput)
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    _, sent = CI.apply(CC, structs.CarControlSP(), 0)
    self.assertEqual(sent, [])

  def test_unexpected_eps_stays_passive(self):
    self._assert_passive([_CAMERA, _RADAR, _car_fw(Ecu.eps, 0x7d4, b"\xf1\x00different")])

  def test_manual_or_missing_fw_stays_passive(self):
    # Missing entirely (manual selection / get_non_essential_params).
    self._assert_passive([])
    # A manually built camera entry at the wrong address is not the verified response.
    self._assert_passive([_car_fw(Ecu.fwdCamera, 0x700, _CAMERA.fwVersion), _RADAR])
    # A random/fuzzy firmware list cannot activate dispatch.
    self._assert_passive([_car_fw(Ecu.fwdCamera, 0x7c4, b"\xf1\x00random")])

  def test_wrong_can_length_stays_passive(self):
    for addr, wrong_len in ((0x10B, 8), (0x105, 24), (0x110, 24)):
      with self.subTest(addr=hex(addr)):
        fingerprint = copy.deepcopy(SUPPORTED_FINGERPRINT)
        bus = 2 if addr == 0x110 else 1
        fingerprint[bus][addr] = wrong_len
        self._assert_passive(exact_car_fw(), fingerprint)

  def test_empty_fingerprint_stays_passive(self):
    self._assert_passive(exact_car_fw(), gen_empty_fingerprint())


if __name__ == "__main__":
  unittest.main()
