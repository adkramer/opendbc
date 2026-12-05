"""Recognition-only runtime for firmware-identified platforms without a validated control port.

A platform bound here is fingerprintable from ECU firmware, but intentionally uses the MOCK car
state and controller plus the panda `noOutput` safety model. It parses no vehicle CAN messages,
sends no vehicle commands, and cannot enable openpilot longitudinal or lateral control.

This is a deliberate safety boundary: adding control flags or a control interface for such a
platform requires independent validation and safety testing, not just a firmware fingerprint.
"""

from opendbc.car import get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.mock.interface import CarInterface as MockCarInterface


class CarInterface(MockCarInterface):
  """MOCK/noOutput interface for recognized-but-unvalidated platforms."""

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    # Inherit MOCK's dashcam-only params. CarState/CarController are the no-op MOCK implementations,
    # so no CAN parsers are created and apply() never emits a CAN message.
    ret = MockCarInterface._get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs)

    # Explicitly pin the runtime to noOutput: a recognized platform must never fall through to an
    # active Hyundai safety model, even if flags/interface mappings change elsewhere.
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
    ret.brand = "mock"
    ret.dashcamOnly = True
    ret.openpilotLongitudinalControl = False
    ret.alphaLongitudinalAvailable = False

    carlog.warning("Detected %s: recognition only (MOCK / noOutput), no vehicle control", candidate)
    return ret
