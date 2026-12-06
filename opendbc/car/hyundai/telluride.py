"""Read-only CarState decoding for the firmware-recognized 2027 Kia Telluride (LQ2).

This is deliberately *not* a control port. The interface keeps the MOCK controller,
dashcamOnly/noOutput params, disabled lateral/longitudinal control and zero CAN sends;
only passively corroborated signals are decoded from the E-CAN equivalent bus (source 1).

Corroborated in parked and moving Telluride recordings:

  * 0x130 GEAR_SHIFTER.GEAR (P/R/N/D, mirrored by 0x045 GEAR.GEAR)
  * 0x0A0 WHEEL_SPEEDS (four wheel speeds, up to 62.4 km/h on the moving route)
  * 0x175 DriverBrakingLowSens, corroborated edge-for-edge by 0x065 BRAKE_PRESSED
  * 0x125 STEERING_SENSORS.STEERING_ANGLE / STEERING_RATE (steering-wheel angle)

Deliberately excluded: door/seat-belt bit polarity (unconfirmed), cruise state and
steering handoff (unverified), steering torque, and ADRV/LFA relay state. 0x105
ACCELERATOR_ALT.ACCELERATOR_PEDAL is exposed only as standard gas telemetry: the named
signal rises with vehicle motion, but driver attribution is not independently proven
and it is never used for control.

Counter/checksum/rate validation uses the standard hyundai_canfd_generated CANParser.
The ~50 Hz gear and accelerator messages advance their counters by 2.
Parsing bus 1 does not run any ECU disable/relay setup, which the MOCK interface also does not perform.
"""

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.recognition_only import CarInterface as RecognitionOnlyCarInterface
from opendbc.car.interfaces import CarStateBase

# The confirmed messages use the CAN-FD DBC even though the platform config stays a
# legacy HyundaiPlatformConfig (no control flags, no safety configuration changes).
_DBC = "hyundai_canfd_generated"
_ECAN = 1  # validated source bus; no relay/harness reconfiguration is performed

# Nominal rates only set the liveness timeout (10 / rate). Counters are checked with the
# standard parser: checksum and counter are enforced by the hyundai_canfd_generated DBC.
_PARSED_MESSAGES = (
  (0x130, 50.0),  # GEAR_SHIFTER, +2 counter
  (0x175, 50.0),  # TCS, brake state
  (0x0A0, 100.0),  # WHEEL_SPEEDS
  (0x125, 100.0),  # STEERING_SENSORS
  (0x105, 50.0),  # ACCELERATOR_ALT, +2 counter, telemetry only
)
_HALF_RATE_COUNTERS = (0x130, 0x105)

_WHEEL_SPEED_SIGNALS = ("WHL_SpdFLVal", "WHL_SpdFRVal", "WHL_SpdRLVal", "WHL_SpdRRVal")
_STANDSTILL_THRESHOLD = 12 * 0.03125  # same convention as opendbc.car.hyundai.carstate


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.shifter_values = CANDefine(_DBC).dv["GEAR_SHIFTER"]["GEAR"]

  @staticmethod
  def get_can_parsers(CP, CP_SP) -> dict:
    pt = CANParser(_DBC, _PARSED_MESSAGES, _ECAN)
    for addr in _HALF_RATE_COUNTERS:
      pt.set_counter_step(addr, 2)
    return {Bus.pt: pt}

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    gear = cp.vl[0x130]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # Wheel-derived speed and standstill. The MOVING_FORWARD/BACKWARD flags in 0x0A0 stay
    # zero even while driving on this car, so standstill uses the actual wheel speeds.
    self.parse_wheel_speeds(ret, *(cp.vl[0x0A0][sig] for sig in _WHEEL_SPEED_SIGNALS))
    ret.standstill = all(cp.vl[0x0A0][sig] <= _STANDSTILL_THRESHOLD for sig in _WHEEL_SPEED_SIGNALS)

    # Brake: the narrow low-sensitivity bit agrees edge-for-edge with 0x065 BRAKE_PRESSED
    # on the moving route. The standard Hyundai DriverBraking bit is coarser; keeping it
    # as corroboration only avoids claiming an exact pedal-press count.
    ret.brakePressed = bool(cp.vl[0x175]["DriverBrakingLowSens"])

    # Steering-wheel angle, not an ADAS request. No steeringPressed/torque/handoff state.
    ret.steeringAngleDeg = cp.vl[0x125]["STEERING_ANGLE"]
    ret.steeringRateDeg = cp.vl[0x125]["STEERING_RATE"]

    # Telemetry only. Driver attribution of 0x105 is unproven; never used for control.
    ret.gasPressed = cp.vl[0x105]["ACCELERATOR_PEDAL"] > 0

    return ret, ret_sp


class CarInterface(RecognitionOnlyCarInterface):
  """Recognition-only Telluride: read-only CarState, MOCK controller, noOutput, no sends."""

  CarState = CarState
