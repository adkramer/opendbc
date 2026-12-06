"""Offline verification of the Telluride LQ2 read-only CarState.

Synthetic frames exercise decoding, integrity checks and the no-send safety boundary.
To also replay local logs through CarInterface, set TELLURIDE_PARKED_RLOGS and
TELLURIDE_MOVING_RLOGS to path-separated lists of segment files in playback order.
"""

import os
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR

CANDIDATE = str(CAR.KIA_TELLURIDE_LQ2)
_PACKER = CANPacker("hyundai_canfd_generated")


def _interface():
  CarInterface = interfaces[CANDIDATE]
  CP = CarInterface.get_non_essential_params(CANDIDATE)
  CP_SP = CarInterface.get_params_sp(CP, CANDIDATE, gen_empty_fingerprint(), [], False, False, False)
  return CarInterface, CP, CP_SP, CarInterface(CP, CP_SP)


def _frame(name, counter, bus=1, **values):
  values.setdefault("COUNTER", counter)
  addr, dat, bus = _PACKER.make_can_msg(name, bus, values)
  return CanData(addr, dat, bus)


def _packet(n, gear=1, brake_low=0, wheels=(0.0, 0.0, 0.0, 0.0), steer=0.0, gas=0.0, bus=1):
  """Build a full set of messages, advancing the gear and accelerator counters by two."""
  fl, fr, rl, rr = wheels
  return [
    _frame("GEAR_SHIFTER", n * 2, bus, GEAR=gear),
    _frame("TCS", n, bus, DriverBrakingLowSens=brake_low),
    _frame("WHEEL_SPEEDS", n, bus, WHL_SpdFLVal=fl, WHL_SpdFRVal=fr, WHL_SpdRLVal=rl, WHL_SpdRRVal=rr),
    _frame("STEERING_SENSORS", n, bus, STEERING_ANGLE=steer),
    _frame("ACCELERATOR_ALT", n * 2, bus, ACCELERATOR_PEDAL=gas),
  ]


def _count_changes(seq):
  return sum(a != b for a, b in zip(seq, seq[1:]))


class TestTellurideLQ2State(unittest.TestCase):
  def test_safety_boundary(self):
    CarInterface, CP, CP_SP, CI = _interface()

    self.assertEqual(CI.CS.__class__.__module__, "opendbc.car.hyundai.telluride")
    self.assertEqual(CI.CC.__class__.__module__, "opendbc.car.mock.carcontroller")
    self.assertEqual(set(CI.can_parsers), {Bus.pt})
    self.assertEqual(CI.can_parsers[Bus.pt].bus, 1)

    self.assertEqual(CP.brand, "mock")
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.alphaLongitudinalAvailable)
    self.assertEqual(CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)

    # init() must not run ECU-disable/relay setup or send anything.
    sent = []

    def can_send(msgs):
      sent.extend(msgs)

    CarInterface.init(CP, CP_SP, lambda **kwargs: [], can_send)
    self.assertEqual(sent, [])

    # Even an explicit request for control produces zero CAN frames.
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    self.assertEqual(CI.apply(CC, structs.CarControlSP(), 0)[1], [])

  def test_synthetic_decoding(self):
    _, _, _, CI = _interface()
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    gears, brakes, speeds, standstill, gas = [], [], [], [], []
    angles = []

    for n, gear in enumerate((1, 2, 3, 4)):
      cs, _ = CI.update([(1_000_000_000 + n * 20_000_000,
                          _packet(n, gear=gear, brake_low=n % 2,
                                  wheels=(n * 5.0,) * 4, steer=n * 100.0, gas=n * 10.0))])
      self.assertEqual(CI.apply(CC, structs.CarControlSP(), 0)[1], [])
      gears.append(str(cs.gearShifter))
      brakes.append(cs.brakePressed)
      speeds.append(cs.vEgo)
      standstill.append(cs.standstill)
      gas.append(cs.gasPressed)
      angles.append(cs.steeringAngleDeg)
      self.assertTrue(cs.canValid)

    self.assertEqual(gears, ["park", "reverse", "neutral", "drive"])
    self.assertEqual(brakes, [False, True, False, True])
    self.assertGreater(speeds[-1], 0.5)
    self.assertTrue(standstill[0])
    self.assertFalse(standstill[-1])
    self.assertEqual(angles, [0.0, 100.0, 200.0, 300.0])
    self.assertEqual(gas, [False, True, True, True])

  def test_negative_missing_and_corrupt_can(self):
    # No CAN at all: liveness fails and canValid drops after the standard 5 samples.
    _, _, _, ci_empty = _interface()
    for n in range(6):
      cs, _ = ci_empty.update([(1_000_000_000 + n * 100_000_000, [])])
    self.assertFalse(cs.canValid)
    self.assertTrue(cs.canTimeout)
    self.assertEqual(cs.gearShifter, structs.CarState.GearShifter.unknown)

    # Valid frames on the wrong bus do not count: only source 1 is decoded.
    _, _, _, ci_wrong_bus = _interface()
    for n in range(6):
      cs, _ = ci_wrong_bus.update([(2_000_000_000 + n * 100_000_000, _packet(n, bus=0))])
    self.assertFalse(cs.canValid)
    self.assertEqual(cs.gearShifter, structs.CarState.GearShifter.unknown)

    # A jumped counter on every frame trips the parser's counter check.
    _, _, _, ci_bad_counter = _interface()
    for n in range(8):
      frames = _packet(n)
      bad = _frame("TCS", (n * 17) % 256, DriverBrakingLowSens=1)
      frames = [bad if f.address == 0x175 else f for f in frames]
      cs, _ = ci_bad_counter.update([(3_000_000_000 + n * 20_000_000, frames)])
    self.assertFalse(cs.canValid)

  def _replay(self, env_var):
    raw_paths = os.getenv(env_var)
    if not raw_paths:
      self.skipTest(f"Set {env_var} to replay local route segments")
    try:
      import zstandard  # noqa: F401  (required by opendbc.car.logreader)
      from opendbc.car.logreader import LogReader
      import capnp
    except ImportError as e:
      self.skipTest(f"rlog replay unavailable: {e}")

    _, _, _, CI = _interface()
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True).as_reader()
    out = {k: [] for k in ("gear", "brake", "speed_raw", "standstill", "vego", "steer", "gas", "valid", "sent")}

    for path in raw_paths.split(os.pathsep):
      for event in LogReader(path):
        try:
          if event.which() != "can":
            continue
        except capnp.KjException:
          continue
        can_packets = [(event.logMonoTime, [CanData(f.address, bytes(f.dat), f.src) for f in event.can])]
        cs, _ = CI.update(can_packets)
        out["gear"].append(str(cs.gearShifter))
        out["brake"].append(cs.brakePressed)
        out["speed_raw"].append(cs.vEgoRaw)
        out["standstill"].append(cs.standstill)
        out["vego"].append(cs.vEgo)
        out["steer"].append(cs.steeringAngleDeg)
        out["gas"].append(cs.gasPressed)
        out["valid"].append(cs.canValid)
        out["sent"].append(len(CI.apply(CC, structs.CarControlSP(), 0)[1]))
    return out

  def test_replay_parked_route(self):
    r = self._replay("TELLURIDE_PARKED_RLOGS")
    self.assertEqual(set(r["gear"]), {"park"})
    self.assertGreaterEqual(_count_changes(r["brake"]), 20)  # 11 presses, 22 edges
    self.assertLess(max(r["speed_raw"]), 0.3)
    self.assertGreater(sum(r["standstill"]) / len(r["standstill"]), 0.99)
    self.assertGreater(max(r["steer"]) - min(r["steer"]), 1000.0)
    self.assertGreater(sum(r["valid"]) / len(r["valid"]), 0.95)
    self.assertEqual(sum(r["sent"]), 0)

  def test_replay_moving_route(self):
    r = self._replay("TELLURIDE_MOVING_RLOGS")
    self.assertEqual([g for g in dict.fromkeys(r["gear"])], ["unknown", "park", "reverse", "neutral", "drive"])
    self.assertGreater(max(r["speed_raw"]), 16.0)
    self.assertGreater(max(r["vego"]), 16.0)
    self.assertIn(False, r["standstill"])
    self.assertGreaterEqual(_count_changes(r["brake"]), 30)
    self.assertIn(True, r["gas"])
    self.assertGreater(max(r["steer"]) - min(r["steer"]), 800.0)
    self.assertGreater(sum(r["valid"]) / len(r["valid"]), 0.95)
    self.assertEqual(sum(r["sent"]), 0)


if __name__ == "__main__":
  unittest.main()
