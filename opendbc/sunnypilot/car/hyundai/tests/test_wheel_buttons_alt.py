import unittest

from opendbc.can import CANPacker
from opendbc.car import CanData, structs
from opendbc.car.hyundai.carstate import ENABLE_BUTTONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons, HyundaiFlags
from opendbc.car import Bus

ButtonType = structs.CarState.ButtonEvent.Type


class TestWheelButtonsAltKnob(unittest.TestCase):
  """2026 Palisade LX3: byte 10 of WHEEL_BUTTONS_ALT (0x10B) carries the standard cruise-button codes, and the speed
  knob pushed in is 0x04, Hyundai's CANCEL / pause-resume. Route 69fb86b6677ce882/00000104."""
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_PALISADE_LX3)
    CP.flags |= (HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT).value
    self.CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.HYUNDAI_PALISADE_LX3))
    self.packer = CANPacker(DBC[CAR.HYUNDAI_PALISADE_LX3][Bus.pt])
    self.bus = CanBus(CP, lka_steering=True).ECAN
    self.counter = 0

  def _press(self, n=4, **values):
    """n frames of WHEEL_BUTTONS_ALT, counter stepping by 2 like the car"""
    out = []
    for _ in range(n):
      self.counter = (self.counter + 2) % 256
      addr, dat, _bus = self.packer.make_can_msg("WHEEL_BUTTONS_ALT", self.bus, dict(values, COUNTER=self.counter))
      out.append(self.CI.update([(0, [CanData(addr, dat, self.bus)])])[0])
    return out

  def test_cancel_is_in_the_enable_set(self):
    self.assertIn(Buttons.CANCEL, ENABLE_BUTTONS)

  def test_knob_press_decodes_as_cancel_and_unblocks_the_pcm_enable(self):
    for ret in self._press(20):
      self.assertTrue(ret.blockPcmEnable)  # no recognized button yet
    rets = self._press(4, CANCEL_BTN=1)
    self.assertFalse(rets[-1].blockPcmEnable)
    self.assertIn(Buttons.CANCEL, self.CI.CS.cruise_buttons)
    # it is reported as a cancel button event, which Hyundai never turns into buttonCancel
    self.assertTrue(any(be.type == ButtonType.cancel for r in rets for be in r.buttonEvents))

  def test_other_codes_unchanged(self):
    for btn, values in ((Buttons.RES_ACCEL, {"RES_ACCEL_BTN": 1}),
                        (Buttons.SET_DECEL, {"SET_DECEL_BTN": 1})):
      self._press(20)                      # clear the deque of any earlier press
      rets = self._press(4, **values)
      self.assertIn(btn, self.CI.CS.cruise_buttons, btn)
      self.assertFalse(rets[-1].blockPcmEnable, btn)

    # the gap code is both bits together and still maps to no button
    self._press(20)
    rets = self._press(4, RES_ACCEL_BTN=1, SET_DECEL_BTN=1)
    self.assertNotIn(Buttons.CANCEL, self.CI.CS.cruise_buttons)
    self.assertTrue(rets[-1].blockPcmEnable)


if __name__ == "__main__":
  unittest.main()
