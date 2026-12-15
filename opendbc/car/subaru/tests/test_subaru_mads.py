import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.subaru.values import SubaruFlags
from opendbc.sunnypilot.car.subaru.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type


class TestSubaruMads(unittest.TestCase):
  def setUp(self):
    self.state = MadsCarState(structs.CarParams(), structs.CarParamsSP())

  def update(self, dash_state):
    ret = structs.CarState()
    cam = SimpleNamespace(vl={"ES_LKAS_State": {"LKAS_Dash_State": dash_state}})
    self.state.update_mads(ret, {Bus.cam: cam})
    return [(event.type, event.pressed) for event in ret.buttonEvents]

  def test_repeated_taps(self):
    press, release = [(ButtonType.lkas, True)], [(ButtonType.lkas, False)]
    for states in ((0, 1, 1, 2, 1, 0, 1, 0), (0, 1, 2, 1, 2, 0, 1, 0)):
      self.assertEqual([self.update(s) for s in states], [[], press, [], [], [], release, press, release])

  def test_reserved_state_releases_without_rearming(self):
    self.assertEqual(self.update(1), [(ButtonType.lkas, True)])
    self.assertEqual(self.update(3), [(ButtonType.lkas, False)])
    self.assertEqual(self.update(1), [])
    self.assertEqual(self.update(0), [])

  def test_active_and_reserved_states_are_not_taps(self):
    for state in (0, 2, 0, 3, 1, 3, 2, 1, 0):
      self.assertEqual(self.update(state), [])

  def test_preglobal_has_no_lkas_dash_state(self):
    self.state.CP.flags = SubaruFlags.PREGLOBAL.value
    ret = structs.CarState()
    self.state.update_mads(ret, {})
    self.assertEqual(len(ret.buttonEvents), 0)
