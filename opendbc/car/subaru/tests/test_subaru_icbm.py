import unittest

from opendbc.sunnypilot.car.subaru.icbm import Decision, SubaruICBMReplay


class TestSubaruICBMReplay(unittest.TestCase):
  def setUp(self):
    self.policy = SubaruICBMReplay()

  def assess(self, speed=30, goal=35, proposal="increase", **kwargs):
    return self.policy.assess(proposal=proposal, goal=goal, dash=speed, status=kwargs.pop("status", speed),
                              metric=kwargs.pop("metric", False), reasons=kwargs.pop("reasons", ()), **kwargs)

  def test_boundary_and_sustained(self):
    for metric in (False, True):
      self.policy.reset()
      for current, goal, expected, model in ((32, 40, 35, "tap"), (33, 30, 30, "tap"),
                                              (30, 32, 31, "sustained"), (35, 32, 34, "sustained")):
        direction = "increase" if goal > current else "decrease"
        result = self.assess(current, goal, direction, metric=metric)
        self.assertEqual(result, Decision(direction, model, expected=expected))
        self.assertIsNone(self.policy.awaiting)

  def test_only_reachability_is_model_specific(self):
    self.assertEqual(self.assess(goal=32, reasons=("unreachable_tap",)).model, "sustained")
    for blocker in ("startup", "hold", "inactive", "brake", "gas", "manual", "cancel", "unknown_mode",
                    "stale.Cruise_Status", "invalid_can", "no_progress", "unchanged_goal", "unknown_reason"):
      decision = self.assess(goal=32, reasons=("unreachable_tap", blocker))
      self.assertEqual(decision, Decision("suppress", None, (blocker,)))
      with self.assertRaises(ValueError):
        self.policy.started(decision)

  def test_acknowledgement(self):
    self.policy.started(self.assess(goal=40))
    self.assertEqual(self.assess(goal=40).reasons, ("awaiting_feedback",))
    for dash, status in ((30, 35), (35, 30)):
      self.assertIn("feedback_disagreement", self.assess(dash, 40, status=status).reasons)
    self.assess(35, 40, reasons=("stale.Cruise_Status",))
    self.assertEqual(self.policy.awaiting, 35)
    self.assertEqual(self.assess(35, 40).expected, 40)
    self.assertIsNone(self.policy.awaiting)

  def test_unit_change_and_minimum(self):
    self.policy.started(self.assess())
    self.assertIn("units_changed", self.assess(metric=True).reasons)
    self.assertIsNone(self.policy.awaiting)
    self.assertIn("below_minimum", self.assess(goal=29, proposal="decrease", metric=True).reasons)
    self.policy.reset()
    self.assertIn("below_minimum", self.assess(goal=19, proposal="decrease").reasons)

  def test_invalid_or_inconsistent(self):
    for value in (None, float("nan"), float("inf"), True):
      self.assertEqual(self.assess(goal=value).direction, "suppress")
      self.assertEqual(self.assess(status=value).direction, "suppress")
    for proposal in ("decrease", "unknown", None):
      self.assertEqual(self.assess(proposal=proposal).direction, "suppress")
    self.assertEqual(self.assess(goal=30).direction, "suppress")
    self.assertEqual(self.assess(goal=30, proposal="none").direction, "none")

  def test_held_retarget(self):
    self.assertEqual(self.assess(goal=32, held="increase").direction, "increase")
    self.assertIn("end_sustained", self.assess(goal=35, held="increase").reasons)
    self.assertIn("end_sustained", self.assess(33, 32, "decrease", held="increase").reasons)
