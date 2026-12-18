"""Offline Outback ICBM policy. Consumes replay observations and returns annotations only."""
from dataclasses import dataclass
from typing import Literal

Direction = Literal["increase", "decrease", "none", "suppress"]
Model = Literal["tap", "sustained"]


@dataclass(frozen=True)
class Decision:
  direction: Direction
  model: Model | None
  reasons: tuple[str, ...] = ()
  expected: int | None = None


class SubaruICBMReplay:
  """One instance per replay. The observer supplies freshness, engagement and intervention checks."""

  def __init__(self) -> None:
    self.awaiting: int | None = None
    self._metric: bool | None = None

  def reset(self) -> None:
    self.awaiting = None
    self._metric = None

  def started(self, decision: Decision) -> None:
    """Record an accepted synthetic press, never a proposal by itself."""
    if decision.direction not in ("increase", "decrease") or decision.expected is None:
      raise ValueError("Expected a modeled adjustment")
    self.awaiting = decision.expected

  def assess(self, *, proposal: str | None, goal: int | None, dash: int | None, status: int | None,
             metric: bool, reasons: tuple[str, ...], held: str | None = None) -> Decision:
    """All targets are rounded display units. Never substitute simulated ground truth for feedback."""
    if self._metric is not None and self._metric != metric:
      self.reset()
      reasons = (*reasons, "units_changed")
    self._metric = metric
    floor = 30 if metric else 20
    if goal is None or dash is None or status is None or not all(type(v) is int for v in (goal, dash, status)):
      return Decision("suppress", None, (*reasons, "invalid_target"))
    if min(goal, dash, status) < floor:
      return Decision("suppress", None, (*reasons, "below_minimum"))
    if dash != status and "feedback_disagreement" not in reasons:
      reasons = (*reasons, "feedback_disagreement")

    # Only tap reachability can be superseded by the separate sustained-input hypothesis.
    model: Model = "sustained" if goal % 5 else "tap"
    blockers = tuple(r for r in reasons if not (model == "sustained" and r == "unreachable_tap"))
    if blockers:
      return Decision("suppress", None, blockers)
    if self.awaiting == dash:
      self.awaiting = None
    if self.awaiting is not None and held is None:
      return Decision("suppress", None, ("awaiting_feedback",))
    if held is not None and (model != "sustained" or proposal != held):
      return Decision("suppress", None, ("end_sustained",))
    if proposal == "none":
      return Decision("none", None)
    if proposal not in ("increase", "decrease") or goal == dash or (proposal == "increase") != (goal > dash):
      return Decision("suppress", None, ("inconsistent_proposal",))

    if model == "sustained":
      expected = dash + (1 if goal > dash else -1)
    else:
      expected = (dash // 5 + 1) * 5 if goal > dash else ((dash - 1) // 5) * 5
    return Decision(proposal, model, expected=expected)
