"""Offline Outback ICBM policy and the direct swipe CAN sender."""
import math
from dataclasses import dataclass
from typing import Literal

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CAR, CanBus, SubaruFlags
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase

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


SWIPE_RELEASE_NS = 50_000_000  # Match the observed 50 ms factory ES_Distance period
SWIPE_PULSE_NS = 150_000_000
SWIPE_COOLDOWN_NS = 800_000_000  # Match Panda's assertion spacing limit
SWIPE_FEEDBACK_FRESH_NS = 150_000_000  # Match Panda's swipe input freshness window


class OutbackSwipeInterface(IntelligentCruiseButtonManagementInterfaceBase):
  """Send one asserted factory button edge and one explicit neutral release."""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.direction = 0
    self.frames_left = 0
    self.expires_ns = 0
    self.release_ns = 0
    self.counter = 0
    self.factory_counter = 0
    self.factory_ts_nanos = 0
    self.factory_counter_newer = False
    self.last_assertion_ns: int | None = None

  def _factory_counter(self, CS) -> int:
    return int(CS.es_distance_msg["COUNTER"]) % 0x10

  def _track_factory_counter(self, CS) -> None:
    factory_counter = self._factory_counter(CS)
    factory_ts_nanos = getattr(CS.out, "esDistanceTsNanos", 0)
    if factory_ts_nanos != self.factory_ts_nanos or factory_counter != self.factory_counter:
      self.factory_counter = factory_counter
      self.factory_ts_nanos = factory_ts_nanos
      self.factory_counter_newer = True

  def _feedback_fresh(self, CS, now_nanos: int | None = None) -> bool:
    # Freshness is relative to the CAN event clock, not the host monotonic clock.
    state = CS.out
    if not (state.canValid and not state.canTimeout):
      return False
    reference_ns = getattr(state, "canTimeNs", 0)
    if reference_ns <= 0:
      return False
    timestamps = (getattr(state, "esDistanceTsNanos", 0), getattr(state, "cruiseControlTsNanos", 0))
    return all(ts > 0 and 0 <= reference_ns - ts <= SWIPE_FEEDBACK_FRESH_NS for ts in timestamps)

  def _pending_release_counter(self) -> int:
    if self.factory_counter_newer:
      return (self.factory_counter + 1) % 0x10
    return (self.counter + 1) % 0x10

  def _cooldown_active(self, now_nanos: int) -> bool:
    return self.last_assertion_ns is not None and now_nanos - self.last_assertion_ns < SWIPE_COOLDOWN_NS

  def _log_cooldown(self, now_nanos: int) -> None:
    elapsed_ns = 0 if self.last_assertion_ns is None else now_nanos - self.last_assertion_ns
    remaining_ns = max(0, SWIPE_COOLDOWN_NS - elapsed_ns)
    carlog.info(f"outback_swipe_reject reasons=cooldown remaining_ms={remaining_ns / 1e6:.1f}")

  def request_outback_swipe(self, direction: int, now_nanos: int | None = None) -> bool:
    if direction not in (-1, 1):
      return False
    if (self.CP.carFingerprint != CAR.SUBARU_OUTBACK or not (self.CP.flags & SubaruFlags.HAS_CRUISE_BUTTONS) or
        self.CP.openpilotLongitudinalControl or self.CP.flags & SubaruFlags.HYBRID):
      return False
    if self.frames_left > 0:
      return False
    if now_nanos is not None and self._cooldown_active(now_nanos):
      self._log_cooldown(now_nanos)
      return False
    self.direction = direction
    self.frames_left = 2
    self.expires_ns = 0 if now_nanos is None else now_nanos + SWIPE_PULSE_NS
    self.release_ns = 0
    return True

  def reset_outback_swipe(self) -> None:
    self.direction = 0
    self.frames_left = 0
    self.expires_ns = 0
    self.release_ns = 0
    self.counter = 0
    self.factory_counter = 0
    self.factory_ts_nanos = 0
    self.factory_counter_newer = False
    # Keep last_assertion_ns so completing, discarding or cancelling a request cannot bypass the cooldown.

  def discard_unapplied_outback_swipe(self) -> None:
    if self.frames_left == 2:
      self.reset_outback_swipe()

  def outback_cancel_counter(self, CS) -> int:
    """Counter for a host standalone CANCEL, coherent with any pending release."""
    if self.CP.flags & SubaruFlags.HYBRID or not hasattr(CS, "es_distance_msg"):
      return 0
    if self.frames_left == 1:
      state = CS.out
      if state.canValid and not state.canTimeout:
        self._track_factory_counter(CS)
      return self._pending_release_counter()
    return (self._factory_counter(CS) + 1) % 0x10

  def update_outback_swipe(self, CS, CC, packer, frame: int, now_nanos: int) -> list[CanData]:
    self.frame = frame
    if self.frames_left <= 0:
      return []

    state = CS.out
    factory_cancel = CS.es_distance_msg["Cruise_Cancel"]
    if CC.cruiseControl.cancel:
      self.reset_outback_swipe()
      return []

    pressed = self.frames_left == 2
    if pressed:
      if factory_cancel:
        self.reset_outback_swipe()
        return []
      if self.expires_ns == 0:
        self.expires_ns = now_nanos + SWIPE_PULSE_NS
      elif now_nanos > self.expires_ns:
        self.reset_outback_swipe()
        return []
      if self._cooldown_active(now_nanos):
        self._log_cooldown(now_nanos)
        self.reset_outback_swipe()
        return []
      if not self._feedback_fresh(CS, now_nanos):
        self.reset_outback_swipe()
        return []

      target_kph = state.cruiseState.speedCluster * 3.6
      factory_button = CS.es_distance_msg["Cruise_Set"] or CS.es_distance_msg["Cruise_Resume"]
      if (factory_button or not state.cruiseState.enabled or
          not state.cruiseState.available or state.cruiseState.nonAdaptive or state.standstill or
          state.cruiseState.standstill or state.brakeHoldActive or state.parkingBrake or state.brakePressed or
          state.gasPressed or state.accFaulted or state.buttonEvents or not math.isfinite(state.vEgo) or
          state.vEgo <= 0 or not math.isfinite(target_kph) or not 0 < target_kph < 255):
        self.reset_outback_swipe()
        return []

      bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
      factory_counter = self._factory_counter(CS)
      press_counter = (factory_counter + 1) % 0x10
      can_sends = [subarucan.create_es_distance(
        packer, press_counter, CS.es_distance_msg, bus, False,
        cruise_set=self.direction < 0, cruise_resume=self.direction > 0)]
      self.counter = press_counter
      self.factory_counter = factory_counter
      self.factory_ts_nanos = state.esDistanceTsNanos
      self.factory_counter_newer = False
      self.last_assertion_ns = now_nanos
      self.frames_left = 1
      self.release_ns = now_nanos + SWIPE_RELEASE_NS
      return can_sends

    # Pending release after a transmitted assertion. Invalid or stale feedback preserves cleanup.
    if not self._feedback_fresh(CS, now_nanos):
      return []
    self._track_factory_counter(CS)
    if not state.cruiseState.enabled:
      self.reset_outback_swipe()
      return []

    bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
    if factory_cancel:
      counter = self._pending_release_counter()
      can_sends = [subarucan.create_es_distance(packer, counter, CS.es_distance_msg, bus, True)]
      self.reset_outback_swipe()
      return can_sends
    if now_nanos < self.release_ns:
      return []
    counter = self._pending_release_counter()
    can_sends = [subarucan.create_es_distance(
      packer, counter, CS.es_distance_msg, bus, False, cruise_release=True)]
    self.reset_outback_swipe()
    return can_sends
