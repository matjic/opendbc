"""Offline Outback ICBM policy and the direct swipe CAN sender."""
import math
from dataclasses import dataclass
from typing import Literal

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CanBus, SubaruFlags, outback_swipe_enabled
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


def swipe_feedback_fresh(state, *, cleanup: bool = False) -> bool:
  """Use the CAN event clock exclusively. Cleanup does not depend on dash mode."""
  reference = state.canTimeNs
  if not state.canValid or state.canTimeout or reference <= 0:
    return False
  timestamps = (state.esDistanceTsNanos, state.cruiseControlTsNanos)
  if not cleanup:
    timestamps += (state.esDashStatusTsNanos, state.outbackDriverInputsTsNanos)
  return all(ts > 0 and 0 <= reference - ts <= SWIPE_FEEDBACK_FRESH_NS for ts in timestamps)


class OutbackSwipeInterface(IntelligentCruiseButtonManagementInterfaceBase):
  """Send one asserted factory button edge and one explicit neutral release."""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.direction = 0
    self.frames_left = 0
    self.expires_ns = 0
    self.release_ns = 0
    self.last_assertion_ns: int | None = None
    self.host_sequence = 0
    self.pending_cleanup: tuple[int, CanData] | None = None

  def _next_counter(self, CS) -> int:
    # A repeated payload can get a new timestamp. Only counter transitions
    # reconcile host transmissions, even across a complete 16-frame wrap.
    self.host_sequence = max(self.host_sequence, CS.distance_sequence or 0) + 1
    return self.host_sequence % 16

  def track_cleanup(self, CS, msg: CanData) -> None:
    # Panda returns at TX queue submission. This cannot confirm bus delivery or ECU acceptance.
    if self.frames_left == 1 or self.pending_cleanup is not None:
      self.pending_cleanup = (CS.out.canTimeNs, msg)
    self.reset_outback_swipe()

  def observe_cleanup(self, packets: list[tuple[int, list[CanData]]]) -> None:
    if self.pending_cleanup is None:
      return
    sent_ns, (address, payload, bus) = self.pending_cleanup
    if sent_ns <= 0:
      # No trustworthy time window. Require a new CANCEL with a valid CAN clock.
      return
    for ts, frames in packets:
      if not 0 < ts - sent_ns <= SWIPE_FEEDBACK_FRESH_NS:
        continue
      for addr, data, src in frames:
        if addr == address and data == payload:
          # pandad tags rejected and returned frames with distinct bus offsets.
          if src == bus + 0xC0:
            self.pending_cleanup = (0, self.pending_cleanup[1])
            carlog.warning("outback_swipe_cleanup_rejected")
            return
          if src == bus + 0x80:
            self.pending_cleanup = None
            return

  def _cooldown_active(self, now_nanos: int) -> bool:
    return self.last_assertion_ns is not None and now_nanos - self.last_assertion_ns < SWIPE_COOLDOWN_NS

  def _log_cooldown(self, now_nanos: int) -> None:
    elapsed_ns = 0 if self.last_assertion_ns is None else now_nanos - self.last_assertion_ns
    remaining_ns = max(0, SWIPE_COOLDOWN_NS - elapsed_ns)
    carlog.info(f"outback_swipe_reject reasons=cooldown remaining_ms={remaining_ns / 1e6:.1f}")

  def request_outback_swipe(self, direction: int, now_nanos: int | None = None) -> bool:
    if direction not in (-1, 1):
      return False
    if (not outback_swipe_enabled(self.CP) or
        self.CP.openpilotLongitudinalControl or self.CP.flags & SubaruFlags.HYBRID):
      return False
    if self.frames_left > 0 or self.pending_cleanup is not None:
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
    # Keep last_assertion_ns so completing, discarding or cancelling a request cannot bypass the cooldown.

  def discard_unapplied_outback_swipe(self) -> None:
    if self.frames_left == 2:
      self.reset_outback_swipe()

  def outback_cancel_counter(self, CS) -> int:
    """Counter for a host standalone CANCEL, coherent with any pending release."""
    if self.CP.flags & SubaruFlags.HYBRID or not hasattr(CS, "es_distance_msg"):
      return 0
    if outback_swipe_enabled(self.CP):
      return self._next_counter(CS)
    return (int(CS.es_distance_msg["COUNTER"]) + 1) % 16

  def update_outback_swipe(self, CS, CC, packer, frame: int, now_nanos: int) -> list[CanData]:
    self.frame = frame
    if self.frames_left <= 0:
      return []

    state = CS.out
    factory_cancel = CS.es_distance_msg["Cruise_Cancel"]
    if CC.cruiseControl.cancel:
      self.reset_outback_swipe()
      return []

    driver_button = (CS.es_distance_msg["Cruise_Set"] or CS.es_distance_msg["Cruise_Resume"] or
                     any(CS.cruise_buttons_prev.values()))
    pressed = self.frames_left == 2
    if pressed:
      if factory_cancel or state.outbackSwipeInterrupted or state.gasPressedAny or state.outbackFactoryCancel:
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
      if not swipe_feedback_fresh(state):
        self.reset_outback_swipe()
        return []

      target_kph = state.cruiseState.speedCluster * 3.6
      if (driver_button or not state.cruiseState.enabled or
          not state.cruiseState.available or state.cruiseState.nonAdaptive or state.standstill or
          state.cruiseState.standstill or state.brakeHoldActive or state.parkingBrake or state.brakePressed or
          state.gasPressed or state.accFaulted or state.buttonEvents or not math.isfinite(state.vEgo) or
          state.vEgo <= 0 or not math.isfinite(target_kph) or not 0 < target_kph < 255):
        self.reset_outback_swipe()
        return []

      bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
      press_counter = self._next_counter(CS)
      can_sends = [subarucan.create_es_distance(
        packer, press_counter, CS.es_distance_msg, bus, False,
        cruise_set=self.direction < 0, cruise_resume=self.direction > 0)]
      self.last_assertion_ns = now_nanos
      self.frames_left = 1
      self.release_ns = now_nanos + SWIPE_RELEASE_NS
      return can_sends

    # Pending release after a transmitted assertion. Invalid or stale feedback preserves cleanup.
    if not swipe_feedback_fresh(state, cleanup=True):
      return []
    if not state.cruiseState.enabled:
      self.reset_outback_swipe()
      return []

    bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
    if not factory_cancel and (driver_button or now_nanos < self.release_ns):
      return []
    msg = subarucan.create_es_distance(packer, self._next_counter(CS), CS.es_distance_msg, bus,
                                       bool(factory_cancel), cruise_release=not factory_cancel)
    self.track_cleanup(CS, msg)
    return [msg]
