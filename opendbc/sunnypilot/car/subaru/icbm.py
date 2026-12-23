"""Offline Outback ICBM policy and the direct swipe CAN sender."""
import math
from collections import deque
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
    # Diagnostic state never gates a transmission or clears pending_cleanup.
    self.swipe_request_id = 0
    self.swipe_echoes: deque[tuple[int, str, int, CanData]] = deque(maxlen=32)
    self.cleanup_wait_reason = ""

  def _trace(self, stage: str, **fields) -> None:
    log = carlog.warning if stage in ("cleanup_rejected", "panda_rejected", "timeout") else carlog.info
    log({"event": "outback_swipe", "request_id": self.swipe_request_id, "stage": stage, **fields})

  def _trace_frame(self, stage: str, can_ns: int, msg: CanData) -> None:
    _, data, bus = msg
    self._trace(stage, can_ns=can_ns, bus=bus, payload=data.hex(), counter=data[1] & 15)
    if can_ns > 0:
      self.swipe_echoes.append((self.swipe_request_id, stage, can_ns, msg))
    else:
      self._trace("unknown_clock", frame=stage)

  def _observe_echoes(self, packets: list[tuple[int, list[CanData]]]) -> None:
    for ts, frames in packets:
      for pending in self.swipe_echoes.copy():
        request_id, stage, sent_ns, (address, payload, bus) = pending
        if ts <= sent_ns:
          continue
        result = None
        if ts - sent_ns > SWIPE_FEEDBACK_FRESH_NS:
          result = "timeout"
        else:
          for addr, data, src in frames:
            if addr == address and data == payload and src in (bus + 0x80, bus + 0xC0):
              result = "returned" if src == bus + 0x80 else "panda_rejected"
              break
        if result:
          self._trace(result, request_id=request_id, frame=stage, can_ns=ts, sent_can_ns=sent_ns, counter=payload[1] & 15)
          self.swipe_echoes.remove(pending)
      if not self.swipe_echoes:
        break

  def _discard(self, reason: str) -> None:
    self._trace("discarded", reason=reason)
    self.reset_outback_swipe()

  def _defer(self, reason: str) -> None:
    if self.cleanup_wait_reason != reason:
      self.cleanup_wait_reason = reason
      self._trace("deferred", reason=reason)

  def _next_counter(self, CS) -> int:
    # A repeated payload can get a new timestamp. Only counter transitions
    # reconcile host transmissions, even across a complete 16-frame wrap.
    self.host_sequence = max(self.host_sequence, CS.distance_sequence or 0) + 1
    return self.host_sequence % 16

  def track_cleanup(self, CS, msg: CanData) -> None:
    # Panda returns at TX queue submission. This cannot confirm bus delivery or ECU acceptance.
    if self.frames_left == 1 or self.pending_cleanup is not None:
      self._trace_frame("cancel" if msg[1][7] & 1 else "release", CS.out.canTimeNs, msg)
      self.pending_cleanup = (CS.out.canTimeNs, msg)
    elif self.frames_left == 2:
      self._trace("discarded", reason="host_cancel")
    self.reset_outback_swipe()

  def observe_cleanup(self, packets: list[tuple[int, list[CanData]]]) -> None:
    if self.swipe_echoes:
      self._observe_echoes(packets)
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
            self._trace("cleanup_rejected", can_ns=ts)
            return
          if src == bus + 0x80:
            self._trace("cleanup_confirmed", can_ns=ts)
            self.pending_cleanup = None
            return

  def _cooldown_active(self, now_nanos: int) -> bool:
    return self.last_assertion_ns is not None and now_nanos - self.last_assertion_ns < SWIPE_COOLDOWN_NS

  def request_outback_swipe(self, direction: int, now_nanos: int | None = None, *, request_id: int = 0) -> bool:
    reason = None
    if direction not in (-1, 1):
      reason = "invalid_direction"
    elif not outback_swipe_enabled(self.CP):
      reason = "disabled"
    elif self.CP.openpilotLongitudinalControl:
      reason = "longitudinal_control"
    elif self.CP.flags & SubaruFlags.HYBRID:
      reason = "hybrid"
    elif self.frames_left > 0:
      reason = "busy"
    elif self.pending_cleanup is not None:
      reason = "pending_cleanup"
    elif now_nanos is not None and self._cooldown_active(now_nanos):
      remaining_ns = SWIPE_COOLDOWN_NS - (now_nanos - (self.last_assertion_ns or 0))
      self._trace("queue_rejected", request_id=request_id, reason="cooldown", remaining_ms=remaining_ns / 1e6)
      return False
    if reason:
      self._trace("queue_rejected", request_id=request_id, reason=reason)
      return False
    self.swipe_request_id = request_id
    self.cleanup_wait_reason = ""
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
      self._discard("control_not_ready")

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
      self._discard("host_cancel")
      return []

    driver_button = (CS.es_distance_msg["Cruise_Set"] or CS.es_distance_msg["Cruise_Resume"] or
                     any(CS.cruise_buttons_prev.values()))
    pressed = self.frames_left == 2
    if pressed:
      if factory_cancel or state.outbackSwipeInterrupted or state.gasPressedAny or state.outbackFactoryCancel:
        self._discard("factory_cancel" if factory_cancel or state.outbackFactoryCancel else
                      "gas" if state.gasPressedAny else "interrupted")
        return []
      if self.expires_ns == 0:
        self.expires_ns = now_nanos + SWIPE_PULSE_NS
      elif now_nanos > self.expires_ns:
        self._discard("expired")
        return []
      if self._cooldown_active(now_nanos):
        self._discard("cooldown")
        return []
      if not swipe_feedback_fresh(state):
        self._discard("stale_feedback")
        return []

      target_kph = state.cruiseState.speedCluster * 3.6
      blockers = (
        (driver_button, "driver_button"), (not state.cruiseState.enabled, "acc_off"),
        (not state.cruiseState.available, "unavailable"), (state.cruiseState.nonAdaptive, "non_adaptive"),
        (state.standstill, "standstill"), (state.cruiseState.standstill or state.brakeHoldActive, "hold"),
        (state.parkingBrake, "parking_brake"), (state.brakePressed, "brake"), (state.gasPressed, "gas"),
        (state.accFaulted, "fault"), (state.buttonEvents, "button_event"),
        (not math.isfinite(state.vEgo) or state.vEgo <= 0, "not_moving"),
        (not math.isfinite(target_kph) or not 0 < target_kph < 255, "invalid_target"),
      )
      for blocked, reason in blockers:
        if blocked:
          self._discard(reason)
          return []

      bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
      press_counter = self._next_counter(CS)
      can_sends = [subarucan.create_es_distance(
        packer, press_counter, CS.es_distance_msg, bus, False,
        cruise_set=self.direction < 0, cruise_resume=self.direction > 0)]
      self._trace_frame("assertion", state.canTimeNs, can_sends[0])
      self.last_assertion_ns = now_nanos
      self.frames_left = 1
      self.release_ns = now_nanos + SWIPE_RELEASE_NS
      return can_sends

    # Pending release after a transmitted assertion. Invalid or stale feedback preserves cleanup.
    if not swipe_feedback_fresh(state, cleanup=True):
      self._defer("stale_feedback")
      return []
    if not state.cruiseState.enabled:
      self._trace("retired", reason="acc_off")
      self.reset_outback_swipe()
      return []

    bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
    if not factory_cancel and (driver_button or now_nanos < self.release_ns):
      if driver_button:
        self._defer("driver_button")
      return []
    msg = subarucan.create_es_distance(packer, self._next_counter(CS), CS.es_distance_msg, bus,
                                       bool(factory_cancel), cruise_release=not factory_cancel)
    self.track_cleanup(CS, msg)
    return [msg]
