"""Read-only comparison of one manual Go2 stick gesture with low-state force.

The caller supplies only submitted manual inputs and the matching robot's
LOW_STATE callbacks. A force cycle is a correlation in receive time, not a
breakaway threshold or proof that the robot actually moved.
"""
import math

from go2_step_observation import StepObservation, _finite

_AXES = ("lx", "ly", "rx", "ry")
_MAX_INPUT_GAP_S = .35


class JoystickObservation:
    """One robot and one gesture. After expiry, start a new instance."""

    def __init__(self):
        self._steps = StepObservation()
        self._start = self._last_input = self._last_event = self._release = None
        self._first = self._peak = self._last = self._cycle = None
        self._packets = 0

    def expired(self, now):
        return self._release is not None or (
            self._last_input is not None and _finite(now) and now > self._last_input + _MAX_INPUT_GAP_S)

    def record_stick(self, payload, now):
        """Count nonzero packets; the first neutral packet ends the gesture."""
        if (not _finite(now) or now < 0 or self.expired(now)
                or (self._last_event is not None and now < self._last_event)
                or not isinstance(payload, dict)
                or not all(_finite(payload.get(k)) and abs(payload[k]) <= 1 for k in _AXES)):
            return False
        stick = {k: payload[k] for k in _AXES}
        magnitude = max(map(abs, stick.values()))
        if not magnitude:
            if self._start is not None:
                self._release = now
            return False
        # The UI clips axes independently. Retain the actual diagonal norm
        # as well as the peak normalized axis, without rescaling the input.
        stick.update(linear=math.hypot(stick["lx"], stick["ly"]), magnitude=magnitude)
        if self._start is None:
            self._start, self._first = now, stick
        if self._peak is None or magnitude > self._peak["magnitude"]:
            self._peak = stick
        self._last_event = self._last_input = now
        self._last = stick
        self._packets += 1
        return True

    def observe(self, message, now):
        """Associate the first complete load cycle with the input then active."""
        if (self._start is None or not _finite(now) or now < self._last_event
                or self.expired(now) or not isinstance(message, dict)):
            return False
        data = message.get("data")
        topic = message.get("topic", data.get("topic") if isinstance(data, dict) else None)
        if topic not in (None, "rt/lf/lowstate") or not self._steps.observe(message, now):
            return False
        self._last_event = now
        if self._cycle is None and self._steps.report(now)["force_evidence"] == "cycle_observed":
            self._cycle = (now - self._start, self._last)
        return True

    def report(self, now):
        """Duration ends at release or at the last observed nonzero input."""
        end = self._last_input if self._release is None else self._release
        duration = end - self._start if self._start is not None else 0.
        cycle = None
        if self._cycle is not None:
            elapsed, stick = self._cycle
            cycle = dict(elapsed_s=round(elapsed, 3), stick=dict(stick))
        return dict(packets=self._packets, duration_s=round(duration, 3),
                    first=dict(self._first) if self._first else None,
                    peak=dict(self._peak) if self._peak else None,
                    last=dict(self._last) if self._last else None,
                    first_cycle=cycle, low_state=self._steps.report(now))
