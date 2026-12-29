"""Per-action observations from one Go2 sportmodestate or lowstate stream.

The SDK example exposes force values in sensor order, without calibrated
contact limits. A load cycle can also result from a weight shift. Neither a
cycle nor a reported body velocity establishes foot displacement or travel.
"""
import math

from lidar_frames import _source_time

# Conservative hysteresis in raw foot_force units, not an estimate of newtons.
_LOW = 5
_LOADED = 20
_MAX_GAP_NS = 300_000_000
_MIN_COVERAGE_NS = 300_000_000
_TOPICS = ("rt/lf/sportmodestate", "rt/lf/lowstate")


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _code(value):
    return value if type(value) is int and 0 <= value <= 255 else None


class StepObservation:
    """One robot, action and topic. Feed SDK callbacks with monotonic receive time."""

    def __init__(self):
        self._samples = self._stamped = self._force_samples = 0
        self._loaded_frames = self._zero_frames = 0
        self._force_min = self._force_max = None
        self._topic = None
        self._received = self._source = None
        self._was_stamped = False
        self._mode = self._gait = self._max_speed = None
        self._cycles = [0] * 4
        self._longest_ns = 0
        self._covered = False
        self._break_load()

    def _break_load(self):
        self._loaded = [None] * 4
        self._run_frames = 0

    def _record_force(self, force, now, source):
        self._force_samples += 1
        if self._force_min is None:
            self._force_min = list(force)
            self._force_max = list(force)
        for i, value in enumerate(force):
            self._force_min[i] = min(self._force_min[i], value)
            self._force_max[i] = max(self._force_max[i], value)

        if max(force) < _LOADED:
            # A simultaneous drop on all feet may just be a placeholder.
            self._zero_frames += int(not any(force))
            self._break_load()
            return
        self._loaded_frames += 1
        if not self._run_frames:
            self._run_start = now
            self._run_source = source
        self._run_frames += 1
        # Never add disjoint periods or extend coverage with time spent
        # waiting for a packet. Where possible both clocks must agree.
        span = round((now - self._run_start) * 1e9)
        if source is not None:
            span = min(span, source[1] - self._run_source[1])
        self._longest_ns = max(self._longest_ns, span)
        if self._run_frames >= 3 and span >= _MIN_COVERAGE_NS:
            self._covered = True

        for i, value in enumerate(force):
            if value >= _LOADED:
                if self._loaded[i] is False:
                    self._cycles[i] += 1
                self._loaded[i] = True
            elif value <= _LOW and self._loaded[i] is True:
                self._loaded[i] = False

    def _force_evidence(self):
        if not self._force_samples:
            return "no_data"
        if not self._loaded_frames:
            return "unsupported"
        if any(self._cycles):
            return "cycle_observed"
        return "loaded_no_cycle" if self._covered else "insufficient_coverage"

    def observe(self, message, now):
        """Return True only when a usable new observation was accepted."""
        if not _finite(now) or now < 0 or (self._received is not None and now <= self._received):
            return False
        data = message.get("data") if isinstance(message, dict) else None
        if not isinstance(data, dict):
            self._break_load()
            return False
        topic = message.get("topic", data.get("topic"))
        if ((topic is not None and topic not in _TOPICS)
                or (self._samples and topic != self._topic)):
            # Unlabelled callbacks are supported, but two independent sources
            # must never jointly produce a cycle or a coverage interval.
            self._break_load()
            return False
        header = data.get("header", message.get("header"))
        stamp = data.get("stamp", header.get("stamp") if isinstance(header, dict) else None)
        if stamp is None:
            stamp = message.get("stamp")
        source = _source_time(stamp) if stamp is not None else None
        if stamp is not None and source is None:
            self._break_load()
            return False
        gap = self._received is not None and (now > self._received + _MAX_GAP_NS / 1e9
                                              or self._was_stamped != (source is not None))
        if source is not None and self._source is not None:
            if source[0] != self._source[0]:
                self._break_load()
                return False
            if source[1] <= self._source[1]:
                return False
            gap |= (source[1] - self._source[1]) > _MAX_GAP_NS

        mode, gait = _code(data.get("mode")), _code(data.get("gait_type"))
        velocity = data.get("velocity")
        speed = None
        if (isinstance(velocity, (tuple, list)) and len(velocity) in (2, 3)
                and all(_finite(v) for v in velocity)):
            speed = math.hypot(velocity[0], velocity[1])
            if not math.isfinite(speed):
                speed = None
        force = data.get("foot_force")
        valid_force = (isinstance(force, (tuple, list)) and len(force) == 4
                       and all(_finite(f) and f >= 0 for f in force))
        if gap or not valid_force:
            self._break_load()
        if not valid_force and mode is None and gait is None and speed is None:
            return False
        if valid_force:
            self._record_force(force, now, source)
        if mode is not None:
            self._mode = mode
        if gait is not None:
            self._gait = gait
        if speed is not None:
            self._max_speed = max(self._max_speed or 0., speed)
        if source is not None:
            self._source = source
            self._stamped += 1
        self._topic = topic
        self._was_stamped = source is not None
        self._received = now
        self._samples += 1
        return True

    def report(self, now):
        """Snapshot. None distinguishes unavailable channels from measured zeros."""
        age = None
        if self._received is not None and _finite(now) and now >= self._received:
            age = round(now - self._received, 3)
        return dict(samples=self._samples, source_stamped_samples=self._stamped, age_s=age,
                    mode=self._mode, gait_type=self._gait, force_samples=self._force_samples,
                    loaded_force_samples=self._loaded_frames, zero_force_samples=self._zero_frames,
                    force_min_raw=list(self._force_min) if self._force_min is not None else None,
                    force_max_raw=list(self._force_max) if self._force_max is not None else None,
                    longest_loaded_span_s=self._longest_ns / 1e9, force_evidence=self._force_evidence(),
                    force_thresholds_raw=dict(loaded_min=_LOADED, low_max=_LOW),
                    unload_reload_cycles=list(self._cycles) if self._force_samples else None,
                    max_body_speed_mps=self._max_speed)
