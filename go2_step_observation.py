"""Per-action observations from Go2 rt/lf/sportmodestate, without control I/O.

The SDK example exposes force values in sensor order, without calibrated
contact limits. A load cycle can also result from a weight shift. Neither a
cycle nor a reported body velocity establishes foot displacement or travel.
"""
import math

from lidar_frames import _source_time

# Conservative hysteresis in raw foot_force units, not an estimate of newtons.
_LOW = 5
_LOADED = 20
_MAX_GAP_S = .30


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _code(value):
    return value if type(value) is int and 0 <= value <= 255 else None


class StepObservation:
    """One robot, one action. Feed full SDK callbacks with monotonic receive time."""

    def __init__(self):
        self._samples = self._stamped = self._force_samples = 0
        self._received = self._source = None
        self._was_stamped = False
        self._mode = self._gait = self._max_speed = None
        self._loaded = [None] * 4
        self._cycles = [0] * 4

    def observe(self, message, now):
        """Return True only when a usable new observation was accepted."""
        if not _finite(now) or now < 0 or (self._received is not None and now <= self._received):
            return False
        data = message.get("data") if isinstance(message, dict) else None
        if not isinstance(data, dict):
            return False
        header = data.get("header", message.get("header"))
        stamp = data.get("stamp", header.get("stamp") if isinstance(header, dict) else None)
        if stamp is None:
            stamp = message.get("stamp")
        source = _source_time(stamp) if stamp is not None else None
        if stamp is not None and source is None:
            return False
        gap = self._received is not None and (now - self._received > _MAX_GAP_S
                                              or self._was_stamped != (source is not None))
        if source is not None and self._source is not None:
            if source[0] != self._source[0] or source[1] <= self._source[1]:
                return False
            gap |= (source[1] - self._source[1]) > _MAX_GAP_S * 1e9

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
        supported = valid_force and max(force) >= _LOADED
        if gap or not supported:
            # A missing vector or simultaneous drop on all feet cannot serve
            # as evidence of four lift events.
            self._loaded = [None] * 4
        if supported:
            for i, value in enumerate(force):
                if value >= _LOADED:
                    if self._loaded[i] is False:
                        self._cycles[i] += 1
                    self._loaded[i] = True
                elif value <= _LOW and self._loaded[i] is True:
                    self._loaded[i] = False
        if not valid_force and mode is None and gait is None and speed is None:
            return False
        if valid_force:
            self._force_samples += 1
        if mode is not None:
            self._mode = mode
        if gait is not None:
            self._gait = gait
        if speed is not None:
            self._max_speed = max(self._max_speed or 0., speed)
        if source is not None:
            self._source = source
            self._stamped += 1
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
                    force_thresholds_raw=dict(loaded_min=_LOADED, low_max=_LOW),
                    unload_reload_cycles=list(self._cycles) if self._force_samples else None,
                    max_body_speed_mps=self._max_speed)
