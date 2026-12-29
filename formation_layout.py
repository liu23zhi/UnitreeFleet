"""Pure target-slot helpers for computer-defined robot formations.

Slots are expressed in the reference robot's current body frame: +forward is
ahead of the reference, +left is to its left, and yaw is a relative heading in
degrees.  The reference robot itself stays fixed at the origin.
"""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from itertools import combinations

PRESET_ROW = "row"
PRESET_COLUMN = "column"
PRESET_GRID = "grid"
MAX_LAYOUT_OFFSET_M = 10.0
DEFAULT_SPACING_M = 0.80
MIN_CENTER_CLEARANCE_M = 0.40
# Nominal standing dimensions from https://www.unitree.com/go2/ . A 40 cm
# side-by-side target leaves 9 cm between the nominal 31 cm wide footprints.
# This is a planning bound, not a measured stopping or leg-sweep distance.
_HALF_LENGTH_M = .35
_HALF_WIDTH_M = .155
_SIDE_GAP_M = MIN_CENTER_CLEARANCE_M - 2 * _HALF_WIDTH_M
ROW_YAW_LIMIT_DEG = 15.
_ROW_YAW_LIMIT = math.radians(ROW_YAW_LIMIT_DEG)
_ROW_RESERVE_M = .02
CLOSE_SPEED_MPS = .06
CLOSE_YAW_RATE = math.radians(5.)
COLUMN_ORBIT_SPEED_MPS = .12
_COLUMN_OPENING_M = .90
_COLUMN_ARC_STEP = math.radians(10.)


@dataclass(frozen=True)
class FormationSlot:
    forward_m: float
    left_m: float
    yaw_deg: float


def row_side(a, b, *, reserve_m=0.):
    """Signed side of b relative to a, or zero for an unsuitable close row.

    Poses are (x, y, yaw_rad) in one frame. Check both body axes so changing
    the reference cannot turn an overlapping or diagonal pair into a valid row.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    yaw = abs(math.remainder(b[2] - a[2], math.tau))
    if yaw > _ROW_YAW_LIMIT:
        return 0
    lateral = [dy * math.cos(p[2]) - dx * math.sin(p[2]) for p in (a, b)]
    projected = _HALF_WIDTH_M * (1 + math.cos(yaw)) + _HALF_LENGTH_M * math.sin(yaw)
    if min(lateral) >= projected + _SIDE_GAP_M + reserve_m - 1e-9:
        return 1
    if max(lateral) <= -projected - _SIDE_GAP_M - reserve_m + 1e-9:
        return -1
    return 0


def slot_pose(slot):
    return slot.forward_m, slot.left_m, math.radians(slot.yaw_deg)


def layout_clearance_ok(slots):
    """Only a pair in the same heading may request a compact horizontal row."""
    poses = [slot_pose(s) for s in slots.values()]
    return all(math.dist(a[:2], b[:2]) >= DEFAULT_SPACING_M - 1e-9
               or (len(poses) == 2 and row_side(a, b) != 0)
               for a, b in combinations(poses, 2))


def compact_path_ok(reference, current, target):
    """A short direct approach may not swap sides or turn across the leader."""
    # A 40 cm target is valid, but the sampled position must still leave
    # the same reserve required by the prospective movement check.
    side = row_side(reference, current, reserve_m=_ROW_RESERVE_M)
    return bool(side and side == row_side(reference, target))


@dataclass(frozen=True)
class ColumnTransition:
    """One confirmed desktop maneuver, expressed in the fixed leader frame."""
    path: tuple[FormationSlot, ...]

    @property
    def opening(self):
        return self.path[1]

    @property
    def length_m(self):
        return sum(math.hypot(b.forward_m - a.forward_m, b.left_m - a.left_m)
                   for a, b in zip(self.path, self.path[1:]))


def plan_column_transition(current: FormationSlot, target: FormationSlot) -> ColumnTransition | None:
    """Leave a close row sideways, then follow short chords to the front or rear.

    Only the outward leg is a compact maneuver. The remaining legs stay
    outside the ordinary 80 cm radius, including the interior of each chord.
    """
    start = slot_pose(current)
    end = slot_pose(target)
    if (not all(math.isfinite(x) for x in (*start, *end))
            or math.hypot(*start[:2]) >= DEFAULT_SPACING_M
            or abs(start[1]) <= abs(start[0])
            or not DEFAULT_SPACING_M <= abs(end[0]) <= MAX_LAYOUT_OFFSET_M
            or end[1] != 0. or end[2] != 0.):
        return None
    side = row_side((0., 0., 0.), start, reserve_m=_ROW_RESERVE_M)
    if not side or abs(current.yaw_deg) > ROW_YAW_LIMIT_DEG:
        return None
    opening = FormationSlot(current.forward_m, side * _COLUMN_OPENING_M, current.yaw_deg)
    radius = math.hypot(opening.forward_m, opening.left_m)
    first = math.atan2(opening.left_m, opening.forward_m)
    last = 0. if target.forward_m > 0 else side * math.pi
    count = math.ceil(abs(last - first) / _COLUMN_ARC_STEP)
    path = [current, opening]
    for i in range(1, count):
        angle = first + (last - first) * i / count
        path.append(FormationSlot(radius * math.cos(angle), radius * math.sin(angle), 0.))
    if abs(target.forward_m) != radius:
        path.append(FormationSlot(math.copysign(radius, target.forward_m), 0., 0.))
    path.append(target)
    return ColumnTransition(tuple(path))


def relative_slot(reference, follower):
    """Convert two world poses (metres/radians) to a leader-relative slot."""
    dx, dy = follower[0] - reference[0], follower[1] - reference[1]
    c, s = math.cos(reference[2]), math.sin(reference[2])
    return FormationSlot(c * dx + s * dy, -s * dx + c * dy,
                         math.degrees(math.remainder(follower[2] - reference[2], math.tau)))


def segment_distance(point, start, end):
    """Minimum planar distance from a point to the entire closed segment."""
    x, y = point[0] - start[0], point[1] - start[1]
    vx, vy = end[0] - start[0], end[1] - start[1]
    length_sq = vx * vx + vy * vy
    t = min(1., max(0., (x * vx + y * vy) / length_sq)) if length_sq else 0.
    return math.hypot(x - t * vx, y - t * vy)


def outward_axis(reference, current, target):
    """World unit vector for a pure widening of an existing close row."""
    side = row_side(reference, current, reserve_m=_ROW_RESERVE_M)
    if not side or row_side(reference, target) != side:
        return None
    dx, dy = target[0] - current[0], target[1] - current[1]
    c, s = math.cos(reference[2]), math.sin(reference[2])
    # Only ignore differences inside the measured quiet-pose envelope.
    if (side * (c * dy - s * dx) <= 0 or abs(c * dx + s * dy) > .003
            or abs(math.remainder(target[2] - current[2], math.tau)) > math.radians(.35)):
        return None
    return -side * s, side * c


def outward_velocity(axis, current, remaining, initial):
    """Keep the departure axis despite a small body twist, never reverse."""
    speed = min(CLOSE_SPEED_MPS, math.hypot(*initial[:2]), max(0., remaining) / .30)
    c, s = math.cos(current[2]), math.sin(current[2])
    x, y = axis
    return speed * (c*x + s*y), speed * (-s*x + c*y), 0.


def compact_approach(command, initial, reference, current, target, *, straighten):
    """Sustain a small initial request only for in-place yaw or outward travel.

    On Go2 a decaying stick can turn into a static lean well before the goal.
    Retain at most the initial magnitude, taper within 0.30 s of the target,
    and leave the ordinary stop band and predictive clearance check in charge.
    """
    vx, vy, turn = command
    if straighten:
        if turn * initial[2] > 0:
            remaining = abs(math.remainder(target[2] - current[2], math.tau))
            turn = math.copysign(min(abs(initial[2]), remaining / .30), turn)
        return 0., 0., turn

    # Never boost an inward, mixed or reversing correction. In particular
    # let the existing controller slow down when approaching the 40 cm limit.
    if initial[2] or vy * initial[1] <= 0:
        return command
    c, s = math.cos(reference[2]), math.sin(reference[2])
    dx, dy = target[0] - current[0], target[1] - current[1]
    left = c * dy - s * dx
    side = row_side(reference, current, reserve_m=_ROW_RESERVE_M)
    if abs(c * dx + s * dy) > .02 or side * left <= 0 or side * vy <= 0:
        return command
    # Do not magnify the forward component or exceed the initial vector norm.
    available = math.sqrt(max(0., initial[0] ** 2 + initial[1] ** 2 - vx ** 2))
    lateral = min(abs(initial[1]), available, abs(left) / .30)
    return vx, math.copysign(lateral, vy), turn


def pace_manual_pair(commands, spacing, position_error, heading_error, previous=None):
    """Blend local pair speed through the 80–90 cm band without a step at 80 cm.

    Scale the finished group, including feedback corrections. Scaling just the
    operator's input can leave the follower moving at full correction speed.
    The backend still applies the original hard stops and clearance tests.
    """
    u = min(1., max(0., (spacing - DEFAULT_SPACING_M) / .10))
    wide = u * u * (3. - 2. * u)
    if previous is not None:
        # Decrease immediately, recover gradually after separation increases.
        wide = min(wide, previous + .03)
    if wide >= 1.:
        return commands, wide
    # The general 18–45 cm following ramp would still request 93% at the
    # close-pair 20 cm stop. Start reducing at the correction deadbands.
    room = max(0., min(1., (.20-position_error) / .12,
                       (math.radians(15.)-heading_error) / math.radians(11.)))
    peak = max(1., *(max(math.hypot(x, y) / CLOSE_SPEED_MPS, abs(w) / CLOSE_YAW_RATE)
                     for x, y, w in commands.values()))
    factor = wide + (1. - wide) * room / peak
    return {rid: tuple(v * factor for v in cmd) for rid, cmd in commands.items()}, wide


def compact_commands(poses, commands):
    """Limit both robots together and check the next motion before any write.

    Check the command horizon with either peer stalled, as well as both
    moving. Reject the entire batch on a sign change or inadequate clearance.
    """
    a, b = poses
    side = row_side(poses[a], poses[b])
    if not side:
        return None
    scale = max(1., *(max(math.hypot(x, y) / CLOSE_SPEED_MPS, abs(w) / CLOSE_YAW_RATE)
                       for x, y, w in commands.values()))
    limited = {rid: tuple(v / scale for v in cmd) for rid, cmd in commands.items()}
    if not any(any(cmd) for cmd in limited.values()):
        return limited
    paths = {}
    for rid, (x, y, yaw) in poses.items():
        vx, vy, omega = limited.get(rid, (0., 0., 0.))
        c, s = math.cos(yaw), math.sin(yaw)
        paths[rid] = [(x + t*(c*vx - s*vy), y + t*(s*vx + c*vy), yaw + t*omega)
                      for t in (0., .2, .4)]
    if any(row_side(p, q, reserve_m=_ROW_RESERVE_M) != side for p in paths[a] for q in paths[b]):
        return None
    return limited


def _device_ids(robot_ids) -> list[str]:
    ids = list(robot_ids)
    if len(ids) < 2:
        raise ValueError("formation requires at least two robots")
    if len(set(ids)) != len(ids):
        raise ValueError("robot ids must be unique")
    return ids


def _check_reference(ids, reference_id) -> int:
    if reference_id not in ids:
        raise ValueError("reference robot must be selected")
    return ids.index(reference_id)


def _spacing(value) -> float:
    spacing = float(value)
    if not math.isfinite(spacing) or spacing <= 0.0:
        raise ValueError("formation spacing must be a positive finite number")
    return spacing


def preset_slots(robot_ids, reference_id, preset, spacing_m, columns=None,
                 current_slots=None) -> dict[str, FormationSlot]:
    ids = _device_ids(robot_ids)
    ref_index = _check_reference(ids, reference_id)
    spacing = _spacing(spacing_m)
    if preset not in (PRESET_ROW, PRESET_COLUMN, PRESET_GRID):
        raise ValueError("unknown formation preset")

    if preset == PRESET_GRID:
        if columns is None:
            columns = math.ceil(math.sqrt(len(ids)))
        if type(columns) is not int or columns < 1:
            raise ValueError("grid columns must be a positive integer")
        columns = min(columns, len(ids))
        ref_row, ref_col = divmod(ref_index, columns)
        # A single line of grid cells is the same as a row or column,
        # including every possible grid layout for a pair.
        if columns == len(ids):
            preset = PRESET_ROW
        elif columns == 1:
            preset = PRESET_COLUMN

    if current_slots is not None and preset in (PRESET_ROW, PRESET_COLUMN):
        # Invalid telemetry must never silently turn into a list-order layout.
        current = normalize_slots(ids, reference_id, current_slots)
        # Preserve the side each follower is already on, nearest-first.  A
        # preset should tidy a row or column, not send neighbours across the
        # reference body (and each other) just to follow list order.
        axis = "left_m" if preset == PRESET_ROW else "forward_m"
        groups = {1: [], -1: []}
        for index, rid in enumerate(ids):
            if rid == reference_id:
                continue
            value = float(getattr(current[rid], axis))
            sign = -1 if value < 0 else 1
            groups[sign].append((abs(value), index, rid))
        result = {reference_id: FormationSlot(0.0, 0.0, 0.0)}
        for sign, group in groups.items():
            group.sort(key=lambda item: (item[0], item[1]))
            for rank, (_distance, _index, rid) in enumerate(group, start=1):
                offset = sign * rank * spacing
                result[rid] = FormationSlot(
                    offset if preset == PRESET_COLUMN else 0.0,
                    offset if preset == PRESET_ROW else 0.0,
                    0.0,
                )
        return result

    result = {}
    for index, rid in enumerate(ids):
        if index == ref_index:
            result[rid] = FormationSlot(0.0, 0.0, 0.0)
            continue
        if preset == PRESET_ROW:
            forward_m = 0.0
            left_m = (ref_index - index) * spacing
        elif preset == PRESET_COLUMN:
            forward_m = (ref_index - index) * spacing
            left_m = 0.0
        else:
            row, col = divmod(index, columns)
            forward_m = (ref_row - row) * spacing
            left_m = (ref_col - col) * spacing
        result[rid] = FormationSlot(float(forward_m), float(left_m), 0.0)
    return result


def _slot(value) -> tuple[float, float, float]:
    if isinstance(value, FormationSlot):
        values = (value.forward_m, value.left_m, value.yaw_deg)
    elif isinstance(value, Mapping):
        try:
            values = (
                value.get("forward_m", value.get("forward", 0.0)),
                value.get("left_m", value.get("left", 0.0)),
                value.get("yaw_deg", 0.0),
            )
        except AttributeError as exc:
            raise ValueError("formation slot must contain numeric values") from exc
    elif isinstance(value, Sequence) and not isinstance(value, (str, bytes)) and len(value) == 3:
        values = value
    else:
        raise ValueError("formation slot must contain forward, left and yaw")
    try:
        values = tuple(float(item) for item in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("formation slot values must be finite numbers") from exc
    if not all(math.isfinite(item) for item in values):
        raise ValueError("formation slot values must be finite numbers")
    return values


def normalize_slots(robot_ids, reference_id, slots) -> dict[str, FormationSlot]:
    """Validate a complete mapping and keep the reference robot at the origin."""
    ids = _device_ids(robot_ids)
    _check_reference(ids, reference_id)
    if not isinstance(slots, Mapping) or set(slots) != set(ids):
        raise ValueError("formation slots must cover every selected robot")
    result = {}
    for rid in ids:
        forward_m, left_m, yaw_deg = _slot(slots[rid])
        if rid == reference_id:
            if (abs(forward_m) > 1e-9 or abs(left_m) > 1e-9
                    or abs(yaw_deg) > 1e-9):
                raise ValueError("reference robot must remain at the origin")
            forward_m = left_m = yaw_deg = 0.0
        if (abs(forward_m) > MAX_LAYOUT_OFFSET_M
                or abs(left_m) > MAX_LAYOUT_OFFSET_M):
            raise ValueError("formation slot is outside the allowed range")
        result[rid] = FormationSlot(forward_m, left_m, yaw_deg)
    return result


__all__ = [
    "MAX_LAYOUT_OFFSET_M",
    "MIN_CENTER_CLEARANCE_M",
    "DEFAULT_SPACING_M",
    "CLOSE_SPEED_MPS",
    "CLOSE_YAW_RATE",
    "COLUMN_ORBIT_SPEED_MPS",
    "ROW_YAW_LIMIT_DEG",
    "compact_path_ok",
    "compact_commands",
    "ColumnTransition",
    "plan_column_transition",
    "relative_slot",
    "segment_distance",
    "layout_clearance_ok",
    "row_side",
    "slot_pose",
    "PRESET_COLUMN",
    "PRESET_GRID",
    "PRESET_ROW",
    "FormationSlot",
    "normalize_slots",
    "preset_slots",
]
