"""Pure target-slot helpers for computer-defined robot formations.

Slots are expressed in the reference robot's current body frame: +forward is
ahead of the reference, +left is to its left, and yaw is a relative heading in
degrees.  The reference robot itself stays fixed at the origin.
"""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

PRESET_ROW = "row"
PRESET_COLUMN = "column"
PRESET_GRID = "grid"
MAX_LAYOUT_OFFSET_M = 10.0
MIN_CENTER_CLEARANCE_M = 0.80


@dataclass(frozen=True)
class FormationSlot:
    forward_m: float
    left_m: float
    yaw_deg: float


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
    "PRESET_COLUMN",
    "PRESET_GRID",
    "PRESET_ROW",
    "FormationSlot",
    "normalize_slots",
    "preset_slots",
]
