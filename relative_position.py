"""Ground-frame helpers for coarse multi-robot alignment and formation holding."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence


def ground_marker_values(marker) -> tuple[float, float, float, float]:
    """Return x, y, z and yaw in radians from a marker record or sequence."""
    if isinstance(marker, Mapping):
        x = marker.get("x_m", marker.get("x", 0.0))
        y = marker.get("y_m", marker.get("y", 0.0))
        z = marker.get("z_m", marker.get("z", 0.0))
        if "yaw_deg" in marker:
            yaw = math.radians(float(marker["yaw_deg"]))
        else:
            yaw = marker.get("yaw_rad", marker.get("yaw", 0.0))
        values = (x, y, z, yaw)
    elif isinstance(marker, Sequence) and not isinstance(marker, (str, bytes)):
        if len(marker) != 4:
            raise ValueError("ground marker must contain x, y, z and yaw")
        values = tuple(marker)
    else:
        raise ValueError("ground marker must be a mapping or four-value sequence")
    try:
        converted = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("ground marker values must be finite numbers") from exc
    if not all(math.isfinite(value) for value in converted):
        raise ValueError("ground marker values must be finite numbers")
    return converted


def ground_marker_to_map_pose(markers, robot_id: str,
                              reference_id: str) -> tuple[float, float, float, float]:
    """Return the robot marker transform relative to a shared ground reference."""
    if robot_id not in markers or reference_id not in markers:
        raise KeyError("robot and reference markers must both exist")
    robot = ground_marker_values(markers[robot_id])
    reference = ground_marker_values(markers[reference_id])
    return (
        robot[0] - reference[0],
        robot[1] - reference[1],
        robot[2] - reference[2],
        math.remainder(robot[3] - reference[3], math.tau),
    )


def estimate_ground_pose(marker, initial_pose: Sequence[float],
                         current_pose: Sequence[float]) -> tuple[float, float, float]:
    """Project one robot's odometry delta into its approximate ground marker frame."""
    x, y, _z, marker_yaw = ground_marker_values(marker)
    initial = tuple(float(value) for value in initial_pose)
    current = tuple(float(value) for value in current_pose)
    if len(initial) != 3 or len(current) != 3:
        raise ValueError("odometry pose must contain x, y and yaw")
    if not all(math.isfinite(value) for value in (*initial, *current)):
        raise ValueError("odometry pose values must be finite")
    alignment_yaw = math.remainder(marker_yaw - initial[2], math.tau)
    cosine, sine = math.cos(alignment_yaw), math.sin(alignment_yaw)
    dx, dy = current[0] - initial[0], current[1] - initial[1]
    return (
        x + cosine * dx - sine * dy,
        y + sine * dx + cosine * dy,
        marker_yaw + math.remainder(current[2] - initial[2], math.tau),
    )


def formation_target_pose(reference_pose: Sequence[float], reference_marker,
                          follower_marker) -> tuple[float, float, float]:
    """Place a follower at its marked offset, rotated with the reference robot."""
    reference = ground_marker_values(reference_marker)
    follower = ground_marker_values(follower_marker)
    pose = tuple(float(value) for value in reference_pose)
    if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
        raise ValueError("reference pose must contain finite x, y and yaw")
    rotation = math.remainder(pose[2] - reference[3], math.tau)
    cosine, sine = math.cos(rotation), math.sin(rotation)
    dx, dy = follower[0] - reference[0], follower[1] - reference[1]
    return (
        pose[0] + cosine * dx - sine * dy,
        pose[1] + sine * dx + cosine * dy,
        pose[2] + math.remainder(follower[3] - reference[3], math.tau),
    )


def formation_safe_target(current_pose: Sequence[float], reference_pose: Sequence[float],
                          slot: Sequence[float], final_target: Sequence[float], *,
                          clearance_m: float, margin_m: float,
                          angle_step_rad: float) -> tuple[float, float, float]:
    """Route a follower around the reference instead of cutting across it.

    The returned waypoint is either the final target or a point on an
    outward/orbital arc around the reference.  The next controller cycle
    recomputes it from the current pose, producing a safe curved approach for
    large side changes without needing a persistent waypoint queue.
    """
    current = tuple(float(value) for value in current_pose)
    reference = tuple(float(value) for value in reference_pose)
    final = tuple(float(value) for value in final_target)
    forward_target, left_target = float(slot[0]), float(slot[1])
    if (not all(math.isfinite(value) for value in (*current, *reference, *final,
                                                     forward_target, left_target))
            or not math.isfinite(clearance_m) or clearance_m <= 0
            or not math.isfinite(margin_m) or margin_m < 0
            or not math.isfinite(angle_step_rad) or angle_step_rad <= 0):
        raise ValueError("formation route parameters must be finite and positive")
    if (math.dist(current[:2], final[:2]) <= 0.05
            and math.dist(current[:2], reference[:2]) >= clearance_m):
        # Do not let the arrival tolerance stop an outward correction short
        # of the layout's minimum centre clearance.
        return final

    cosine, sine = math.cos(reference[2]), math.sin(reference[2])
    dx, dy = current[0] - reference[0], current[1] - reference[1]
    current_forward = cosine * dx + sine * dy
    current_left = -sine * dx + cosine * dy
    current_radius = math.hypot(current_forward, current_left)

    move_x, move_y = forward_target - current_forward, left_target - current_left
    length_sq = move_x * move_x + move_y * move_y
    if length_sq <= 1e-12:
        closest_radius = current_radius
    else:
        along = max(0.0, min(1.0, -(current_forward * move_x + current_left * move_y) / length_sq))
        closest_radius = math.hypot(current_forward + along * move_x,
                                    current_left + along * move_y)
    if closest_radius >= clearance_m:
        return final

    target_radius = math.hypot(forward_target, left_target)
    safe_radius = max(current_radius, target_radius, clearance_m + margin_m)
    if current_radius < clearance_m:
        # Move outward first; changing angle at a radius inside the keep-out
        # circle is what made the old straight-line path graze the reference.
        waypoint_angle = math.atan2(current_left, current_forward)
    else:
        delta = math.remainder(math.atan2(left_target, forward_target)
                               - math.atan2(current_left, current_forward), math.tau)
        step = max(-angle_step_rad, min(angle_step_rad, delta))
        waypoint_angle = math.atan2(current_left, current_forward) + step
    waypoint_forward = safe_radius * math.cos(waypoint_angle)
    waypoint_left = safe_radius * math.sin(waypoint_angle)
    return (
        reference[0] + cosine * waypoint_forward - sine * waypoint_left,
        reference[1] + sine * waypoint_forward + cosine * waypoint_left,
        final[2],
    )


def formation_velocity(current_pose: Sequence[float], target_pose: Sequence[float], *,
                       position_tolerance: float = 0.08,
                       yaw_tolerance: float = math.radians(4.0),
                       max_speed: float = 0.25,
                       min_speed: float = 0.0,
                       max_yaw_rate: float = 0.35) -> tuple[float, float, float]:
    """Return a bounded Go2 body-frame correction velocity for a ground pose error."""
    current = tuple(float(value) for value in current_pose)
    target = tuple(float(value) for value in target_pose)
    if (len(current) != 3 or len(target) != 3
            or not all(math.isfinite(value) for value in (*current, *target))):
        raise ValueError("formation poses must contain finite x, y and yaw")
    if (not math.isfinite(position_tolerance) or position_tolerance < 0
            or not math.isfinite(yaw_tolerance) or yaw_tolerance < 0
            or not math.isfinite(max_speed) or max_speed <= 0
            or not math.isfinite(min_speed) or min_speed < 0 or min_speed > max_speed
            or not math.isfinite(max_yaw_rate) or max_yaw_rate <= 0):
        raise ValueError("formation velocity limits must be finite and positive")
    dx, dy = target[0] - current[0], target[1] - current[1]
    distance = math.hypot(dx, dy)
    yaw_error = math.remainder(target[2] - current[2], math.tau)
    if distance <= position_tolerance and abs(yaw_error) <= yaw_tolerance:
        return 0.0, 0.0, 0.0

    if distance > position_tolerance:
        # Go2's velocity command can stop making progress at very low speeds
        # a few centimetres from the target.  Keep a minimum approach speed
        # while outside tolerance so the loop does not deadlock short of it.
        speed = min(max_speed, max(distance * 0.8, min_speed))
        world_x = speed * dx / distance
        world_y = speed * dy / distance
    else:
        world_x = world_y = 0.0
    cosine, sine = math.cos(current[2]), math.sin(current[2])
    forward = cosine * world_x + sine * world_y
    lateral = -sine * world_x + cosine * world_y
    yaw_speed = (0.0 if abs(yaw_error) <= yaw_tolerance else
                 max(-max_yaw_rate, min(max_yaw_rate, 1.2 * yaw_error)))
    return forward, lateral, yaw_speed


def pair_translation_velocities(poses, origins, reference, speed):
    """Pace both robots on the same fixed axis used by the distance monitor.

    A body yaw excursion during a step must not rotate the line of travel or
    turn the entire row about the reference robot. Let the faster robot yield
    up to a quarter of its speed. A stalled peer is handled by the independent
    distance monitor. There is no reversal or speed-up of the lagging peer.
    """
    heading = origins[reference][2]
    c, s = math.cos(heading), math.sin(heading)
    direction = math.copysign(1., speed)
    progress = {rid: direction * ((x - origins[rid][0]) * c + (y - origins[rid][1]) * s)
                for rid, (x, y, _) in poses.items()}
    slowest = min(progress.values())
    commands = {}
    for rid, (_, _, yaw) in poses.items():
        # Ignore millimetre-scale jitter. Correct larger leads over roughly
        # half a second instead of waiting for the 3 cm abort threshold.
        excess = max(0., progress[rid] - slowest - .003)
        paced = speed - direction * min(.25 * abs(speed), 2. * excess)
        commands[rid] = (paced * math.cos(heading - yaw), paced * math.sin(heading - yaw), 0.)
    return commands


def formation_drive_velocity(current_pose, target_pose, reference_pose,
                             reference_velocity, max_speed):
    """Combine rigid formation feedforward with a bounded body-frame correction."""
    forward, lateral, turn = reference_velocity
    reference_yaw = reference_pose[2]
    cosine, sine = math.cos(reference_yaw), math.sin(reference_yaw)
    dx, dy = target_pose[0] - reference_pose[0], target_pose[1] - reference_pose[1]
    vx = cosine * forward - sine * lateral - turn * dy
    vy = sine * forward + cosine * lateral + turn * dx
    cosine, sine = math.cos(current_pose[2]), math.sin(current_pose[2])
    adjust_x, adjust_y, adjust_turn = formation_velocity(current_pose, target_pose)
    vx, vy = cosine * vx + sine * vy + adjust_x, -sine * vx + cosine * vy + adjust_y
    scale = max(1.0, math.hypot(vx, vy) / max_speed)
    return vx / scale, vy / scale, max(-0.6, min(0.6, turn + adjust_turn))


__all__ = [
    "estimate_ground_pose",
    "formation_safe_target",
    "formation_target_pose",
    "formation_velocity",
    "ground_marker_to_map_pose",
    "ground_marker_values",
]
