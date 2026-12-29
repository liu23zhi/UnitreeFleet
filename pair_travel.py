"""Odometry-limited short straight travel inside an existing Go2 hold.

The caller owns the group lease and all transport writes. This monitor uses
the same ground-frame poses as the hold, with axes fixed at departure.
"""
import math

from fleet_mcp import ToolError


def _finite(value):
    try:
        return not isinstance(value, bool) and math.isfinite(value)
    except (OverflowError, TypeError, ValueError):
        return False


class PairTravel:
    def __init__(self, ids, reference, target, now, *, min_brake_observation_s=.40):
        if type(target) not in (int, float) or not .04 <= abs(target) <= .10:
            raise ToolError("双机定距范围为 4 至 10 厘米，前进为正，后退为负")
        self.ids = tuple(ids)
        if (len(self.ids) != 2 or not all(isinstance(r, str) and r for r in self.ids)
                or len(set(self.ids)) != 2 or reference not in self.ids):
            raise ToolError("双机定距需要两台不同设备和有效基准机")
        if not _finite(now):
            raise ToolError("定距时钟异常")
        if not _finite(min_brake_observation_s) or not .40 <= min_brake_observation_s <= 1.2:
            raise ToolError("停止后最短留观时间须在 0.4 至 1.2 秒之间")
        self.reference = reference
        self.target = target
        self.min_brake_observation_s = float(min_brake_observation_s)
        self.created = now
        self.last_poll = now
        self.phase = "measuring"
        self.cancelled = False
        self.origin = None
        self.previous = None
        self.stamps = None
        self.stationary = []
        self.stable_since = None
        self.stable_stamps = None
        self.started = None
        self.braked = None
        self.measured = {}
        self.best = dict.fromkeys(self.ids, 0.)
        self.peak = dict(self.best)
        self.previous_progress = dict(self.best)
        self.progress_at = {}
        self.reason = ""
        self.failure_code = None
        self.failure_robot_id = None
        self.progress_gap_m = None

    def _fail(self, code, reason, robot=None):
        # Freeze the first failure sample. Post-stop monitoring must not make
        # this run successful, or overwrite what triggered the original stop.
        self.phase = "failed"
        self.failure_code = code
        self.failure_robot_id = robot
        self.reason = reason
        raise ToolError(reason)

    def observe(self, poses, stamps, now, *, stationary_feedback=True, continuous_support_id=None):
        if self.phase == "failed":
            raise ToolError(self.reason)
        if self.phase in ("completed", "cancelled"):
            return
        if not _finite(now) or now < self.last_poll:
            self._fail("invalid_clock", "定距时钟异常")
        self.last_poll = now
        for r in self.ids:
            if r not in poses or len(poses[r]) != 3 or not all(_finite(v) for v in poses[r]):
                self._fail("invalid_pose", "双机位姿无效", r)
        if (not all(r in stamps and _finite(stamps[r]) and 0 <= now-stamps[r] <= .15 for r in self.ids)
                or abs(stamps[self.ids[0]]-stamps[self.ids[1]]) > .10
                or (self.stamps and any(not 0 <= stamps[r]-self.stamps[r] <= .20 for r in self.ids))):
            self._fail("stale_feedback", "双机位姿过期或不同步，定距移动已中止")
        if self.phase == "measuring" and now-self.created > 1.2:
            self._fail("measuring_timeout", "起步前未取得连续静止反馈")
        if self.phase == "settling" and now-self.braked > 1.2:
            self._fail("settling_timeout", "停止后未取得连续稳定反馈，请现场确认")
        if self.phase == "driving":
            if now-self.started >= min(2.5, abs(self.target)/.06 + .7):
                self._fail("drive_timeout", "双机定距超时，未自动补走")
            stalled = [r for r in self.ids if now-self.progress_at[r] > 1.0]
            if stalled:
                rid = stalled[0] if len(stalled) == 1 else None
                if not any(self.best[r] for r in stalled):
                    self._fail("no_movement", "未检测到持续起步，按停滞中止，未自动补走", rid)
                self._fail("stalled", "起步后行程停滞，未自动补走", rid)
        # Never skip a fresh stop condition on one robot while the other
        # repeats a sample. Only the robot with new data can renew its timer.
        poses = {r: tuple(map(float, poses[r])) for r in self.ids}
        fresh = [r for r in self.ids if not self.stamps or stamps[r] > self.stamps[r]]
        if any(poses[r] != self.previous[r] for r in self.ids if r not in fresh):
            self._fail("conflicting_pose", "同一时间戳的双机位姿发生变化")
        if not fresh:
            return
        self.stamps = dict(stamps)
        if self.previous is not None and any(
                math.dist(poses[r][:2], self.previous[r][:2]) > .035 or
                abs(math.remainder(poses[r][2]-self.previous[r][2], math.tau)) > math.radians(4)
                for r in self.ids):
            self._fail("pose_jump", "定距移动期间位姿跳变")
        self.previous = poses
        if self.phase == "measuring":
            if self._stable(poses, now, .20, self.created):
                self.origin = poses
                self.measured = {r: dict(forward_m=0., left_m=0., yaw_deg=0.,
                                         peak_progress_m=0., rollback_m=0.) for r in self.ids}
                self.progress_gap_m = 0.
                self.stationary.clear()
                self.started = now
                self.progress_at = dict.fromkeys(self.ids, now)
                self.phase = "driving"
            return

        # A delayed pre-command sample can invalidate departure, but cannot
        # serve as evidence that an issued command moved either robot.
        if self.phase == "driving" and any(
                self.stamps[r] <= self.started and not self._still(poses[r], self.origin[r])
                for r in fresh):
            self._fail("moving_at_start", "起步前位姿已变化，定距移动已中止")
        yaw0 = self.origin[self.reference][2]
        c, s = math.cos(yaw0), math.sin(yaw0)
        progress = {}
        lateral, heading_error = {}, {}
        for rid in self.ids:
            x, y, yaw = poses[rid]
            ox, oy, heading = self.origin[rid]
            dx, dy = x-ox, y-oy
            forward = c*dx + s*dy
            left = -s*dx + c*dy
            turn = math.degrees(math.remainder(yaw-heading, math.tau))
            lateral[rid], heading_error[rid] = abs(left), abs(turn)
            # Target-directed progress is positive for both forward and reverse.
            # Apply all limits to the unrounded values, even when the UI shows
            # the same rounded displacement on opposite sides of a threshold.
            progress[rid] = forward if self.target > 0 else -forward
            self.peak[rid] = max(self.peak[rid], progress[rid])
            self.measured[rid] = dict(forward_m=round(forward, 4), left_m=round(left, 4),
                                      yaw_deg=round(turn, 2), peak_progress_m=self.peak[rid],
                                      rollback_m=self.peak[rid] - progress[rid])
        lead, tail = max(progress.values()), min(progress.values())
        self.progress_gap_m = lead - tail
        for rid in self.ids:
            if lateral[rid] > .03:
                self._fail("lateral_drift", "双机横移侧偏超限（3 cm），未自动补走", rid)
            if heading_error[rid] > 5:
                self._fail("yaw_drift", "双机偏航超限（5°），未自动补走", rid)
            if self.measured[rid]["rollback_m"] > .015:
                if self.phase == "settling":
                    self._fail("brake_rebound", "停车后里程计回弹超限（1.5 cm），未自动补走", rid)
                self._fail("reversed", "行进方向反转，行程回落超限（1.5 cm），未自动补走", rid)
        if self.progress_gap_m > .03:
            self._fail("progress_gap", "双机行程差超限（3 cm），未自动补走")
        # An excessive coast cannot be erased by a later rebound into tolerance.
        if lead > abs(self.target) + .015:
            self._fail("overshoot", "停止距离超限，至少一台里程计偏离目标超过 1.5 cm，未自动补走",
                       max(progress, key=progress.get))
        if self.phase == "driving":
            for rid in fresh:
                # An isolated odometry spike or a repeated sample is not sustained progress.
                value = min(self.previous_progress[rid], progress[rid])
                self.previous_progress[rid] = progress[rid]
                if value >= self.best[rid] + .008:
                    self.best[rid], self.progress_at[rid] = value, self.stamps[rid]
            # The leading robot determines when BOTH release their input.
            if lead >= abs(self.target)-.012:
                self.phase = "settling"
                self.braked = now
        elif self.phase == "settling" and self._stable(poses, now, .4, self.braked):
            for rid, value in progress.items():
                if abs(value-abs(self.target)) > .015:
                    self._fail("settled_off_target", "停止后至少一台里程计偏离目标超过 1.5 cm，未自动补走", rid)
            # Require real observations through the braking horizon on BOTH
            # devices. Polling alone cannot exclude a delayed rebound.
            earliest = self.braked + self.min_brake_observation_s
            if (stationary_feedback and now >= earliest
                    and all(self.stamps[r] >= earliest for r in self.ids)):
                if continuous_support_id in self.ids:
                    self._fail("step_unconfirmed", "里程计进入容差，但四足持续有载，未确认挪步，未自动补走",
                               continuous_support_id)
                self.phase = "completed"

    @staticmethod
    def _still(pose, previous):
        return (math.dist(pose[:2], previous[:2]) <= .006 and
                abs(math.remainder(pose[2]-previous[2], math.tau)) <= math.radians(1))

    def _stable(self, poses, now, interval, since):
        # Sampling may be delayed. Both sources must cover the whole window
        # after the command, as must the controller's own elapsed time.
        if any(self.stamps[r] < since for r in self.ids):
            return False
        # Compare the entire short window, not just the first point. A rocking
        # body may stay within ±6 mm of its origin while moving 12 mm.
        if any(not self._still(poses[r], old[r]) for old in self.stationary for r in self.ids):
            self.stationary.clear()
        if not self.stationary:
            self.stable_since, self.stable_stamps = now, self.stamps
        self.stationary.append(poses)
        return (now-self.stable_since >= interval
                and all(self.stamps[r]-self.stable_stamps[r] >= interval for r in self.ids))

    def report(self, packets):
        counts = {rid: n if type(n) is int and n >= 0 and _finite(n) else None
                  for rid, n in packets.items() if rid in self.ids}
        return dict(phase=self.phase, target_m=self.target,
                    robots={rid: dict(v) for rid, v in self.measured.items()},
                    drive_packets=counts, reason=self.reason, progress_gap_m=self.progress_gap_m,
                    failure_code=self.failure_code, failure_robot_id=self.failure_robot_id)
