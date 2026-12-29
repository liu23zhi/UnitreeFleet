"""Odometry-limited short straight travel inside an existing Go2 hold.

The caller owns the group lease and all transport writes. This monitor uses
the same ground-frame poses as the hold, with axes fixed at departure.
"""
import math

from fleet_mcp import ToolError


class PairTravel:
    def __init__(self, ids, reference, target, now):
        if type(target) not in (int, float) or not .04 <= abs(target) <= .10:
            raise ToolError("双机定距范围为 4 至 10 厘米，前进为正，后退为负")
        self.ids = tuple(ids)
        if len(self.ids) != 2 or len(set(self.ids)) != 2 or reference not in self.ids:
            raise ToolError("双机定距需要两台不同设备和有效基准机")
        self.reference = reference
        self.target = target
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

    def observe(self, poses, stamps, now):
        if self.phase == "completed":
            return
        if not math.isfinite(now) or now < self.last_poll:
            raise ToolError("定距时钟异常")
        self.last_poll = now
        if not all(r in poses and len(poses[r]) == 3 and all(math.isfinite(v) for v in poses[r])
                   for r in self.ids):
            raise ToolError("双机位姿无效")
        if (not all(r in stamps and 0 <= now-stamps[r] <= .15 for r in self.ids)
                or abs(stamps[self.ids[0]]-stamps[self.ids[1]]) > .10
                or (self.stamps and any(not 0 <= stamps[r]-self.stamps[r] <= .20 for r in self.ids))):
            raise ToolError("双机位姿过期或不同步，定距移动已中止")
        if self.phase == "measuring" and now-self.created > 1.2:
            raise ToolError("起步前未取得连续静止反馈")
        if self.phase == "settling" and now-self.braked > 1.2:
            raise ToolError("停止后未取得连续稳定反馈，请现场确认")
        if self.phase == "driving":
            if now-self.started >= min(2.5, abs(self.target)/.06 + .7):
                raise ToolError("双机定距超时，未自动补走")
            if any(now-self.progress_at[r] > 1.0 for r in self.ids):
                raise ToolError("至少一台未持续起步或已停滞，未自动补走")
        # Never skip a fresh stop condition on one robot while the other
        # repeats a sample. Only the robot with new data can renew its timer.
        poses = {r: tuple(poses[r]) for r in self.ids}
        fresh = [r for r in self.ids if not self.stamps or stamps[r] > self.stamps[r]]
        if any(poses[r] != self.previous[r] for r in self.ids if r not in fresh):
            raise ToolError("同一时间戳的双机位姿发生变化")
        if not fresh:
            return
        self.stamps = dict(stamps)
        if self.previous is not None and any(
                math.dist(poses[r][:2], self.previous[r][:2]) > .035 or
                abs(math.remainder(poses[r][2]-self.previous[r][2], math.tau)) > math.radians(4)
                for r in self.ids):
            raise ToolError("定距移动期间位姿跳变")
        self.previous = poses
        if self.phase == "measuring":
            if self._stable(poses, now, .20, self.created):
                self.origin = poses
                self.measured = {r: dict(forward_m=0., left_m=0., yaw_deg=0.) for r in self.ids}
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
            raise ToolError("起步前位姿已变化，定距移动已中止")
        yaw0 = self.origin[self.reference][2]
        c, s = math.cos(yaw0), math.sin(yaw0)
        progress = {}
        off_course = False
        for rid in self.ids:
            x, y, yaw = poses[rid]
            ox, oy, heading = self.origin[rid]
            dx, dy = x-ox, y-oy
            forward = c*dx + s*dy
            left = -s*dx + c*dy
            turn = math.degrees(math.remainder(yaw-heading, math.tau))
            off_course |= abs(left) > .03 or abs(turn) > 5
            self.measured[rid] = dict(forward_m=round(forward, 4), left_m=round(left, 4),
                                      yaw_deg=round(turn, 2))
            progress[rid] = forward if self.target > 0 else -forward
        lead, tail = max(progress.values()), min(progress.values())
        if off_course or lead-tail > .03 or any(self.peak[r]-progress[r] > .015 for r in self.ids):
            raise ToolError("双机方向、侧偏或行程差超限，未自动补走")
        # An excessive coast cannot be erased by a later rebound into tolerance.
        if lead > abs(self.target) + .015:
            raise ToolError("停止距离超限，至少一台里程计偏离目标超过 1.5 cm，未自动补走")
        for rid in fresh:
            self.peak[rid] = max(self.peak[rid], progress[rid])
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
            if any(abs(value-abs(self.target)) > .015 for value in progress.values()):
                raise ToolError("停止后至少一台里程计偏离目标超过 1.5 cm，未自动补走")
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
        return dict(phase=self.phase, target_m=self.target,
                    robots={rid: dict(v) for rid, v in self.measured.items()},
                    drive_packets=dict(packets), reason=self.reason)
