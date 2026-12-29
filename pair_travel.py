"""Odometry-limited short straight travel inside an existing Go2 hold.

The caller owns the group lease and all transport writes. This monitor uses
the same ground-frame poses as the hold, with axes fixed at departure.
"""
import math

from fleet_mcp import ToolError


class PairTravel:
    def __init__(self, ids, reference, target, now):
        if not .04 <= abs(target) <= .10:
            raise ToolError("双机定距范围为 4 至 10 厘米，前进为正，后退为负")
        self.ids = tuple(ids)
        self.reference = reference
        self.target = target
        self.created = now
        self.phase = "measuring"
        self.cancelled = False
        self.origin = None
        self.previous = None
        self.stamps = None
        self.stable_since = None
        self.started = None
        self.braked = None
        self.measured = {}
        self.best = dict.fromkeys(ids, 0.)
        self.progress_at = {}
        self.reason = ""

    def observe(self, poses, stamps, now):
        if not all(math.isfinite(v) for r in self.ids for v in poses[r]):
            raise ToolError("双机位姿无效")
        if (not all(0 <= now-stamps[r] <= .15 for r in self.ids)
                or max(stamps.values())-min(stamps.values()) > .10
                or (self.stamps and any(stamps[r]-self.stamps[r] > .20 for r in self.ids))):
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
        if self.stamps and any(stamps[r] <= self.stamps[r] for r in self.ids):
            return  # Do not count the same pair of observations twice.
        self.stamps = dict(stamps)
        if self.previous is not None and any(
                math.dist(poses[r][:2], self.previous[r][:2]) > .035 or
                abs(math.remainder(poses[r][2]-self.previous[r][2], math.tau)) > math.radians(4)
                for r in self.ids):
            raise ToolError("定距移动期间位姿跳变")
        self.previous = dict(poses)
        if self.phase == "measuring":
            if self._stable(poses, now, .20):
                self.origin = dict(poses)
                self.measured = {r: dict(forward_m=0., left_m=0., yaw_deg=0.) for r in self.ids}
                self.stable_since = None
                self.started = now
                self.progress_at = dict.fromkeys(self.ids, now)
                self.phase = "driving"
            return

        yaw0 = self.origin[self.reference][2]
        c, s = math.cos(yaw0), math.sin(yaw0)
        progress = {}
        for rid in self.ids:
            x, y, yaw = poses[rid]
            ox, oy, heading = self.origin[rid]
            dx, dy = x-ox, y-oy
            forward = c*dx + s*dy
            left = -s*dx + c*dy
            turn = math.degrees(math.remainder(yaw-heading, math.tau))
            self.measured[rid] = dict(forward_m=round(forward, 4), left_m=round(left, 4),
                                      yaw_deg=round(turn, 2))
            progress[rid] = forward if self.target > 0 else -forward
        lead, tail = max(progress.values()), min(progress.values())
        if tail < -.015 or lead-tail > .03 or any(
                abs(m["left_m"]) > .03 or abs(m["yaw_deg"]) > 5 for m in self.measured.values()):
            raise ToolError("双机方向、侧偏或行程差超限，未自动补走")
        if self.phase == "driving":
            for rid, value in progress.items():
                if value >= self.best[rid] + .008:
                    self.best[rid], self.progress_at[rid] = value, now
            # The leading robot determines when BOTH release their input.
            if lead >= abs(self.target)-.012:
                self.phase = "settling"
                self.braked = now
        elif self.phase == "settling" and self._stable(poses, now, .4):
            if any(abs(value-abs(self.target)) > .015 for value in progress.values()):
                raise ToolError("停止后至少一台里程计偏离目标超过 1.5 cm，未自动补走")
            self.phase = "completed"

    def _stable(self, poses, now, interval):
        if self.stable_since is None or any(
                math.dist(poses[r][:2], self.anchor[r][:2]) > .006 or
                abs(math.remainder(poses[r][2]-self.anchor[r][2], math.tau)) > math.radians(1)
                for r in self.ids):
            self.stable_since, self.anchor = now, dict(poses)
            return False
        return now-self.stable_since >= interval

    def report(self, packets):
        return dict(phase=self.phase, target_m=self.target, robots=dict(self.measured),
                    drive_packets=packets, reason=self.reason)
