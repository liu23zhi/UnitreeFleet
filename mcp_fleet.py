"""Qt-thread fleet tools. Robot I/O stays on RobotManager's event loop."""
import asyncio
import math
import time
from dataclasses import asdict

from PyQt6.QtCore import QSignalBlocker, QTimer
from PyQt6.QtWidgets import QApplication

from backend import (
    _AUTO_CORRECTION_CAPTURE_S,
    _AUTO_CORRECTION_MIN_FRAMES,
    _AUTO_CORRECTION_MIN_POINTS,
    _AUTO_CORRECTION_MIN_SEPARATION_M,
    _FORMATION_CRUISE_SPEED_MPS,
    _LIDAR_POSE_MAX_AGE_S,
    ROBOT_TYPE_G1,
    ROBOT_TYPE_GO2,
    STATUS_CONNECTED,
    STATUS_DISCONNECTED,
    STATUS_ERROR,
)
from fleet_mcp import SERVER_VERSION, ToolError, validate
from formation_layout import (DEFAULT_SPACING_M, MIN_CENTER_CLEARANCE_M, FormationSlot,
                              compact_path_ok, row_side, slot_pose)
from go2_step_observation import StepObservation
from i18n import tr
from lidar_mapping import PointCloudMap, estimate_planar_preview, transform_points
from pair_travel import PairTravel
from relative_position import estimate_ground_pose


_FORMATIONS = {"adjust_formation", "straighten_pair"}
_MOTIONS = _FORMATIONS | {"drive_hold", "drive_distance"}
_MIN_BRAKE_OBSERVATION_S = .65
_UNSETTLED = "停后未取得连续稳定的双机反馈，请先停止保持并在现场核对站位。"
_AVOIDANCE_REQUIRED = "两机避障未确认开启。请核对设备回读，或在本机 MCP 设置中单独授权本次双机移动。"
_FORMATION_FAILURES = {
    "timeout": "调整超时，未确认到位",
    "stalled": "调整停滞，未确认到位",
    "clearance": "设备间距过近，已停止调整",
}


def _hold_failure(state):
    """Never forward arbitrary SDK exception strings to a network client."""
    error = state.get("hold_error")
    for message in (
        "队形位姿过期或不同步，已停止整组移动。", "相对位置保持缺少位姿反馈",
        "相对位置保持设备连接已变化", "反馈中断后站位已变化，请重新校准",
        "保持移动指令未能提交，已停止整组移动。", "MCP 移动要求所有设备的避障均已确认开启。",
        "近距横排预计净空不足，已停止整组移动。", "近距横排间距、朝向或所在侧不符，已停止整组移动。",
        "停车后队形仍有变化，请核对实际站位。", "停车指令未完整提交，请现场确认设备状态。",
        "停车后站位未稳定，未更新保持基准。",
        "外移时前后偏差或朝向超限，已停止整组移动。",
        "摆正时设备间距不足，已停止整组移动。", "摆正时机身中心位移超过 5 cm，已停止整组移动。",
        "保持时相对位置误差超过 20 cm，已停止整组移动。", "保持时相对朝向误差超过 15°，已停止整组移动。",
    ):
        if error == tr(message):
            return message
    return "保持任务中断，请在本机检查设备状态"


class _MotionObservation:
    """Pair-specific report retained after stop, without retaining connections."""

    def __init__(self, state, name, number):
        self.state = state
        self.number = number
        self.name = name
        self.started = time.monotonic()
        self.packet_key = "formation_packets" if name in _FORMATIONS else "drive_packets"
        self.counts = dict(state[self.packet_key])
        self.transforms = dict(state["calibration"][1])
        self.origin = {rid: self._pose(rid) for rid in state["robot_ids"]}
        self.stamps = dict(state["pose_times"])
        self.heading = self.origin[state["reference_id"]][2]
        self.steps = {rid: StepObservation() for rid in self.origin}
        self.low_state = {rid: StepObservation() for rid in self.origin}
        self._checked = None
        self.peaks = {}
        self.sticks = {}
        self.release = {}
        self.released_at = self.brake_submitted = None
        self.stable = {}

    def _pose(self, rid):
        return estimate_ground_pose(self.transforms[rid], (0., 0., 0.), self.state["latest_poses"][rid])

    def _delta(self, rid, pose):
        origin = self.origin[rid]
        delta = _relative_slot(origin, self.heading, pose, self.heading)
        return dict(forward_m=round(delta.forward_m, 4), left_m=round(delta.left_m, 4),
                    yaw_deg=round(math.degrees(math.remainder(pose[2] - origin[2], math.tau)), 2))

    def record_pose(self, rid, raw, stamp):
        # Backend samples, independent of client polling and Qt timer latency.
        if stamp <= self.started or self._checked is not None:
            return
        try:
            pose = estimate_ground_pose(self.transforms[rid], (0., 0., 0.), raw)
            sample = self._delta(rid, pose)
        except (LookupError, ValueError, TypeError, ArithmeticError):
            return
        previous = self.peaks.get(rid, sample)
        self.peaks[rid] = {k: max(previous[k], v, key=abs) for k, v in sample.items()}
        if ((self.released_at is not None and stamp > self.released_at)
                or (not self.sticks and self.name in _FORMATIONS)):
            start, last, anchor = self.stable.get(rid, (stamp, stamp, pose))
            if (stamp - last > .20 or math.dist(anchor[:2], pose[:2]) > .003
                    or abs(math.remainder(pose[2] - anchor[2], math.tau)) > math.radians(.35)):
                start, anchor = stamp, pose
            self.stable[rid] = start, stamp, anchor

    def record_stick(self, rid, payload):
        axes = {key: round(payload[key], 4) for key in ("lx", "ly", "rx")}
        first = self.sticks.get(rid, {}).get("first", axes)
        self.sticks[rid] = dict(first=first, last=axes)

    def record_release(self, when, submitted):
        self.released_at, self.brake_submitted = when, submitted
        self.stable.clear()
        for rid in self.origin:
            try:
                self.release[rid] = self._delta(rid, self._pose(rid))
            except (LookupError, ValueError, TypeError, ArithmeticError):
                self.release[rid] = None

    def stationary_feedback(self, now):
        if self._checked is not None:
            return True
        if self.brake_submitted is not True and (self.name not in _FORMATIONS or self.sticks):
            return False
        return all(
            rid in self.stable and self.stable[rid][1] - self.stable[rid][0] >= .40
            and 0 <= now - self.stable[rid][1] <= .15 for rid in self.origin)

    def finish_review(self, now):
        """Freeze the evidence at the backend's decision, before the Qt poll."""
        if not self.stationary_feedback(now):
            return False
        if self._checked is None:
            self._checked = self.report("pending", "", now=now)
        return True

    def continuous_support(self, now):
        """Flag a conflict with travel, never use foot loading to command a step."""
        for rid in self.origin:
            sources = (self.steps[rid].report(now), self.low_state[rid].report(now))
            if any(s["force_evidence"] == "cycle_observed" for s in sources):
                continue
            # At least one stream must cover the entire motion, including
            # onset and release. Missing or all-zero samples are inconclusive.
            for sample in sources:
                if (sample["force_evidence"] == "loaded_no_cycle"
                        and sample["force_samples"] >= 6
                        and sample["longest_loaded_span_s"] >= now - self.started - .15
                        and min(sample["force_min_raw"]) >= sample["force_thresholds_raw"]["loaded_min"]):
                    return rid
        return None

    def report(self, status, message, *, now=None):
        if self._checked is not None:
            return dict(self._checked, status=status, message=message)
        state = self.state
        if now is None:
            now = time.monotonic()
        changes = {}
        for rid in self.origin:
            # A missing/malformed sample during teardown must never block stop
            # or turn an unknown displacement into a measured zero.
            item = dict(packets=state[self.packet_key][rid] - self.counts[rid],
                        feedback_updated=False, pose_age_s=None,
                        forward_m=None, left_m=None, yaw_deg=None,
                        pose_topic=state["selected_topics"].get(rid),
                        peak=self.peaks.get(rid), at_release=self.release.get(rid),
                        stick=self.sticks.get(rid), sport=self.steps[rid].report(now),
                        low_state=self.low_state[rid].report(now))
            try:
                stamp = state["pose_times"][rid]
                item.update(**self._delta(rid, self._pose(rid)),
                            pose_age_s=round(max(0., now-stamp), 3),
                            feedback_updated=stamp > self.stamps[rid])
            except (LookupError, ValueError, TypeError, ArithmeticError):
                pass
            changes[rid] = item
        return dict(motion_id=self.number, name=self.name, status=status, message=message,
                    reference_id=state["reference_id"], elapsed_s=round(now-self.started, 3),
                    brake_submitted=self.brake_submitted,
                    after_release_s=round(now-self.released_at, 3) if self.released_at else None,
                    stationary_feedback=self.stationary_feedback(now),
                    robots=changes)


def _relative_slot(anchor, heading, center, yaw):
    x, y = center[0] - anchor[0], center[1] - anchor[1]
    c, s = math.cos(heading), math.sin(heading)
    return FormationSlot(float(c * x + s * y), float(-s * x + c * y),
                         math.degrees(math.remainder(yaw - heading, math.tau)))


def _slot_details(slot):
    return dict(slot=asdict(slot), distance_m=math.hypot(slot.forward_m, slot.left_m),
                side="left" if slot.left_m > .03 else "right" if slot.left_m < -.03 else "center")


def _clearance_error(slot):
    if slot is not None:
        distance = math.hypot(slot.forward_m, slot.left_m)
        if distance < DEFAULT_SPACING_M and not row_side((0., 0., 0.), slot_pose(slot), reserve_m=.02):
            return (f"当前中心距 {distance:.3f} m。双机同向横排目标下限 {MIN_CENTER_CLEARANCE_M:.2f} m，"
                    "当前侧向净空或转向余量不足，仅可观测。请分开两机并重新校准。")
    return ""


def _slot_difference(a, b):
    return (math.hypot(a.forward_m - b.forward_m, a.left_m - b.left_m),
            abs(math.remainder(a.yaw_deg - b.yaw_deg, 360)))


# A soft acquisition target only. A sparse view can still pass the ordinary
# reciprocal solver at the deadline, even with fewer than 60 raised XY cells.
_CALIBRATION_EARLY_CELLS = 60


async def _calibrate(manager, pair, tickets, follower_side=None, capture_ms=None):
    """Use two disjoint stationary windows and the unattended, reciprocal solver only."""
    from lidar_mapping import recent_raised_cell_count

    reference, follower = pair
    frames = {}
    # A 4.5s capture delivered just 518–567 additions on one of the two
    # devices. Only extend stationary capture, never a motion watchdog.
    capture_s = capture_ms / 1000 if capture_ms is not None else 2 * _AUTO_CORRECTION_CAPTURE_S
    measurements = []

    async def sample(rid):
        stage = f"第 {window} 轮" + ("基准机" if rid == reference else "跟随机")
        cloud = PointCloudMap.full_resolution()
        start = time.monotonic()
        samples = []
        unstable = False
        finalizing = False
        max_shift = max_angle = 0.
        initial_count = 0
        gaps = 0

        def collect(points, meta):
            nonlocal unstable, initial_count, cloud, gaps, max_shift, max_angle
            if unstable or finalizing:
                return
            received = meta.received_monotonic
            capture = meta.captured_monotonic if meta.captured_monotonic is not None else received
            if (meta.connection is not tickets[rid].connection
                    or meta.frame_id not in {"odom", "world", "map"}
                    or not start <= capture <= received
                    or not 0 <= time.monotonic() - capture <= _LIDAR_POSE_MAX_AGE_S
                    or (samples and capture <= samples[-1][0])
                    or meta.robot_center is None or meta.pose is None):
                return
            center, yaw = tuple(meta.robot_center), meta.pose[3]
            if not all(math.isfinite(v) for v in (*center, yaw)):
                return
            # Odometry axes can drift between windows. Detect transient motion
            # within this window, then compare the two independent body-frame fits.
            if samples:
                max_shift = max(max_shift, math.dist(center[:2], samples[0][1][:2]))
                max_angle = max(max_angle, abs(math.remainder(yaw - samples[0][2], math.tau)))
            if (frames.setdefault(rid, meta.frame_id) != meta.frame_id
                    or max_shift > .02 or max_angle > math.radians(1.5)):
                unstable = True
                return
            # Check for a jump before rebaselining. Points acquired during a
            # blackout must not count as continuously observed additions.
            if samples and capture - samples[-1][0] > 2 * _LIDAR_POSE_MAX_AGE_S:
                gaps += 1
                samples.clear()
                cloud = PointCloudMap.full_resolution()
                max_shift = max_angle = 0.
            cloud.add_frame(points)
            if not samples:
                initial_count = cloud.point_count
            samples.append((capture, center, yaw))

        try:
            await manager._attach_lidar_preview(rid, collect)
        except Exception:
            raise ToolError(f"{stage}：点云订阅失败，未采到有效帧") from None
        try:
            deadline = time.monotonic() + capture_s
            checked = points = None
            cells = 0
            while True:
                now = time.monotonic()
                additions = cloud.point_count - initial_count
                can_finish = (capture_ms is None and len(samples) >= _AUTO_CORRECTION_MIN_FRAMES
                              and additions >= _AUTO_CORRECTION_MIN_POINTS)
                finalizing = unstable or now >= deadline or not manager.motion_context_current(tickets)
                if not finalizing and not can_finish:
                    await asyncio.sleep(.05)
                    continue
                # Recount only on a new sample. A callback may invalidate the
                # snapshot during the worker's projection, including a gap reset.
                snapshot = (gaps, len(samples))
                if samples and checked != snapshot:
                    points = cloud.recent_points()
                    cells = await asyncio.to_thread(recent_raised_cell_count, points, samples[-1][1])
                    if snapshot != (gaps, len(samples)):
                        continue
                    checked = snapshot
                yaw_deg = math.degrees(max_angle)
                summary = f"{stage}（有效 {len(samples)} 帧，新增 {additions} 点）"
                if gaps:
                    summary += f"（断流后重采 {gaps} 次）"
                summary += f"（离地格 {cells}，最大中心漂移 {max_shift:.4f} m，最大偏航变化 {yaw_deg:.3f}°）"
                if unstable:
                    raise ToolError(summary + "：采集时设备移动或坐标系已变化")
                if not manager.motion_context_current(tickets):
                    raise ToolError(summary + "：设备或控制任务已变化")
                now = time.monotonic()
                enough = ((can_finish and cells >= _CALIBRATION_EARLY_CELLS)
                          or (now >= deadline and additions >= 30))
                if len(samples) >= _AUTO_CORRECTION_MIN_FRAMES and enough:
                    if now - samples[-1][0] > _LIDAR_POSE_MAX_AGE_S:
                        raise ToolError(summary + "：最新点云已过期")
                    _, center, yaw = samples[-1]
                    measurements.append(dict(window=window, role="reference" if rid == reference else "follower",
                                             valid_frames=len(samples), new_points=additions, gaps=gaps,
                                             raised_cells=cells, max_center_shift_m=round(max_shift, 5),
                                             max_yaw_delta_deg=round(yaw_deg, 4),
                                             span_s=round(samples[-1][0] - samples[0][0], 3)))
                    return points, center, yaw, summary
                if now >= deadline:
                    raise ToolError(summary + "：缺少带有效朝向的稳定新增点云")
                await asyncio.sleep(.05)
        finally:
            await manager._detach_lidar_preview(rid, collect)

    observations = []
    for window in (1, 2):
        target, anchor, heading, ref_stats = await sample(reference)
        source, center, yaw, follow_stats = await sample(follower)
        details = f"{ref_stats}，{follow_stats}"
        preview = await asyncio.to_thread(
            estimate_planar_preview, robot_centers=(center, anchor),
            recent_points=(source, target))
        if not preview.reciprocal or preview.provisional or len(preview.poses) != 1:
            kind, _, diagnosis = preview.reason.partition(":")
            if kind != "insufficient_recent_structure" or not diagnosis:
                diagnosis = "新增点云未通过双向唯一性校验"
            raise ToolError(details + "：" + diagnosis)
        pose = preview.poses[0]
        if not all(math.isfinite(v) for v in pose):
            raise ToolError(details + "：配准结果无效")
        slot = _relative_slot(anchor, heading, transform_points([center], pose)[0], yaw + pose[3])
        if math.hypot(slot.forward_m, slot.left_m) < _AUTO_CORRECTION_MIN_SEPARATION_M:
            raise ToolError(details + "：配准得到的两机中心过近，请核对站位")
        observations.append((slot, details))
    (first, first_details), (slot, details) = observations
    shift, angle = _slot_difference(first, slot)
    if shift > .03 or angle > 1.5:
        raise ToolError(f"{first_details}；{details}：两轮位置差 {shift:.3f} m，朝向差 {angle:.2f}°，"
                        f"前向差 {abs(first.forward_m-slot.forward_m):.3f} m，"
                        f"横向差 {abs(first.left_m-slot.left_m):.3f} m，未通过复核")
    # The operator's observation is a final cross-check only. It must not
    # generate, rank or promote a candidate from an otherwise ambiguous fit.
    if follower_side:
        direction = 1 if follower_side == "left" else -1
        for measured, stats in observations:
            if measured.left_m * direction <= abs(measured.forward_m) or abs(measured.yaw_deg) > 15:
                raise ToolError(f"{stats}：与现场同向横排（{follower_side}）不符，前 {measured.forward_m:.3f} m，"
                                f"左 {measured.left_m:.3f} m，偏航 {measured.yaw_deg:.2f}°")
    report = dict(reference_id=reference, follower_id=follower, **_slot_details(slot),
                  position_delta_m=shift, yaw_delta_deg=angle, samples=measurements)
    return {reference: (0., 0., 0., 0.), follower: pose}, frames, report


async def _observe_release(manager, state):
    """Read only after braking. Never delay withdrawal, takeover or cancellation."""
    holder = state.get("mcp_observer", {})
    watch = holder.get("current")
    if not watch or not watch.brake_submitted:
        return False
    while (holder.get("current") is watch and manager._manual_hold_state is state
           and not state.get("hold_error") and not state.get("input") and not state.get("moving")
           and not state.get("formation_spec") and not state.get("pose_gap")
           and manager.motion_context_current(state["motion_tickets"])):
        now = time.monotonic()
        if now - watch.released_at > 2.:
            break
        if now - watch.released_at >= _MIN_BRAKE_OBSERVATION_S and watch.finish_review(now):
            return True
        await asyncio.sleep(.025)
    if holder.get("current") is watch and manager._manual_hold_state is state:
        state["mcp_unsettled"] = True
    return False


async def _drive(manager, state, axes, deadline):
    """Even if the GUI stalls, stop renewing input at the original deadline."""
    ids = tuple(state["robot_ids"])
    tickets = state["motion_tickets"]
    initial = dict(state["drive_packets"])
    try:
        while (remaining := deadline - time.monotonic()) > 0:
            if (manager._manual_hold_state is not state or not state.get("mcp_control")
                    or not manager.motion_context_current(tickets) or not manager.mcp_avoidance_ready(ids, state)
                    or not manager.manual_relative_slots(ids, state["reference_id"])
                    or state.get("pose_gap") or state.get("paused") or state.get("formation_spec")):
                raise ToolError("保持已变化，已停止移动请求")
            await manager._update_manual_hold_input(ids, axes, time.monotonic(), state, tickets)
            await asyncio.sleep(min(.05, remaining))
    finally:
        released = await manager._update_manual_hold_input(
            ids, (0., 0., 0.), time.monotonic(), state, tickets)
    if released is False or state.get("stop_failed"):
        raise ToolError("停车指令未完整提交，请现场确认设备状态。")
    if any(state["drive_packets"][r] <= initial[r] for r in ids):
        raise ToolError("限时窗口内未向两机完整提交移动指令，未自动重发")
    if not await _observe_release(manager, state):
        raise ToolError("限时输入已结束，未取得稳定的双机停车反馈")


async def _drive_distance(manager, state, travel, publish):
    """Observe both robots on the backend loop. Never use the GUI as a stop timer."""
    ids, tickets = travel.ids, state["motion_tickets"]
    initial = dict(state["drive_packets"])
    transforms = dict(state["calibration"][1])
    axes = (0., math.copysign(.06, travel.target) / _FORMATION_CRUISE_SPEED_MPS, 0.)
    active = False

    def counts():
        return {rid: state["drive_packets"][rid] - initial[rid] for rid in ids}

    async def release():
        return await manager._update_manual_hold_input(ids, (0., 0., 0.), time.monotonic(), state, tickets)

    try:
        while travel.phase != "completed":
            if travel.cancelled:
                raise asyncio.CancelledError
            if (manager._manual_hold_state is not state or not state.get("mcp_control")
                    or not manager.mcp_avoidance_ready(ids, state) or state.get("paused") or state.get("formation_spec")
                    or state["calibration"][1] != transforms
                    or not manager.manual_relative_slots(ids, travel.reference)):
                raise ToolError("保持、避障或校准已变化，定距移动已中止")
            poses = {r: estimate_ground_pose(transforms[r], (0., 0., 0.), state["latest_poses"][r])
                     for r in ids}
            now = time.monotonic()
            watch = state.get("mcp_observer", {}).get("current")
            supported = (watch.continuous_support(now) if watch is not None
                         and travel.phase == "settling" else None)
            travel.observe(poses, state["pose_times"], now,
                           stationary_feedback=watch is None or watch.stationary_feedback(now),
                           continuous_support_id=supported)
            if travel.phase == "completed" and watch is not None:
                watch.finish_review(now)
            if travel.phase == "driving":
                if now-travel.started > .25 and not all(counts().values()):
                    raise ToolError("未向两机完整提交移动指令")
                active = True
                await manager._update_manual_hold_input(ids, axes, now, state, tickets,
                                                        distance_origin=travel.origin)
            elif active:
                released = await release()
                active = False
                if released is False or state.get("stop_failed"):
                    raise ToolError("停车指令未完整提交，请现场确认设备状态。")
                if not all(counts().values()):
                    raise ToolError("没有两台设备的移动提交记录")
            publish(travel.report(counts()))
            if travel.phase != "completed":
                await asyncio.sleep(.025)
        return "，".join(f"{rid} {travel.measured[rid]['forward_m'] * 100:.1f} cm" for rid in ids)
    except asyncio.CancelledError:
        travel.phase, travel.reason = "cancelled", "已取消"
        raise
    except Exception as exc:
        travel.phase = "failed"
        travel.reason = str(exc) if isinstance(exc, ToolError) else "定距反馈异常"
        raise ToolError(travel.reason) from None
    finally:
        if active:
            await release()
        publish(travel.report(counts()))
        # The failed travel report preserves the sample that triggered the
        # stop. last_motion separately observes the body's subsequent recoil.
        if travel.phase == "failed" and not travel.cancelled:
            await _observe_release(manager, state)


class FleetControl:
    def __init__(self, window, *, on_task=None, allow_unverified_avoidance=None):
        self.window = window
        self._on_task = on_task
        self._allow_unverified_avoidance = allow_unverified_avoidance
        self.manager = window._manager
        self.panel = window._control_panel
        self.devices = window._list_panel
        self.pair = self.job = self.calibration = self.last_task = None
        self._last_calibration = self._blocked_alignment = None
        self._calibration_ids = None
        self._calibration_error = ""
        self._travel_report = None
        self._travel_run = None
        self._observation = self._last_motion = None
        self._motion_number = 0
        self.timer = QTimer(window)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._poll)
        self.panel._manual_hold_check.toggled.connect(self._hold_toggled)
        self.devices.selectionChanged.connect(self._selection_changed)

    def _selection_changed(self, ids):
        targets = self.calibration[0] if self.calibration else self.pair
        if targets and set(ids) != set(targets):
            self.stop()

    def _hold_toggled(self, checked):
        if not checked and self.pair:
            if self.job and self.job.done() and self.last_task["name"] == "start_hold":
                self._poll()  # The panel may observe a failed startup before our timer.
            self.take_over()

    def busy(self):
        return bool(self.pair or self.job)

    def _local_active(self):
        panel = self.panel
        return (QApplication.activeModalWidget() is not None or self.devices._recording is not None
                or panel._precision_future is not None or panel._pending_dance_resume is not None
                or (panel._mapping_dialog is not None and panel._mapping_dialog.isVisible())
                or any((panel._lx, panel._ly, panel._rx, panel._ry)))

    def ensure_idle(self):
        if not self.busy() and self.panel._manual_hold_check.isChecked():
            raise ToolError("本机正在保持相对位置。请先在主界面取消保持，原有点云校准会保留。")
        if (self.panel._mapping_dialog is not None and self.panel._mapping_dialog.isVisible()):
            raise ToolError("请先关闭本机点云窗口，再连接 MCP。")
        if (self.busy() or self._local_active() or self.panel._manual_hold_check.isChecked()
                or any(self.manager.motion_status(rid).owner != "idle" for rid in self.manager.robots)):
            raise ToolError("已有控制任务或打开的对话框，请先在本机确认")

    def _record(self, name, status, message=""):
        self.last_task = {"name": name, "status": status, "message": message}
        if name in _MOTIONS and self._observation is not None:
            self.last_task["motion_id"] = self._observation.number
            if status != "pending":
                self._observation.state["mcp_observer"].pop("current", None)
                self._last_motion = self._observation.report(status, message)
                self._observation = None
                if name == "drive_hold" and status == "ok":
                    samples = self._last_motion["robots"].values()
                    message = "限时输入已结束，未判定到位"
                    if all(item["feedback_updated"] for item in samples):
                        message += "，逐机里程计平移 " + " / ".join(
                            f'{math.hypot(item["forward_m"], item["left_m"])*100:.1f} cm'
                            for item in samples)
                    else:
                        message += "，缺少更新后的位姿"
                    self.last_task["message"] = self._last_motion["message"] = message
        if self._on_task and status not in ("pending", "requested"):
            report = (self._last_calibration[2] if name == "calibrate_pair" and status == "ok"
                      and self._last_calibration else None)
            if name in _MOTIONS and "motion_id" in self.last_task:
                report = self._last_motion
            self._on_task(name, status, message, report)
        return self.last_task

    def _watch(self, name, future):
        self.job = future
        self.timer.start()
        return self._record(name, "pending")

    def _submit_motion(self, observation, operation):
        holder = observation.state["mcp_observer"]
        holder["current"] = observation
        try:
            job = self.manager._submit(operation)
        except Exception:
            holder.pop("current", None)
            raise
        self._motion_number = observation.number
        self._observation = observation
        return self._watch(observation.name, job)

    def _calibration_problem(self, ids):
        # The GUI can still inspect the old alignment after a failed refresh.
        # Only a newly installed calibration (different identity) unlocks MCP.
        alignment = self.manager._manual_hold_calibration(ids)
        if ((alignment is not None and alignment is self._blocked_alignment)
                or (alignment is None and self._calibration_ids == set(ids))):
            return self._calibration_error
        return ""

    def _measurement(self, ids):
        if self._last_calibration is not None:
            alignment, stamp, report = self._last_calibration
            if alignment is not None and self.manager._manual_hold_calibration(ids) is alignment:
                return dict(report, age_s=round(time.monotonic() - stamp, 3))
        return None

    def _verify_start(self):
        ref, follower = self.pair
        ids = self.devices._selected_ids()
        state = self.manager._manual_hold_state
        slots = self.manager.manual_relative_slots(ids, ref)
        if not slots or not state or not state.get("mcp_control"):
            raise ToolError("保持启动时未获得新鲜双机位姿")
        if not self.manager.mcp_avoidance_ready(ids, state):
            raise ToolError("保持启动期间避障状态已变化，请在本机确认")
        report = self._measurement(ids)
        if report is None:
            return  # Operator supplied a new local calibration.
        expected = FormationSlot(**report["slot"])
        if ref != report["reference_id"]:
            # Invert the full planar transform when swapping leader/follower.
            expected = _relative_slot((expected.forward_m, expected.left_m), math.radians(expected.yaw_deg),
                                      (0., 0.), 0.)
        # A delayed UI poll must not miss a pose jump during the handshake.
        leader, other = [estimate_ground_pose(state["markers"][rid], (0., 0., 0.),
                                              state["initial_poses"][rid]) for rid in self.pair]
        initial = _relative_slot(leader, leader[2], other, other[2])
        for phase, observed in (("首帧", initial), ("当前位姿", slots[follower])):
            shift, angle = _slot_difference(expected, observed)
            if shift > .05 or angle > 2:
                self._blocked_alignment = state["calibration"]
                self._last_calibration = None
                self._calibration_error = (f"保持{phase}与点云校准不一致，位置差 {shift:.3f} m，"
                                           f"朝向差 {angle:.2f}°，请重新校准")
                raise ToolError(self._calibration_error)

    def _poll(self):
        if self.job is None or not self.job.done():
            return
        name = self.last_task["name"]
        try:
            result = self.job.result()
            if name == "calibrate_pair":
                pair, tickets, original = self.calibration
                transforms, frames, report = result
                if (self._local_active() or self.panel._manual_hold_check.isChecked()
                        or self.manager._manual_hold_calibration(pair) is not original
                        or not self.manager.motion_context_current(tickets)
                        or not self.manager.set_ground_alignment(
                            pair[0], transforms, frames, connections={r: t.connection for r, t in tickets.items()})):
                    raise ToolError("设备或控制任务已变化，未应用校准")
                self._last_calibration = self.manager._manual_hold_calibration(pair), time.monotonic(), report
                self._blocked_alignment = None
                self._calibration_error = ""
            if name == "start_hold":
                self._verify_start()
            if self._observation is not None and self._observation.state.get("hold_error"):
                raise ToolError(_hold_failure(self._observation.state))
            if name in _FORMATIONS:
                state = self._observation.state
                if self.manager._manual_hold_state is state and state["formation_spec"] is not None:
                    return
                if state["formation_result"] != "aligned":
                    raise ToolError(_FORMATION_FAILURES.get(
                        state["formation_result"], "排布未完成，请检查设备和站位"))
            message = result if name == "drive_distance" else ""
            if name in _FORMATIONS and not self._observation.sticks:
                message = "已在目标容差内，两机反馈稳定，未发送非零运动指令"
            self._record(name, "ok", message)
        except Exception as exc:
            message = str(exc) if isinstance(exc, ToolError) else "任务失败，请检查应用日志"
            if name == "calibrate_pair":
                self._calibration_error = message + "。MCP 已停用旧校准，请重新校准"
            self._record(name, "failed", message)
        self.job = self.calibration = None
        self.timer.stop()
        if name == "start_hold" and self.last_task["status"] == "failed":
            self.pair = None
            self.panel._on_manual_hold_failed("manual", self.last_task["message"])

    def take_over(self):
        """Local joystick or layout input takes ownership of the existing hold."""
        if self._observation and self.job is not None and self.job.done():
            # A client may stop after the backend finishes, before Qt polls.
            # Preserve the result of that motion; never apply a pending calibration here.
            self._poll()
        if self.job is not None:
            if self.calibration:
                self._calibration_error = "校准已取消，MCP 已停用旧校准，请重新校准"
            name = self.last_task["name"]
            failure = None
            if self._observation is not None:
                state = self._observation.state
                if state.get("hold_error"):
                    failure = _hold_failure(state)
                elif name in _FORMATIONS and self.job.done() and state.get("formation_spec") is not None:
                    failure = _FORMATION_FAILURES.get(state.get("formation_result"))
            if name == "drive_distance" and not self.job.done():
                # Stop may revoke the hold before asyncio delivers cancellation.
                # A stop during read-only review must preserve an earlier fault.
                self._travel_run.cancelled = True
                if self._travel_report["phase"] == "failed":
                    failure = failure or self._travel_report["reason"]
                    self._travel_run = None
                elif failure:
                    self._travel_run = None
                    self._travel_report = dict(self._travel_report, phase="failed", reason=failure)
                else:
                    self._travel_report = dict(self._travel_report, phase="cancelled", reason="已取消")
            if failure:
                self._record(name, "failed", failure)
            else:
                self._record(name, "cancelled")
            self.job.cancel()
            self.job = self.calibration = None
            self.timer.stop()
        if self.pair:
            self.pair = None
            if self.last_task["status"] not in ("failed", "cancelled"):
                self._record("start_hold", "ended", "已退出 MCP 保持")

    def stop(self):
        owned = bool(self.pair)
        self.take_over()
        if owned:
            self.panel._manual_hold_check.setChecked(False)
        return self._record("stop", "requested", "已撤销 MCP 任务，需现场确认停稳")

    def _hold(self, ids):
        ref, follower = self.pair
        state = self.manager._manual_hold_state
        if self.panel._manual_hold_future is not None:
            return "starting", state, None
        if (not state or not state.get("mcp_control") or state["reference_id"] != ref
                or set(ids) != set(self.pair) or not self.panel._manual_hold_check.isChecked()
                or not self.manager.motion_context_current(state["motion_tickets"])):
            return "blocked", state, None
        slots = self.manager.manual_relative_slots(ids, ref)
        if not slots or state.get("pose_gap"):
            return "reacquiring", state, None
        slot = slots[follower]
        if self.job:
            activity = {"drive_hold": "driving", "drive_distance": "driving", "start_hold": "starting"}
            return activity.get(self.last_task["name"], "adjusting"), state, slot
        if (_clearance_error(slot) or self._local_active() or state.get("formation_spec") or state.get("paused")
                or state.get("stop_failed") or state.get("hold_error") or state.get("mcp_unsettled")
                or state.get("input") or state.get("moving") or not self.manager.mcp_avoidance_ready(ids, state)
                or any(r.needs_recovery for r in state["robots"])
                or any(pub.channel.readyState != "open" for pub in state["pubs"].values())
                or self._calibration_problem(ids)):
            return "blocked", state, slot
        return "ready", state, slot

    def _status(self):
        manager = self.manager
        robots = []
        for robot in self.devices.get_ordered_robot_infos():
            avoidance = manager.avoidance_state(robot.id)
            robots.append(dict(id=robot.id, name=robot.name, robot_type=robot.robot_type,
                               status=robot.status, battery=robot.battery,
                               avoidance=dict(status=avoidance.status, actual=avoidance.actual),
                               motion_owner=manager.motion_status(robot.id).owner))
        selected = self.devices._selected_ids()
        hold = "local" if self.panel._manual_hold_check.isChecked() else "off"
        problem = self._calibration_problem(selected)
        status = dict(robots=robots, selected_ids=selected, server_version=SERVER_VERSION,
                      presets=[cfg.get("name") for cfg in self.window._config.get_saved_configs()],
                      calibrated=not problem and manager.can_hold_manual_relative_position(selected),
                      calibration=self._measurement(selected), calibration_error=problem,
                      driving=bool(self.job and self.last_task["name"] in ("drive_hold", "drive_distance")),
                      travel=self._travel_report,
                      last_motion=(self._observation.report("pending", "") if self._observation
                                   else self._last_motion),
                      last_task=self.last_task)
        if self.pair:
            ref, follower = self.pair
            hold, state, slot = self._hold(selected)
            status.update(reference_id=ref, follower_id=follower, slot=None)
            if slot is not None:
                status.update(_slot_details(slot))
                if reason := _clearance_error(slot):
                    status["hold_error"] = reason
            if state and state.get("mcp_control") and set(state["robot_ids"]) == set(self.pair):
                if state.get("mcp_unsettled"):
                    status["hold_error"] = _UNSETTLED
                times = dict(state["pose_times"])
                now = manager._loop.time()
                status.update(pose_age_s={rid: round(now - times[rid], 3) for rid in self.pair},
                              drive_packets=dict(state["drive_packets"]),
                              pose_skew_s=round(abs(times[ref] - times[follower]), 3))
        status["hold"] = hold
        return status

    def _connect(self, name):
        config = next((c for c in self.window._config.get_saved_configs() if c.get("name") == name), {})
        entries = config.get("robots")
        if not entries or any(dev.get("robot_type") not in (ROBOT_TYPE_GO2, ROBOT_TYPE_G1)
                              or not (dev.get("ip") or dev.get("sn")) for dev in entries):
            raise ToolError("未找到有效的 Go2 / G1 配置")
        # Check the complete preset before initiating even the first connection.
        plan = []
        seen = set()
        for dev in entries:
            matches = [r for r in self.manager.robots.values()
                       if (r.ip and r.ip == dev.get("ip")) or (r.sn and r.sn == dev.get("sn"))]
            robot = matches[0] if matches else None
            keys = {(k, dev[k]) for k in ("ip", "sn") if dev.get(k)}
            if robot:
                if len(matches) != 1 or robot.robot_type != dev["robot_type"] or (
                        robot.sn and dev.get("sn") and robot.sn != dev["sn"]):
                    raise ToolError("配置与设备列表冲突，请在本机核对")
                keys.add(("id", robot.id))
            if keys & seen:
                raise ToolError("配置中包含重复的设备，请在本机核对")
            seen.update(keys)
            plan.append((robot, dev))
        ids = []
        for robot, dev in plan:
            if robot:
                if robot.status in (STATUS_DISCONNECTED, STATUS_ERROR):
                    self.manager.reconnect_robot(robot.id)
                ids.append(robot.id)
            else:
                ids.append(self.manager.add_robot(
                    name=dev.get("name") or "?", robot_type=dev["robot_type"],
                    ip=dev.get("ip") or None, sn=dev.get("sn") or None,
                    token=dev.get("token", ""), aes_128_key=dev.get("aes_128_key", "")))
        return {"robot_ids": ids}

    def dispatch(self, name, args):
        if not validate(name, args):
            raise ToolError("机群工具参数无效")
        if name == "stop":
            return self.stop()
        self._poll()
        if name == "fleet_status":
            return self._status()
        if name == "connect_preset":
            self.ensure_idle()
            return self._connect(args["name_in_app"])
        if name not in {"select_pair", "refresh_avoidance", "calibrate_pair",
                        "start_hold", "drive_hold", "drive_distance", "adjust_formation", "straighten_pair"}:
            raise ToolError("未知机群工具")
        pair = ref, follower = args["reference_id"], args["follower_id"]
        manager, panel = self.manager, self.panel
        a, b = map(manager.get_robot, pair)
        if (not all(r and r.is_go2 and r.status == STATUS_CONNECTED and r.conn for r in (a, b))
                or a.conn is b.conn or (a.ip and a.ip == b.ip) or (a.sn and a.sn == b.sn)):
            raise ToolError("需要两台不同且已连接的 Go2")
        if name == "select_pair":
            self.ensure_idle()
            with QSignalBlocker(self.devices._list):
                for rid, item in self.devices._item_map.items():
                    item.setSelected(rid in pair)
            self.devices._on_selection_changed()
            return {"selected_ids": self.devices._selected_ids()}
        ids = self.devices._selected_ids()
        if set(ids) != set(pair):
            raise ToolError("请先选中指定双机")
        if name == "refresh_avoidance":
            for rid in ids:
                manager.refresh_avoidance(rid)
            return {"status": "requested"}
        if name in {"calibrate_pair", "start_hold"}:
            self.ensure_idle()
            if name == "calibrate_pair":
                tickets = manager.capture_motion_context(pair)
                original = manager._manual_hold_calibration(ids)
                self.calibration = pair, tickets, original
                self._calibration_ids = set(ids)
                if original is not None:
                    self._blocked_alignment = original
                    self._last_calibration = None
                self._calibration_error = "双机校准中，MCP 已停用旧校准"
                return self._watch(name, manager._submit(_calibrate(
                    manager, pair, tickets, args.get("follower_side"), args.get("capture_ms"))))
            if problem := self._calibration_problem(ids):
                raise ToolError(problem)
            if not manager.can_hold_manual_relative_position(ids):
                raise ToolError("请先校准当前双机")
            # Only an opt-in at hold creation can relax the read-back check.
            # The exact pair object expires on stop, takeover or a new hold,
            # even when the same two robot IDs are selected again.
            allowed = self._allow_unverified_avoidance
            grant = None
            if callable(allowed) and allowed() is True:
                def grant():
                    return self.pair is pair and allowed() is True
            elif not manager.mcp_avoidance_ready(ids):
                raise ToolError(_AVOIDANCE_REQUIRED)
            panel._input_context = None
            panel._manual_hold_future = manager.start_manual_relative_position_hold(
                ids, ref, mcp_control=True, mcp_avoidance_grant=grant)
            self.pair = pair
            with QSignalBlocker(panel._manual_hold_check):
                panel._manual_hold_check.setChecked(True)
            panel._update_manual_hold_controls()
            panel._manual_hold_status.setText(tr("MCP 正在等待双机位姿…"))
            return self._watch(name, panel._manual_hold_future)

        if pair != self.pair:
            raise ToolError("需要由 MCP 保持的同一对设备")
        if not manager.mcp_avoidance_ready(ids, manager._manual_hold_state):
            raise ToolError(_AVOIDANCE_REQUIRED)
        mode, state, current = self._hold(ids)
        if state and state.get("mcp_unsettled"):
            raise ToolError(_UNSETTLED)
        if reason := _clearance_error(current):
            raise ToolError(reason)
        if mode != "ready":
            raise ToolError("需要空闲且就绪的 MCP 保持")
        try:
            observation = _MotionObservation(state, name, self._motion_number + 1)
        except (LookupError, ValueError, TypeError, ArithmeticError):
            raise ToolError("未取得有效的双机起始位姿") from None
        if name == "drive_distance":
            travel = PairTravel(state["robot_ids"], ref, args["forward_m"], time.monotonic(),
                                min_brake_observation_s=_MIN_BRAKE_OBSERVATION_S)
            self._travel_run = travel
            motion_id = observation.number

            def publish(report):
                if self._travel_run is travel:
                    report["motion_id"] = motion_id
                    self._travel_report = (dict(report, phase="cancelled", reason="已取消")
                                           if travel.cancelled else report)

            publish(travel.report(dict.fromkeys(pair, 0)))
            return self._submit_motion(observation, _drive_distance(manager, state, travel, publish))
        if name == "drive_hold":
            x, y = args["forward_mps"], args["left_mps"]
            if not 0 < math.hypot(x, y) <= .12:
                raise ToolError("合速度须大于 0 且不超过 0.12 m/s")
            axes = -y / _FORMATION_CRUISE_SPEED_MPS, x / _FORMATION_CRUISE_SPEED_MPS, 0.
            deadline = time.monotonic() + args["duration_ms"] / 1000
            return self._submit_motion(observation, _drive(manager, state, axes, deadline))
        if name == "straighten_pair":
            if abs(current.yaw_deg) > 10:
                raise ToolError("摆正要求偏航差不超过 10°")
            spec = dict(mode="straighten", disable_avoidance=False)
        else:
            x, y, yaw = args["forward_m"], args["left_m"], args["yaw_deg"]
            shift, angle = _slot_difference(FormationSlot(x, y, yaw), current)
            if shift > .20 + 1e-9 or angle > 10:
                raise ToolError("调整上限 20 cm、10°")
            if (min(math.hypot(x, y), math.hypot(current.forward_m, current.left_m)) < DEFAULT_SPACING_M
                    and not compact_path_ok((0., 0., 0.), slot_pose(current), (x, y, math.radians(yaw)))):
                raise ToolError("近距只允许同侧横排调整，目标侧距至少 40 cm，偏航时需增加间距")
            spec = dict(mode="layout", slots={ref: (0., 0., 0.), follower: (x, y, yaw)},
                        disable_avoidance=False)
        # Bind to this exact hold. start_manual_formation would start a new hold
        # if the original one ended between the pose check and submission.
        return self._submit_motion(observation, manager._apply_manual_formation_async(
            state, manager._bind_formation(ids, spec)))
