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
    _FORMATION_CRUISE_SPEED_MPS,
    _FORMATION_MIN_CENTER_CLEARANCE_M,
    ROBOT_TYPE_G1,
    ROBOT_TYPE_GO2,
    STATUS_CONNECTED,
    STATUS_DISCONNECTED,
    STATUS_ERROR,
)
from fleet_mcp import ToolError, validate
from i18n import tr
from lidar_mapping import PointCloudMap, estimate_planar_preview, transform_points


async def _calibrate(manager, pair, tickets):
    """Use two disjoint stationary windows and the unattended, reciprocal solver only."""
    reference, follower = pair
    frames, centers, headings = {}, {}, {}

    async def sample(rid):
        cloud = PointCloudMap.full_resolution()
        start = time.monotonic()
        count = 0
        unstable = False

        def collect(points, meta):
            nonlocal count, unstable
            if (meta.connection is not tickets[rid].connection
                    or meta.frame_id not in {"odom", "world", "map"}
                    or (meta.captured_monotonic is not None and meta.captured_monotonic < start)
                    or meta.robot_center is None):
                return
            center = meta.robot_center
            if not all(math.isfinite(v) for v in center):
                return
            if (frames.setdefault(rid, meta.frame_id) != meta.frame_id
                    or math.dist(centers.setdefault(rid, center)[:2], center[:2]) > .02):
                unstable = True
                return
            if meta.pose is not None:
                yaw = meta.pose[3]
                if not math.isfinite(yaw) or abs(math.remainder(
                        yaw - headings.setdefault(rid, yaw), math.tau)) > math.radians(1.5):
                    unstable = True
                    return
            cloud.add_frame(points)
            count += 1

        await manager._attach_lidar_preview(rid, collect)
        try:
            deadline = time.monotonic() + _AUTO_CORRECTION_CAPTURE_S
            while count < _AUTO_CORRECTION_MIN_FRAMES or cloud.point_count < _AUTO_CORRECTION_MIN_POINTS:
                if unstable or time.monotonic() >= deadline:
                    raise ToolError("缺少稳定的新点云，请保持双机静止并确认雷达定位正常")
                if not manager.motion_context_current(tickets):
                    raise ToolError("设备或控制任务已变化")
                await asyncio.sleep(.05)
            if unstable:
                raise ToolError("采集时设备移动或坐标系已变化")
            return cloud.recent_points()
        finally:
            await manager._detach_lidar_preview(rid, collect)

    previous = None
    for _ in range(2):
        target = await sample(reference)
        source = await sample(follower)
        preview = await asyncio.to_thread(
            estimate_planar_preview, robot_centers=(centers[follower], centers[reference]),
            recent_points=(source, target))
        if not preview.reciprocal or preview.provisional or len(preview.poses) != 1:
            raise ToolError("新增点云未通过双向唯一性校验")
        pose = preview.poses[0]
        if not all(math.isfinite(v) for v in pose):
            raise ToolError("配准结果无效")
        position = transform_points([centers[follower]], pose)[0, :2]
        if previous is not None and (
                math.dist(position, previous[0]) > .03
                or abs(math.remainder(pose[3] - previous[1], math.tau)) > math.radians(1.5)):
            raise ToolError("两次独立配准结果不一致")
        previous = position, pose[3]
    return {reference: (0., 0., 0., 0.), follower: pose}, frames


async def _drive(manager, state, axes, deadline):
    """Even if the GUI stalls, stop renewing input at the original deadline."""
    ids = tuple(state["robot_ids"])
    tickets = state["motion_tickets"]
    try:
        while (remaining := deadline - time.monotonic()) > 0:
            if (manager._manual_hold_state is not state or not manager.motion_context_current(tickets)
                    or state.get("pose_gap") or state.get("formation_spec")):
                raise ToolError("保持已变化，已停止移动请求")
            await manager._update_manual_hold_input(ids, axes, time.monotonic(), state, tickets)
            await asyncio.sleep(min(.05, remaining))
    finally:
        await manager._update_manual_hold_input(ids, (0., 0., 0.), time.monotonic(), state, tickets)


class FleetControl:
    def __init__(self, window):
        self.window = window
        self.manager = window._manager
        self.panel = window._control_panel
        self.devices = window._list_panel
        self.pair = self.job = self.calibration = self.last_task = None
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
        if (self.busy() or self._local_active() or self.panel._manual_hold_check.isChecked()
                or any(self.manager.motion_status(rid).owner != "idle" for rid in self.manager.robots)):
            raise ToolError("已有控制任务或打开的对话框，请先在本机确认")

    def _record(self, name, status, message=""):
        self.last_task = {"name": name, "status": status, "message": message}
        return self.last_task

    def _watch(self, name, future):
        self.job = future
        self.timer.start()
        return self._record(name, "pending")

    def _poll(self):
        if self.job is None or not self.job.done():
            return
        name = self.last_task["name"]
        try:
            result = self.job.result()
            if name == "calibrate_pair":
                pair, tickets = self.calibration
                if (self._local_active() or self.panel._manual_hold_check.isChecked()
                        or not self.manager.motion_context_current(tickets)
                        or not self.manager.set_ground_alignment(
                            pair[0], *result, connections={r: t.connection for r, t in tickets.items()})):
                    raise ToolError("设备或控制任务已变化，未应用校准")
            if name == "adjust_formation":
                state = self.manager._manual_hold_state
                if state and state["formation_spec"] is not None:
                    return
                if not state or state["formation_result"] != "aligned":
                    raise ToolError("排布未完成，请检查设备和站位")
            self._record(name, "ok")
        except Exception as exc:
            message = str(exc) if isinstance(exc, ToolError) else "任务失败，请检查应用日志"
            self._record(name, "failed", message)
        self.job = self.calibration = None
        self.timer.stop()
        if name == "start_hold" and self.last_task["status"] == "failed":
            self.pair = None
            self.panel._on_manual_hold_failed("manual", self.last_task["message"])

    def take_over(self):
        """Local joystick or layout input takes ownership of the existing hold."""
        if self.job is not None:
            self._record(self.last_task["name"], "cancelled")
            self.job.cancel()
            self.job = self.calibration = None
            self.timer.stop()
        if self.pair:
            self.pair = None
            self._record("start_hold", "ended", "已退出 MCP 保持")

    def stop(self):
        owned = bool(self.pair)
        self.take_over()
        if owned:
            self.panel._manual_hold_check.setChecked(False)
        return self._record("stop", "requested", "已撤销 MCP 任务，需现场确认停稳")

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
        status = dict(robots=robots, selected_ids=selected,
                      presets=[cfg.get("name") for cfg in self.window._config.get_saved_configs()],
                      calibrated=manager.can_hold_manual_relative_position(selected),
                      driving=bool(self.job and self.last_task["name"] == "drive_hold"),
                      last_task=self.last_task)
        if self.pair:
            ref, follower = self.pair
            slots = manager.manual_relative_slots(selected, ref)
            status.update(reference_id=ref, follower_id=follower,
                          slot=asdict(slots[follower]) if slots else None)
            state = manager._manual_hold_state
            ready = (slots and self.panel._manual_hold_future is None and state
                     and manager.motion_context_current(state["motion_tickets"]))
            hold = "ready" if ready else "starting"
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
                        "start_hold", "drive_hold", "adjust_formation"}:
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
                self.calibration = pair, tickets
                return self._watch(name, manager._submit(_calibrate(manager, pair, tickets)))
            if not manager.can_hold_manual_relative_position(ids):
                raise ToolError("请先校准当前双机")
            panel._input_context = None
            panel._manual_hold_future = manager.start_manual_relative_position_hold(ids, ref)
            self.pair = pair
            with QSignalBlocker(panel._manual_hold_check):
                panel._manual_hold_check.setChecked(True)
            panel._update_manual_hold_controls()
            panel._manual_hold_status.setText(tr("MCP 正在等待双机位姿…"))
            return self._watch(name, panel._manual_hold_future)

        state = manager._manual_hold_state
        slots = manager.manual_relative_slots(ids, ref)
        if (pair != self.pair or self.job or self._local_active() or panel._manual_hold_future is not None
                or not slots or not state or state.get("formation_spec")
                or not manager.motion_context_current(state["motion_tickets"])):
            raise ToolError("需要空闲且就绪的 MCP 保持")
        if name == "drive_hold":
            x, y = args["forward_mps"], args["left_mps"]
            if not 0 < math.hypot(x, y) <= .12:
                raise ToolError("合速度须大于 0 且不超过 0.12 m/s")
            axes = -y / _FORMATION_CRUISE_SPEED_MPS, x / _FORMATION_CRUISE_SPEED_MPS, 0.
            deadline = time.monotonic() + args["duration_ms"] / 1000
            return self._watch(name, manager._submit(_drive(manager, state, axes, deadline)))
        x, y, yaw = args["forward_m"], args["left_m"], args["yaw_deg"]
        current = slots[follower]
        if (math.hypot(x, y) < _FORMATION_MIN_CENTER_CLEARANCE_M
                or math.hypot(x - current.forward_m, y - current.left_m) > .20 + 1e-9
                or abs(math.remainder(yaw - current.yaw_deg, 360)) > 10):
            raise ToolError("调整上限 20 cm、10°，且目标间距至少 80 cm")
        # Bind to this exact hold. start_manual_formation would start a new hold
        # if the original one ended between the pose check and submission.
        spec = dict(mode="layout", slots={ref: (0., 0., 0.), follower: (x, y, yaw)},
                    disable_avoidance=False)
        return self._watch(name, manager._submit(manager._apply_manual_formation_async(state, spec)))
