"""Per-device movement ownership and Go2 avoidance readback. No movement is issued here."""
from __future__ import annotations

import math
import time

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import (
    QAbstractItemView, QFrame, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMessageBox,
    QPushButton, QScrollArea, QTableWidget, QTableWidgetItem, QVBoxLayout,
)

from i18n import tr


_OWNERS = {"idle": "空闲", "manual": "手动", "formation": "编队", "precision": "精细移动",
           "calibration": "移动校准", "navigation": "导航", "choreography": "编排",
           "stopping": "已请求停止"}


def _readback(state):
    if state is None:
        return tr("未知")
    if state.status == "unsupported":
        return tr("不支持")
    if state.status == "pending":
        return tr("等待读回")
    if state.status == "error":
        # A timeout can occur on the switch request or the subsequent read.
        # Neither tells us whether the requested value took effect.
        detail = getattr(state, "detail", "")
        if getattr(state, "timed_out", False) or (isinstance(detail, str) and
                ("timeout" in detail.lower() or "timed out" in detail.lower())):
            return tr("未知（超时）")
    if state.status in ("verified", "mismatch") and type(state.actual) is bool:
        actual = tr("已开启") if state.actual else tr("已关闭")
        return (tr("{actual}（请求未生效）", actual=actual)
                if state.status == "mismatch" else actual)
    return tr("未知")


def _readback_time(state, now):
    at = getattr(state, "read_at", None)
    if (getattr(state,"status",None) not in ("verified","mismatch")
            or type(getattr(state,"actual",None)) is not bool
            or type(at) not in (int,float) or not 0<=at<=now or not math.isfinite(at)):
        return "—",""
    return (tr("{age:.1f} 秒前",age=now-at),
            tr("本机单调时钟 {at:.3f} s（非设备时刻）",at=at))


class Go2SafetyPanel(QGroupBox):
    """Refresh from the manager's current snapshots, never from a signal's old payload."""

    def __init__(self, manager, parent=None):
        super().__init__(tr("设备控制与避障状态"), parent)
        self._manager = manager
        self._ids = ()
        self._last_rows = None
        layout = QVBoxLayout(self)
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(
            [tr(k) for k in ("设备", "当前控制", "避障回读", "上次请求", "回读时间")])
        self.table.verticalHeader().hide()
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        header.setStretchLastSection(True)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        self.table.setWordWrap(False)
        self.table.setTextElideMode(Qt.TextElideMode.ElideMiddle)
        layout.addWidget(self.table)
        self.motion_detail = QLabel()
        self.motion_detail.setTextFormat(Qt.TextFormat.PlainText)
        self.motion_detail.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.motion_detail.setWordWrap(True)
        self._detail_view = QScrollArea()
        self._detail_view.setFrameShape(QFrame.Shape.NoFrame)
        self._detail_view.setWidgetResizable(True)
        self._detail_view.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._detail_view.setWidget(self.motion_detail)
        layout.addWidget(self._detail_view)
        row = QHBoxLayout()
        row.addWidget(QLabel(tr("所选 Go2")))
        self.enable_button = QPushButton(tr("开启避障"))
        self.disable_button = QPushButton(tr("关闭避障…"))
        self.refresh_button = QPushButton(tr("刷新设备回读"))
        self.enable_button.clicked.connect(lambda: self._request(True))
        self.disable_button.clicked.connect(lambda: self._request(False))
        self.refresh_button.clicked.connect(self._refresh_devices)
        row.addWidget(self.enable_button)
        row.addWidget(self.disable_button)
        row.addWidget(self.refresh_button)
        row.addStretch()
        layout.addLayout(row)
        self.notice = QLabel(tr("避障以本次连接的回读为准。空闲不代表已停稳或可以自主出发。"))
        self.notice.setTextFormat(Qt.TextFormat.PlainText)
        self.notice.setWordWrap(True)
        layout.addWidget(self.notice)

        for name in ("avoidance_changed", "robot_status_changed", "robot_removed"):
            signal = getattr(manager, name, None)
            if signal is not None:
                signal.connect(self._on_changed)
        self._poll = QTimer(self)
        self._poll.setInterval(350)
        self._poll.timeout.connect(self.refresh)  # read-only ownership snapshots; never a command timer
        self.set_selection(())

    def _on_changed(self, robot_id, *_):
        if robot_id in self._ids:
            self.refresh()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        # Keep the read-back near the name on large screens. On narrow ones,
        # elide long names before any of the status fields.
        em = self.table.fontMetrics().height()
        width = max(3 * em, min(7 * em, self.width() // 8))
        self.table.horizontalHeader().setMinimumSectionSize(width)
        self.table.setColumnWidth(0, width + em)
        self._size_details()

    def _size_details(self):
        # Keep controls in reach even with many distinct stop reasons.
        height = self.motion_detail.heightForWidth(self.table.width())
        self._detail_view.setFixedHeight(max(0, min(height, self.motion_detail.fontMetrics().height() * 3)))

    def showEvent(self, event):
        super().showEvent(event)
        if self._ids:
            self.refresh()
            self._poll.start()

    def hideEvent(self, event):
        self._poll.stop()
        super().hideEvent(event)

    def set_selection(self, ids):
        self._ids = tuple(dict.fromkeys(ids))
        self.setVisible(bool(self._ids))
        self.refresh()

    def _eligible(self):
        if not callable(getattr(self._manager, 'set_avoidance', None)):
            return {}
        eligible = {}
        for rid in self._ids:
            robot = self._manager.get_robot(rid)
            if robot is None or not robot.is_go2 or robot.status != 'connected' or robot.conn is None:
                continue
            state = self._manager.avoidance_state(rid)
            if state.status != 'unsupported':
                eligible[rid] = robot
        return eligible

    def _request(self, enabled):
        selected = self._eligible()
        if not selected:
            return
        epoch = lambda rid: getattr(self._manager.avoidance_state(rid), "connection_epoch", None)
        connections = {rid: (robot.conn, epoch(rid)) for rid, robot in selected.items()}
        if not enabled:
            names = '、'.join(robot.name for robot in selected.values())
            if QMessageBox.question(self, tr("关闭避障"), tr("关闭 {names} 的设备避障？这不会关闭急停或地面保护。",
                                    names=names), QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                    QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
                return
        # Confirmation is modal: selection or connections may have changed since it opened.
        for rid, robot in self._eligible().items():
            if (rid in connections and robot.conn is connections[rid][0]
                    and epoch(rid) == connections[rid][1] and robot is selected[rid]):
                self._manager.set_avoidance(rid, enabled)
        self.refresh()

    def _refresh_devices(self):
        refresh = getattr(self._manager, 'refresh_avoidance', None)
        if callable(refresh):
            for rid in self._eligible():
                refresh(rid)
        self.refresh()

    def refresh(self):
        rows = []
        details = {}
        now = time.monotonic()
        for rid in self._ids:
            robot = self._manager.get_robot(rid)
            if robot is None:
                rows.append((rid, tr("离线"), tr("离线"), '—', '—', '', ''))
                continue
            connected = robot.status == 'connected' and robot.conn is not None
            status_fn = getattr(self._manager, 'motion_status', None)
            status = status_fn(rid) if callable(status_fn) else None
            owner = getattr(status, 'owner', None)
            reason = getattr(status, 'reason', '')
            if (connected or owner == "idle") and isinstance(reason, str) and reason.strip():
                # The motion manager keeps the last reason after releasing
                # ownership. An active owner can instead report progress.
                label = ("上次停止原因" if owner == "idle" else
                         "本次停止原因" if owner == "stopping" else "当前状态")
                details.setdefault((tr(label), tr(reason)), []).append(robot.name)
            state_fn = getattr(self._manager, 'avoidance_state', None)
            state = state_fn(rid) if callable(state_fn) and robot.is_go2 and connected else None
            requested = getattr(state, 'requested', None)
            req = (tr("请求开启") if requested else tr("请求关闭")) if type(requested) is bool else '—'
            actual = (tr("不支持") if not robot.is_go2 else
                      _readback(state) if connected else tr("离线"))
            detail = getattr(state, 'detail', '')
            age, clock_detail = _readback_time(state, now)
            control = tr(_OWNERS.get(owner, "未知")) if connected else tr("离线")
            rows.append((robot.name, control, actual, req,
                         age, detail if isinstance(detail, str) else '', clock_detail))
        summary = "\n".join(
            tr("{status}（{names}）  {reason}", status=label, names=tr("、").join(names), reason=reason)
            for (label, reason), names in details.items())
        if self.motion_detail.text() != summary:
            self.motion_detail.setText(summary)
            self._size_details()
            self._detail_view.verticalScrollBar().setValue(0)
        self._detail_view.setVisible(bool(summary))
        if rows != self._last_rows:
            self.table.setRowCount(len(rows))
            self.table.setMaximumHeight(
                self.table.horizontalHeader().height() + 2 * self.table.frameWidth()
                + min(3, len(rows)) * self.table.verticalHeader().defaultSectionSize())
            for index, row in enumerate(rows):
                for column, value in enumerate(row[:5]):
                    note = row[5] if column == 2 else (row[6] if column == 4 else "")
                    item = self.table.item(index, column)
                    if item is None:
                        item = QTableWidgetItem()
                        if column == 2:
                            font = item.font()
                            font.setBold(True)
                            item.setFont(font)
                        self.table.setItem(index, column, item)
                    item.setText(value)
                    item.setToolTip(note or value)
            self._last_rows = rows
        enabled = bool(self._eligible())
        self.enable_button.setEnabled(enabled)
        self.disable_button.setEnabled(enabled)
        self.refresh_button.setEnabled(enabled and callable(getattr(self._manager, 'refresh_avoidance', None)))
