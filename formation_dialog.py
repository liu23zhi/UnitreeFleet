"""Computer-side formation layout editor for manual Go2 alignment."""
from __future__ import annotations

import logging
import math

from PyQt6.QtCore import QLineF, QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import (
    QComboBox, QDialog, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
    QMessageBox, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

from formation_layout import (
    CLOSE_SPEED_MPS,
    CLOSE_YAW_RATE,
    COLUMN_ORBIT_SPEED_MPS,
    DEFAULT_SPACING_M,
    MAX_LAYOUT_OFFSET_M,
    MIN_CENTER_CLEARANCE_M,
    PRESET_COLUMN,
    PRESET_GRID,
    PRESET_ROW,
    ROW_YAW_LIMIT_DEG,
    FormationSlot,
    compact_path_ok,
    layout_clearance_ok,
    normalize_slots,
    plan_column_transition,
    preset_slots,
    slot_pose,
)
from i18n import tr

logger = logging.getLogger("unitree.ui")

_CM_PER_M = 100
_MIN_ROW_CM = round(MIN_CENTER_CLEARANCE_M * _CM_PER_M)
_DEFAULT_CM = round(DEFAULT_SPACING_M * _CM_PER_M)
_MAX_OFFSET_CM = round(MAX_LAYOUT_OFFSET_M * _CM_PER_M)

_PRESET_LABELS = (
    (PRESET_ROW, "横排（左右）"),
    (PRESET_COLUMN, "纵列（前后）"),
    (PRESET_GRID, "方阵（行列）"),
)


def _column_summary(plan):
    start = plan.path[0]
    return tr(
        "当前中心距 {distance:.1f} cm   ·   朝向差 {yaw:.1f}°   ·   预计行程 {travel:.0f} cm\n"
        "先沿原侧外移至横向间距 {opening:.0f} cm，停稳复核后沿虚线绕行入列。",
        distance=math.hypot(start.forward_m, start.left_m) * _CM_PER_M,
        yaw=abs(start.yaw_deg),
        travel=plan.length_m * _CM_PER_M,
        opening=abs(plan.opening.left_m) * _CM_PER_M)


def _position_text(slot):
    axes = ((slot.forward_m, "前方 {n:.1f} cm", "后方 {n:.1f} cm"),
            (slot.left_m, "左侧 {n:.1f} cm", "右侧 {n:.1f} cm"))
    return tr("、").join(tr(positive if value > 0 else negative, n=abs(value) * _CM_PER_M)
                        for value, positive, negative in axes if round(value * _CM_PER_M, 1))


def _adjustment_readback(state):
    if state.status == "mismatch" and type(state.actual) is bool:
        return tr("开启（与请求不符，未核验）") if state.actual else tr("已关闭（与请求不符）")
    if state.status == "verified" and type(state.actual) is bool:
        return tr("已开启") if state.actual else tr("已关闭")
    if state.status == "error" and state.timed_out:
        return tr("未知（超时）")
    if state.status == "pending":
        return tr("未知（等待读回）")
    if state.status == "unsupported":
        return tr("未知（不支持回读）")
    return tr("未知")


class LocalAdjustmentDialog(QDialog):
    """Display one snapshot. The caller owns cancellation and the decision."""

    def __init__(self, request, names, parent=None):
        super().__init__(parent)
        self.setWindowTitle(tr("本机确认队形调整"))
        self.ensurePolished()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(10)
        body = QWidget()
        root = QVBoxLayout(body)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(8)
        layout.addWidget(body)

        def label(text, style="", *, wrap=False):
            widget = QLabel(text)
            widget.setTextFormat(Qt.TextFormat.PlainText)
            widget.setWordWrap(wrap)
            if style:
                widget.setStyleSheet(style)
            return widget

        plan = request.column_plan
        self._preview = None
        if plan:
            action = tr("分段转为纵列")
            confirm = tr("确认全程换列")
            end = plan.path[-1]
            goal = tr("基准正前方 {n:g} cm" if end.forward_m > 0 else "基准正后方 {n:g} cm",
                      n=abs(end.forward_m) * _CM_PER_M)
            summary = tr("起点（相对基准）  {start}\n目标  {goal}",
                         start=_position_text(plan.path[0]), goal=goal)
        elif request.straighten:
            action = tr("仅摆正方向")
            confirm = tr("确认摆正")
            summary = tr("跟随机原地调整   ·   朝向偏差 {yaw:.1f}°", yaw=request.turn_deg)
        elif request.compact:
            action = tr("同侧横排调整")
            confirm = tr("确认排布")
            summary = tr("跟随机距目标 {distance:.1f} cm   ·   朝向偏差 {yaw:.1f}°",
                         distance=request.distance_m * _CM_PER_M, yaw=request.turn_deg)
        else:
            action = tr("双机队形排布")
            confirm = tr("确认排布")
            summary = tr("到目标的直线距离 {distance:.1f} cm   ·   朝向偏差 {yaw:.1f}°",
                         distance=request.distance_m * _CM_PER_M, yaw=request.turn_deg)
        heading_px = round(self.fontMetrics().height() * .85)
        root.addWidget(label(action, f"font-size: {heading_px}px; font-weight: bold;", wrap=True))
        root.addWidget(label(summary, wrap=True))
        if plan:
            self._preview = FormationPreview(self)
            slots = {rid: FormationSlot(0., 0., 0.) if rid == request.reference_id else end
                     for rid in request.robot_ids}
            self._preview.set_slots(slots, names, request.reference_id, transition=plan)
            root.addWidget(self._preview)
            root.addWidget(label(_column_summary(plan), "color: #94e2d5;", wrap=True))
        else:
            details = self._target_details(request)
            if details:
                root.addWidget(label(details, "color: #89b4fa;", wrap=True))

        devices = QFrame()
        devices.setStyleSheet("QFrame { color: #cdd6f4; background: #181825; border-radius: 5px; }")
        grid = QGridLayout(devices)
        grid.setContentsMargins(12, 10, 12, 10)
        grid.setHorizontalSpacing(18)
        grid.setColumnStretch(1, 1)
        for col, title in enumerate(("角色", "设备", "避障回读")):
            grid.addWidget(label(tr(title), "color: #a6adc8;", wrap=True), 0, col)
        snapshots = dict(zip(request.robot_ids, request.avoidance, strict=True))
        for row, rid in enumerate(sorted(snapshots, key=lambda r: r != request.reference_id), 1):
            role = tr("基准（原地）") if rid == request.reference_id else tr("跟随机")
            state = snapshots[rid]
            actual = _adjustment_readback(state)
            color = "#94e2d5" if state.verified_on else "#fab387"
            grid.addWidget(label(role, wrap=True), row, 0)
            grid.addWidget(label(names.get(rid, rid), wrap=True), row, 1)
            grid.addWidget(label(actual, f"color: {color}; font-weight: bold;", wrap=True), row, 2)
        root.addWidget(devices)
        limits = tr("限速   外移 {speed:g} cm/s   ·   绕行 {orbit:g} cm/s   ·   转向 {rate:g}°/s"
                    if plan else "限速   平移 {speed:g} cm/s   ·   转向 {rate:g}°/s",
                    speed=CLOSE_SPEED_MPS * _CM_PER_M, orbit=COLUMN_ORBIT_SPEED_MPS * _CM_PER_M,
                    rate=math.degrees(CLOSE_YAW_RATE))
        root.addWidget(label(limits, wrap=True))
        layout.addWidget(label(tr(
            "不能依赖设备避障。请在现场核对两机周围和沿途净空。\n请全程看护，随时准备停止移动。"),
            "color: #fab387;", wrap=True))

        buttons = QHBoxLayout()
        buttons.addWidget(label(tr("仅本次路线有效" if plan else "仅本次有效"), "color: #a6adc8;", wrap=True))
        buttons.addStretch()
        self._cancel_btn = QPushButton(tr("取消"))
        self._cancel_btn.setDefault(True)
        self._cancel_btn.clicked.connect(self.reject)
        buttons.addWidget(self._cancel_btn)
        self._confirm_btn = QPushButton(confirm)
        # Return defaults to cancel. Space is the fleet stop key, so a
        # focused button must never interpret it as motion approval.
        self._confirm_btn.setAutoDefault(False)
        self._confirm_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._confirm_btn.clicked.connect(self.accept)
        buttons.addWidget(self._confirm_btn)
        layout.addLayout(buttons)
        self._cancel_btn.setFocus()
        # QDialog's automatic size can be capped at two thirds of the
        # screen without recalculating wrapped labels for the narrower width.
        screen = self.screen().availableGeometry()
        width = min(max(520 if plan else 440, self.fontMetrics().height() * 24), screen.width() - 32)
        height = layout.totalHeightForWidth(width)
        if height > screen.height() - 64:
            # On short screens show the read-backs before the plot and keep
            # the warning and cancel button outside the scrolling area.
            if plan:
                root.insertWidget(1, devices)
                root.addWidget(self._preview)
            scroll = QScrollArea()
            scroll.setFrameShape(QFrame.Shape.NoFrame)
            scroll.setWidgetResizable(True)
            layout.replaceWidget(body, scroll)
            scroll.setWidget(body)
            height = screen.height() - 64
        self.resize(width, height)

    @staticmethod
    def _target_details(request):
        current, target = request.current, request.target
        if not request.straighten and not request.compact:
            return tr("目标站位（相对基准）\n{position}   ·   朝向 {yaw:.1f}°",
                      position=_position_text(target), yaw=target.yaw_deg)
        shifts = []
        if not request.straighten:
            shifts.extend((
                ((target.forward_m - current.forward_m) * _CM_PER_M, "前进 {n:.1f} cm", "后退 {n:.1f} cm"),
                ((target.left_m - current.left_m) * _CM_PER_M, "左移 {n:.1f} cm", "右移 {n:.1f} cm"),
            ))
        shifts.append((math.remainder(target.yaw_deg - current.yaw_deg, 360.),
                       "向左转 {n:.1f}°", "向右转 {n:.1f}°"))
        changes = [tr(positive if delta > 0 else negative, n=abs(delta))
                   for delta, positive, negative in shifts if round(delta, 1)]
        if not changes:
            return ""
        return tr("目标修正量（按基准机方向）\n{changes}", changes=tr("、").join(changes))


class FormationPreview(QWidget):
    """Top-down preview of target slots; +forward is up, +left is left."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._slots = {}
        self._names = {}
        self._reference_id = None
        self._transition = None
        self.setMinimumSize(300, 240)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_slots(self, slots, names, reference_id, *, transition=None):
        self._slots = dict(slots)
        self._names = dict(names)
        self._reference_id = reference_id
        self._transition = transition
        self.update()

    def _label_rects(self, points, route=()):
        """Place slot labels around close targets without letting them overlap."""
        metrics = self.fontMetrics()
        height = metrics.height() + 4
        margin = 2.0
        marker_rects = [
            QRectF(x - 10.0, y - 10.0, 20.0, 20.0)
            for x, y, name in points if name
        ]
        marker_rects.extend(QRectF(p.x() - 4, p.y() - 4, 8, 8) for p in route)
        placed = []
        result = []
        for x, y, name in points:
            if not name:
                result.append(None)
                continue
            width = metrics.horizontalAdvance(name) + 10
            raw = (
                QRectF(x - width / 2.0, y - 12 - height, width, height),
                QRectF(x - width / 2.0, y + 13, width, height),
                QRectF(x + 10, y - height / 2.0, width, height),
                QRectF(x - 10 - width, y - height / 2.0, width, height),
                QRectF(x + 10, y - 2 - height, width, height),
                QRectF(x + 10, y + 4, width, height),
                QRectF(x - 10 - width, y - 2 - height, width, height),
                QRectF(x - 10 - width, y + 4, width, height),
            )
            candidates = []
            for rect in raw:
                left = min(max(rect.x(), margin),
                           max(margin, self.width() - margin - rect.width()))
                top = min(max(rect.y(), margin),
                          max(margin, self.height() - margin - rect.height()))
                candidates.append(QRectF(left, top, rect.width(), rect.height()))
            chosen = next(
                (rect for rect in candidates
                 if not any(rect.intersects(other) for other in placed)
                 and not any(rect.intersects(other) for other in marker_rects)),
                None,
            )
            if chosen is None:
                chosen = next(
                    (rect for rect in candidates
                     if not any(rect.intersects(other) for other in placed)),
                    candidates[0],
                )
            placed.append(chosen)
            result.append(chosen)
        return result

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("#181825"))
        if not self._slots:
            painter.setPen(QColor("#6c7086"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, tr("暂无队形目标"))
            return

        route = self._transition.path if self._transition else ()
        furthest = max(max(abs(slot.forward_m), abs(slot.left_m))
                       for slot in (*self._slots.values(), *route))
        extent = max(0.6, furthest + (0.30 if route else 0.55))
        usable = max(40.0, min(self.width(), self.height()) - (16.0 if route else 56.0))
        scale = usable / (2.0 * extent)
        center = QPointF(self.width() / 2.0, self.height() / 2.0)

        def point(forward_m, left_m):
            return QPointF(
                center.x() - left_m * scale,
                center.y() - forward_m * scale,
            )

        # Grid every 0.5 m gives an immediate sense of spacing.
        painter.setPen(QPen(QColor("#313244"), 1))
        step = math.ceil(extent / 0.5)
        for index in range(-step, step + 1):
            value = index * 0.5
            horizontal = QLineF(point(-extent, value), point(extent, value))
            vertical = QLineF(point(value, -extent), point(value, extent))
            painter.drawLine(horizontal)
            painter.drawLine(vertical)

        painter.setPen(QPen(QColor("#586987" if route else "#89b4fa"), 2))
        painter.drawLine(point(0.0, 0.0), point(extent, 0.0))
        painter.drawLine(point(0.0, 0.0), point(0.0, extent))
        painter.setPen(QColor("#89b4fa"))
        if route:
            painter.drawText(QPointF(10, self.fontMetrics().height() + 4), tr("↑ 前    ← 左"))
        else:
            painter.drawText(point(extent, 0.0) + QPointF(4, -3), tr("前"))
            painter.drawText(point(0.0, extent) + QPointF(4, -4), tr("左"))

        markers = []
        path = [point(s.forward_m, s.left_m) for s in route]
        blocked = list(path)
        if path:
            # The first leg only widens the row. The dashed part starts
            # after both robots have stopped and the spacing is rechecked.
            start, opening = path[:2]
            orange, teal = QColor("#fab387"), QColor("#94e2d5")
            painter.setPen(QPen(orange, 2))
            painter.drawLine(start, opening)
            painter.setBrush(QColor("#181825"))
            painter.drawEllipse(start, 4., 4.)
            painter.setPen(QPen(teal, 2, Qt.PenStyle.DashLine))
            painter.drawPolyline(QPolygonF(path[1:]))
            painter.setPen(QPen(teal, 2))
            painter.drawRect(QRectF(opening.x() - 4, opening.y() - 4, 8, 8))
            markers.append((start.x(), start.y(), tr("起点"), orange))
            markers.append((opening.x(), opening.y(), tr("外移停稳"), teal))
        for rid, slot in self._slots.items():
            point_xy = point(slot.forward_m, slot.left_m)
            reference = rid == self._reference_id
            color = QColor("#a6e3a1") if reference else QColor("#89b4fa")
            painter.setPen(QPen(color, 2))
            painter.setBrush(color)
            painter.drawEllipse(point_xy, 5.0, 5.0)

            yaw = math.radians(slot.yaw_deg)
            arrow = QLineF(
                point_xy,
                point(
                    slot.forward_m + 0.28 * math.cos(yaw),
                    slot.left_m + 0.28 * math.sin(yaw),
                ),
            )
            painter.drawLine(arrow)
            if path:
                blocked.append(arrow.p2())

            name = self._names.get(rid, rid)
            if reference:
                name = tr("{name}（基准）", name=name)
            elif path:
                name = tr("{name}（目标）", name=name)
            markers.append((point_xy.x(), point_xy.y(), name, color))
        label_rects = self._label_rects(
            [(x, y, name) for x, y, name, _color in markers], blocked)
        for (_x, _y, name, color), rect in zip(markers, label_rects, strict=True):
            if rect is None:
                continue
            painter.setPen(QPen(color, 1))
            painter.setBrush(QColor(17, 17, 27, 220))
            painter.drawRoundedRect(rect, 3.0, 3.0)
            painter.setPen(QColor("#cdd6f4"))
            painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, name)
        painter.end()


class FormationLayoutDialog(QDialog):
    """Set target slots relative to the reference robot and start alignment."""

    def __init__(self, robot_ids, robot_names, reference_id, parent=None, *,
                 current_slots=None):
        super().__init__(parent)
        self.setWindowTitle(tr("队形排布与自动摆正"))
        self._ids = list(robot_ids)
        self._names = dict(robot_names)
        self._reference_id = reference_id
        self._starting_slots = (normalize_slots(self._ids, reference_id, current_slots)
                                if current_slots is not None else None)
        self._follower = (next(rid for rid in self._ids if rid != reference_id)
                          if self._starting_slots and len(self._ids) == 2 else None)
        self._start_warning = self._check_start()
        self.mode = None
        self.layout = None
        self.column_start = None
        self._updating = False
        self._forward_boxes = {}
        self._left_boxes = {}
        self._yaw_boxes = {}

        root = QVBoxLayout(self)
        reference_name = self._names.get(reference_id, reference_id)
        reference_label = QLabel(tr(
            "基准设备：{name}（保持原地，以它当前机头方向为前方）",
            name=reference_name,
        ))
        reference_label.setWordWrap(True)
        root.addWidget(reference_label)

        controls = QHBoxLayout()
        self._preset_combo = QComboBox()
        for value, label in _PRESET_LABELS:
            self._preset_combo.addItem(tr(label), value)
        self._row_spacing_cm = _DEFAULT_CM
        if self._follower is not None:
            other = self._starting_slots[self._follower]
            if abs(other.forward_m) > abs(other.left_m):
                self._preset_combo.setCurrentIndex(self._preset_combo.findData(PRESET_COLUMN))
            else:
                # Round outward to the editor's centimetre precision.
                self._row_spacing_cm = max(_MIN_ROW_CM, math.ceil(abs(other.left_m) * _CM_PER_M - 1e-9))
        self._preset_combo.currentIndexChanged.connect(self._sync_preset_controls)
        controls.addWidget(self._preset_combo)
        controls.addWidget(QLabel(tr("间距")))
        self._spacing_spin = QSpinBox()
        self._spacing_spin.setRange(_MIN_ROW_CM, max(300, self._row_spacing_cm))
        self._spacing_spin.setSingleStep(5)
        self._spacing_spin.setValue(self._row_spacing_cm)
        self._spacing_spin.setSuffix(" cm")
        controls.addWidget(self._spacing_spin)
        self._columns_spin = QSpinBox()
        self._columns_spin.setRange(1, max(1, len(self._ids)))
        self._columns_spin.setValue(min(2, max(1, len(self._ids))))
        self._columns_spin.setSuffix(tr(" 列"))
        self._columns_spin.valueChanged.connect(self._sync_preset_controls)
        controls.addWidget(self._columns_spin)
        self._preset_btn = QPushButton(tr("应用预设"))
        self._preset_btn.clicked.connect(self._apply_preset)
        controls.addWidget(self._preset_btn)
        controls.addStretch()
        root.addLayout(controls)

        self._preview = FormationPreview(self)
        root.addWidget(self._preview, 1)

        grid = QGridLayout()
        for column, text in enumerate((
                tr("目标站位"), tr("前进/后退 (cm)"), tr("左移/右移 (cm)"), tr("朝向 (°)"))):
            grid.addWidget(QLabel(text), 0, column)
        for row, rid in enumerate(self._ids, start=1):
            name = self._names.get(rid, rid)
            if rid == reference_id:
                name = tr("{name}（基准）", name=name)
            grid.addWidget(QLabel(name), row, 0)
            boxes = []
            for column in range(1, 4):
                if column in (1, 2):
                    spin = QSpinBox()
                    spin.setRange(-_MAX_OFFSET_CM, _MAX_OFFSET_CM)
                    spin.setSingleStep(10)
                    spin.setSuffix(" cm")
                else:
                    spin = QDoubleSpinBox()
                    spin.setRange(-180.0, 180.0)
                    spin.setDecimals(1)
                    spin.setSingleStep(5.0)
                    spin.setSuffix(" °")
                spin.setEnabled(rid != reference_id)
                spin.valueChanged.connect(self._on_values_changed)
                spin.setKeyboardTracking(False)
                grid.addWidget(spin, row, column)
                boxes.append(spin)
            self._forward_boxes[rid], self._left_boxes[rid], self._yaw_boxes[rid] = boxes
        grid.setColumnStretch(0, 1)
        root.addLayout(grid)

        self._path_warning = QLabel()
        self._path_warning.setWordWrap(True)
        self._path_warning.setStyleSheet("color:#fab387;")
        root.addWidget(self._path_warning)
        self._route_summary = QLabel()
        self._route_summary.setWordWrap(True)
        self._route_summary.setStyleSheet("color:#94e2d5;")
        root.addWidget(self._route_summary)

        self._note = QLabel(tr(
            "正数表示基准前方或左方。双机横排默认沿用当前横向间距，"
            "仅两台同向并排时中心距最小 40 cm，其他队形至少 80 cm。调整时不会自动关闭避障。"
            "请核对目标和沿途空间，可用「停止移动」或取消保持来中断。"
        ))
        self._note.setWordWrap(True)
        self._note.setStyleSheet("color:#a6adc8;")
        root.addWidget(self._note)

        buttons = QHBoxLayout()
        self._straighten_btn = QPushButton(tr("仅摆正方向（保持当前站位）"))
        self._straighten_btn.setEnabled(not self._start_warning)
        self._straighten_btn.clicked.connect(self._choose_straighten)
        buttons.addWidget(self._straighten_btn)
        buttons.addStretch()
        cancel = QPushButton(tr("取消"))
        cancel.clicked.connect(self.reject)
        buttons.addWidget(cancel)
        self._apply_btn = QPushButton(tr("按队形自动调整"))
        for button in (self._apply_btn, self._straighten_btn):
            button.setStyleSheet("QPushButton:disabled {color:#7f849c; background:#232634;}")
        self._apply_btn.clicked.connect(self._accept_layout)
        buttons.addWidget(self._apply_btn)
        root.addLayout(buttons)

        self._sync_preset_controls()
        self._apply_preset()
        self._preset_combo.currentIndexChanged.connect(self._preset_edited)
        self._spacing_spin.valueChanged.connect(self._preset_edited)
        self._columns_spin.valueChanged.connect(self._preset_edited)

    def keyPressEvent(self, event):
        # A spinbox forwards Enter after committing its edit. Never let that
        # event also apply a preset or submit motion through a default button.
        if (event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter)
                and not isinstance(self.focusWidget(), QPushButton)):
            event.accept()
            return
        super().keyPressEvent(event)

    def _sync_preset_controls(self, *_args):
        preset = self._preset_combo.currentData()
        is_grid = preset == PRESET_GRID
        self._columns_spin.setEnabled(is_grid)
        self._columns_spin.setVisible(is_grid)
        single_row = len(self._ids) == 2 and (
            preset == PRESET_ROW or (is_grid and self._columns_spin.value() == 2))
        if single_row and self._spacing_spin.minimum() != _MIN_ROW_CM:
            self._spacing_spin.setMinimum(_MIN_ROW_CM)
            self._spacing_spin.setValue(self._row_spacing_cm)
        elif not single_row and self._spacing_spin.minimum() != _DEFAULT_CM:
            self._row_spacing_cm = self._spacing_spin.value()
            self._spacing_spin.setMinimum(_DEFAULT_CM)

    def _apply_preset(self):
        slots = preset_slots(
            self._ids, self._reference_id, self._preset_combo.currentData(),
            self._spacing_spin.value() / _CM_PER_M, columns=self._columns_spin.value(),
            current_slots=self._starting_slots)
        logger.info(
            "队形对话框应用预设 preset=%s reference=%s spacing_cm=%d columns=%s "
            "starting_slots=%r slots=%r",
            self._preset_combo.currentData(), self._reference_id,
            self._spacing_spin.value(), self._columns_spin.value(),
            self._starting_slots, slots)
        self._set_slots(slots)

    def _set_slots(self, slots):
        self._updating = True
        try:
            for rid, slot in slots.items():
                self._forward_boxes[rid].setValue(round(slot.forward_m * _CM_PER_M))
                self._left_boxes[rid].setValue(round(slot.left_m * _CM_PER_M))
                self._yaw_boxes[rid].setValue(slot.yaw_deg)
        finally:
            self._updating = False
        self._on_values_changed()

    def _current_slots(self):
        slots = {}
        for rid in self._ids:
            if rid == self._reference_id:
                slots[rid] = FormationSlot(0.0, 0.0, 0.0)
            else:
                slots[rid] = FormationSlot(
                    self._forward_boxes[rid].value() / _CM_PER_M,
                    self._left_boxes[rid].value() / _CM_PER_M,
                    self._yaw_boxes[rid].value(),
                )
        return slots

    def _on_values_changed(self, *_args):
        if not self._updating:
            self._show_targets(self._current_slots())

    def _preset_edited(self):
        # Do not leave the previous route armed after a preset control changes.
        self._show_targets({})

    def _show_targets(self, slots):
        self._previewed_slots = slots
        warning, plan = self._layout_check(slots)
        self._preview.set_slots(slots, self._names, self._reference_id, transition=plan)
        if plan:
            self._route_summary.setText(_column_summary(plan) + "\n" + tr(
                "请核对全程净空。避障未确认开启时，需在本机确认本次路线。可用「停止移动」中断。"))
        else:
            self._route_summary.clear()
        self._route_summary.setVisible(plan is not None)
        self._note.setVisible(plan is None)
        self._path_warning.setText(warning)
        self._path_warning.setVisible(bool(warning))
        self._apply_btn.setEnabled(not warning)
        self._apply_btn.setText(tr("分段转为纵列") if plan else tr("按队形自动调整"))

    def _check_start(self):
        """A close pair must have room to stop even before a yaw-only request."""
        if self._follower is None:
            return ""
        current = self._starting_slots[self._follower]
        start = slot_pose(current)
        if math.hypot(*start[:2]) >= DEFAULT_SPACING_M:
            return ""
        if abs(current.yaw_deg) > ROW_YAW_LIMIT_DEG:
            return tr("当前朝向差 {yaw:.1f}°，超出近距上限 {limit:.0f}°。请先人工核对两机站位和朝向。",
                      yaw=abs(current.yaw_deg), limit=ROW_YAW_LIMIT_DEG)
        if not compact_path_ok((0., 0., 0.), start, (*start[:2], 0.)):
            return tr("当前站位未满足近距横排的侧向净空和停车余量要求。请先人工核对两机站位。")
        return ""

    def _layout_check(self, slots):
        if self._start_warning:
            return self._start_warning, None
        if not slots:
            return tr("预设已更改，请先点击「应用预设」核对目标和路线。"), None
        if not layout_clearance_ok(slots):
            return tr("目标间距或朝向不合适。仅两台同向并排时中心距最小 40 cm，"
                      "其他队形至少 80 cm，请增大间距或调整朝向。"), None
        if self._follower is not None:
            follower = self._follower
            current = self._starting_slots[follower]
            start = slot_pose(current)
            target = slot_pose(slots[follower])
            distance = math.hypot(*start[:2])
            if (min(distance, math.hypot(*target[:2])) < DEFAULT_SPACING_M
                    and not compact_path_ok((0., 0., 0.), start, target)):
                plan = plan_column_transition(current, slots[follower])
                if plan:
                    return "", plan
                return tr("近距调整需保持同侧横排。分段换列要求从同向横排出发，目标在基准正前或正后至少 80 cm，朝向为 0°。"), None
        return "", None

    def _accept_layout(self):
        try:
            slots = normalize_slots(
                self._ids, self._reference_id, self._current_slots())
            if slots != self._previewed_slots:
                raise ValueError(tr("预设已更改，请先点击「应用预设」核对目标和路线。"))
            warning, plan = self._layout_check(slots)
            if warning:
                raise ValueError(warning)
        except ValueError as exc:
            logger.warning(
                "队形对话框参数校验失败 error=%s reference=%s raw_slots=%r",
                exc, self._reference_id, self._current_slots())
            QMessageBox.warning(self, tr("队形参数无效"), str(exc))
            return
        self.column_start = plan.path[0] if plan else None
        logger.info("队形对话框接受布局 reference=%s slots=%r column_start=%r",
                    self._reference_id, slots, self.column_start)
        self.layout = slots
        self.mode = "layout"
        self.accept()

    def _choose_straighten(self):
        if self._start_warning:
            return
        logger.info("队形对话框选择仅摆正方向 reference=%s current_slots=%r",
                    self._reference_id, self._starting_slots)
        self.layout = None
        self.column_start = None
        self.mode = "straighten"
        self.accept()
