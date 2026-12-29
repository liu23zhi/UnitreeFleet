"""Computer-side formation layout editor for manual Go2 alignment."""
from __future__ import annotations

import logging
import math

from PyQt6.QtCore import QLineF, QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QPainter, QPen
from PyQt6.QtWidgets import (
    QComboBox, QDialog, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel,
    QMessageBox, QPushButton, QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

from formation_layout import (
    DEFAULT_SPACING_M,
    MAX_LAYOUT_OFFSET_M,
    MIN_CENTER_CLEARANCE_M,
    PRESET_COLUMN,
    PRESET_GRID,
    PRESET_ROW,
    FormationSlot,
    layout_clearance_ok,
    normalize_slots,
    preset_slots,
)
from i18n import tr

logger = logging.getLogger("unitree.ui")


_PRESET_LABELS = (
    (PRESET_ROW, "横排（左右）"),
    (PRESET_COLUMN, "纵列（前后）"),
    (PRESET_GRID, "方阵（行列）"),
)


class FormationPreview(QWidget):
    """Top-down preview of target slots; +forward is up, +left is left."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._slots = {}
        self._names = {}
        self._reference_id = None
        self.setMinimumSize(300, 240)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_slots(self, slots, names, reference_id):
        self._slots = dict(slots)
        self._names = dict(names)
        self._reference_id = reference_id
        self.update()

    def _label_rects(self, points):
        """Place slot labels around close targets without letting them overlap."""
        metrics = self.fontMetrics()
        height = metrics.height() + 4
        margin = 2.0
        marker_rects = [
            QRectF(x - 10.0, y - 10.0, 20.0, 20.0)
            for x, y, name in points if name
        ]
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

        extent = max(
            0.6,
            max(max(abs(slot.forward_m), abs(slot.left_m))
                for slot in self._slots.values()) + 0.55,
        )
        usable = max(40.0, min(self.width(), self.height()) - 56.0)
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

        painter.setPen(QPen(QColor("#89b4fa"), 2))
        painter.drawLine(point(0.0, 0.0), point(extent, 0.0))
        painter.drawLine(point(0.0, 0.0), point(0.0, extent))
        painter.setPen(QColor("#89b4fa"))
        painter.drawText(point(extent, 0.0) + QPointF(4, 4), tr("前"))
        painter.drawText(point(0.0, extent) + QPointF(4, 4), tr("左"))

        markers = []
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

            name = self._names.get(rid, rid)
            if reference:
                name = tr("{name}（基准）", name=name)
            markers.append((point_xy.x(), point_xy.y(), name, color))
        label_rects = self._label_rects(
            [(x, y, name) for x, y, name, _color in markers])
        for (x, y, name, color), rect in zip(markers, label_rects):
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
        self.mode = None
        self.layout = None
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
        self._row_spacing = DEFAULT_SPACING_M
        if self._starting_slots and len(self._ids) == 2:
            other = next(slot for rid, slot in self._starting_slots.items() if rid != reference_id)
            if abs(other.forward_m) > abs(other.left_m):
                self._preset_combo.setCurrentIndex(self._preset_combo.findData(PRESET_COLUMN))
            else:
                # Round outward to the editor's centimetre precision.
                self._row_spacing = max(MIN_CENTER_CLEARANCE_M,
                                        math.ceil(abs(other.left_m) * 100 - 1e-9) / 100)
        self._preset_combo.currentIndexChanged.connect(self._sync_preset_controls)
        controls.addWidget(self._preset_combo)
        controls.addWidget(QLabel(tr("间距")))
        self._spacing_spin = QDoubleSpinBox()
        self._spacing_spin.setRange(MIN_CENTER_CLEARANCE_M, max(3.00, self._row_spacing))
        self._spacing_spin.setDecimals(2)
        self._spacing_spin.setSingleStep(0.05)
        self._spacing_spin.setValue(self._row_spacing)
        self._spacing_spin.setSuffix(" m")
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
                tr("设备"), tr("前进/后退 (m)"), tr("左移/右移 (m)"), tr("朝向 (°)"))):
            grid.addWidget(QLabel(text), 0, column)
        for row, rid in enumerate(self._ids, start=1):
            name = self._names.get(rid, rid)
            if rid == reference_id:
                name = tr("{name}（基准）", name=name)
            grid.addWidget(QLabel(name), row, 0)
            boxes = []
            for column in range(1, 4):
                spin = QDoubleSpinBox()
                if column in (1, 2):
                    spin.setRange(-MAX_LAYOUT_OFFSET_M, MAX_LAYOUT_OFFSET_M)
                    spin.setDecimals(2)
                    spin.setSingleStep(0.10)
                    spin.setSuffix(" m")
                else:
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

        note = QLabel(tr(
            "正数表示基准前方或左方。双机横排默认沿用当前横向间距，"
            "仅两台同向并排时中心距最小 0.40 m，其他队形至少 0.80 m。调整时不会自动关闭避障。"
            "请核对目标和沿途空间，可用「停止移动」或取消保持来中断。"
        ))
        note.setWordWrap(True)
        note.setStyleSheet("color:#a6adc8;")
        root.addWidget(note)

        buttons = QHBoxLayout()
        self._straighten_btn = QPushButton(tr("仅摆正方向（保持当前站位）"))
        self._straighten_btn.clicked.connect(self._choose_straighten)
        buttons.addWidget(self._straighten_btn)
        buttons.addStretch()
        cancel = QPushButton(tr("取消"))
        cancel.clicked.connect(self.reject)
        buttons.addWidget(cancel)
        self._apply_btn = QPushButton(tr("按队形自动调整"))
        self._apply_btn.setDefault(True)
        self._apply_btn.clicked.connect(self._accept_layout)
        buttons.addWidget(self._apply_btn)
        root.addLayout(buttons)

        self._sync_preset_controls()
        self._apply_preset()

    def _sync_preset_controls(self, *_args):
        preset = self._preset_combo.currentData()
        is_grid = preset == PRESET_GRID
        self._columns_spin.setEnabled(is_grid)
        self._columns_spin.setVisible(is_grid)
        single_row = len(self._ids) == 2 and (
            preset == PRESET_ROW or (is_grid and self._columns_spin.value() == 2))
        if single_row and self._spacing_spin.minimum() != MIN_CENTER_CLEARANCE_M:
            self._spacing_spin.setMinimum(MIN_CENTER_CLEARANCE_M)
            self._spacing_spin.setValue(self._row_spacing)
        elif not single_row and self._spacing_spin.minimum() != DEFAULT_SPACING_M:
            self._row_spacing = self._spacing_spin.value()
            self._spacing_spin.setMinimum(DEFAULT_SPACING_M)

    def _apply_preset(self):
        slots = preset_slots(
            self._ids, self._reference_id, self._preset_combo.currentData(),
            self._spacing_spin.value(), columns=self._columns_spin.value(),
            current_slots=self._starting_slots)
        logger.info(
            "队形对话框应用预设 preset=%s reference=%s spacing=%.2f columns=%s "
            "starting_slots=%r slots=%r",
            self._preset_combo.currentData(), self._reference_id,
            self._spacing_spin.value(), self._columns_spin.value(),
            self._starting_slots, slots)
        self._set_slots(slots)

    def _set_slots(self, slots):
        self._updating = True
        try:
            for rid, slot in slots.items():
                self._forward_boxes[rid].setValue(slot.forward_m)
                self._left_boxes[rid].setValue(slot.left_m)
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
                    self._forward_boxes[rid].value(),
                    self._left_boxes[rid].value(),
                    self._yaw_boxes[rid].value(),
                )
        return slots

    def _on_values_changed(self, *_args):
        if self._updating:
            return
        self._preview.set_slots(self._current_slots(), self._names, self._reference_id)

    def _accept_layout(self):
        try:
            slots = normalize_slots(
                self._ids, self._reference_id, self._current_slots())
            if not layout_clearance_ok(slots):
                raise ValueError(tr("目标间距或朝向不合适。仅两台同向并排时中心距最小 0.40 m，"
                                    "其他队形至少 0.80 m，请增大间距或调整朝向。"))
        except ValueError as exc:
            logger.warning(
                "队形对话框参数校验失败 error=%s reference=%s raw_slots=%r",
                exc, self._reference_id, self._current_slots())
            QMessageBox.warning(self, tr("队形参数无效"), str(exc))
            return
        logger.info("队形对话框接受布局 reference=%s slots=%r",
                    self._reference_id, slots)
        self.layout = slots
        self.mode = "layout"
        self.accept()

    def _choose_straighten(self):
        logger.info("队形对话框选择仅摆正方向 reference=%s current_slots=%r",
                    self._reference_id, self._current_slots())
        self.layout = None
        self.mode = "straighten"
        self.accept()
