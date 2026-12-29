"""
main_window.py — 主窗口 + 所有面板

布局:
  ┌──────────────────────────────────────────────────────┐
  │  左面板 (RobotListPanel)  │  右面板 (ControlPanel)   │
  │  机器人列表 + 管理按钮     │  选中机器人的控制界面     │
  │                           ├──────────────────────────┤
  │                           │  日志面板（底部，可折叠）  │
  └──────────────────────────────────────────────────────┘
"""

from __future__ import annotations

import logging
import math
import os
import time
from concurrent.futures import CancelledError, Future, InvalidStateError
from html import escape
from typing import Dict, List, Optional

from PyQt6.QtCore import (Qt, QSize, QTimer, pyqtSignal, QPoint, QModelIndex,
                          QSignalBlocker, QItemSelectionModel)
from PyQt6.QtGui import QColor, QIcon, QKeySequence, QPainter, QPen, QPixmap, QShortcut, QTextCursor
from PyQt6.QtWidgets import (
    QAbstractItemView, QApplication, QButtonGroup, QCheckBox, QDialog,
    QFileDialog, QFrame, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QListWidget, QListWidgetItem,
    QMainWindow, QMenu, QMessageBox, QProgressBar, QPushButton,
    QRadioButton, QScrollArea,
    QSizePolicy, QSlider, QSplitter, QStackedWidget,
    QTableWidget, QTableWidgetItem, QTabWidget, QTextEdit, QToolButton, QVBoxLayout,
    QWidget, QComboBox,
)

from backend import (
    ConfigManager, RobotInfo, RobotManager,
    GO2_ACTIONS, G1_ARM_ACTIONS, G1_MOVE_MODES, VUI_COLORS,
    ROBOT_TYPE_GO2, ROBOT_TYPE_G1,
    STATUS_CONNECTED, STATUS_CONNECTING, STATUS_DISCONNECTED,
    STATUS_RECONNECTING, STATUS_ERROR,
    SPORT_CMD,
)
from joystick import MovementButtonPanel, KeyboardMoveFilter
from i18n import tr, get_language, set_language
from precision_controls import PrecisionMoveInputs
from go2_safety_panel import Go2SafetyPanel
from dialogs import (AddByIPDialog, AutoAddDialog, ConfirmDeleteDialog,
                     EditRobotDialog, PresetEditorDialog)
from mapping_dialog import MappingDialog
from formation_dialog import FormationLayoutDialog
from formation_layout import FormationSlot, plan_column_transition
from live_preview_panel import LivePreviewPanel
from mcp_controller import MCPController
from mcp_settings import MCPSettingsDialog
from choreography import (ChoreoEditorDialog, ChoreoLibraryDialog,
                          ChoreoScript, RecordingSession, CHOREO_AUTO_DIR,
                          _sanitize_filename, get_sport_duration_ms)

logger = logging.getLogger("unitree.ui")


# ──────────────────────────────────────────────────────────
# 全局样式
# ──────────────────────────────────────────────────────────
APP_STYLE = """
QMainWindow, QWidget {
    background: #1e1e2e;
    color: #cdd6f4;
    font-family: "Segoe UI", "PingFang SC", "Helvetica Neue", sans-serif;
    font-size: 13px;
}
QSplitter::handle { background: #45475a; width: 2px; }
QTabWidget::pane {
    border: 1px solid #45475a;
    border-radius: 4px;
    background: #1e1e2e;
}
QTabBar::tab {
    background: #2a2a3e;
    color: #a6adc8;
    padding: 6px 14px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
    min-width: 70px;
}
QTabBar::tab:selected { background: #313244; color: #89b4fa; }
QTabBar::tab:hover    { background: #313244; }
QScrollArea { border: none; }
QScrollBar:vertical {
    background: #181825; width: 8px; border-radius: 4px;
}
QScrollBar::handle:vertical {
    background: #45475a; border-radius: 4px; min-height: 20px;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QGroupBox {
    color: #89b4fa;
    border: 1px solid #45475a;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 4px;
}
QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
QSlider::groove:horizontal {
    background: #45475a; height: 4px; border-radius: 2px;
}
QSlider::handle:horizontal {
    background: #89b4fa; width: 14px; height: 14px;
    border-radius: 7px; margin: -5px 0;
}
QSlider::sub-page:horizontal { background: #89b4fa; border-radius: 2px; }
QStatusBar { background: #181825; color: #a6adc8; }
QTextEdit {
    background: #11111b; color: #a6adc8; border: none;
    font-family: "Consolas", "Menlo", monospace; font-size: 11px;
}
"""

_ACTION_BTN = """
    QPushButton {
        background: #313244; color: #cdd6f4;
        border: 1px solid #45475a; border-radius: 5px;
        padding: 6px 4px; font-size: 12px;
    }
    QPushButton:hover   { background: #45475a; border-color: #89b4fa; }
    QPushButton:pressed { background: #585b70; }
    QPushButton:disabled { color: #585b70; border-color: #313244; }
"""
_DANGER_BTN = """
    QPushButton {
        background: #3d2535; color: #f38ba8;
        border: 1px solid #7d3545; border-radius: 5px; padding: 5px 10px;
    }
    QPushButton:hover   { background: #4d2f40; }
    QPushButton:pressed { background: #5d3a4d; }
"""
_PRIMARY_BTN = """
    QPushButton {
        background: #1e3a5f; color: #89b4fa;
        border: 1px solid #3a6898; border-radius: 5px;
        padding: 5px 10px; font-weight: bold;
    }
    QPushButton:hover    { background: #274d7a; }
    QPushButton:pressed  { background: #1a3254; }
    QPushButton:disabled { background: #1e2535; color: #45475a; border-color: #313244; }
"""
_LIST_BTN = """
    QPushButton {
        background: transparent; color: #89b4fa;
        border: 1px solid #3a4060; border-radius: 4px;
        padding: 4px 8px; font-size: 12px;
    }
    QPushButton:hover   { background: #2a2a3e; }
    QPushButton:pressed { background: #313244; }
"""
_SAVE_BTN = """
    QPushButton {
        background: #1e3a2a; color: #a6e3a1;
        border: 1px solid #2a6a3a; border-radius: 4px;
        padding: 4px 8px; font-size: 12px;
    }
    QPushButton:hover   { background: #254535; }
    QPushButton:pressed { background: #1a3025; }
"""

_STATUS_COLOR = {
    STATUS_CONNECTED:    "#a6e3a1",
    STATUS_CONNECTING:   "#f9e2af",
    STATUS_RECONNECTING: "#fab387",
    STATUS_DISCONNECTED: "#6c7086",
    STATUS_ERROR:        "#f38ba8",
}
_STATUS_TEXT = {
    STATUS_CONNECTED:    "已连接",
    STATUS_CONNECTING:   "连接中…",
    STATUS_RECONNECTING: "重连中…",
    STATUS_DISCONNECTED: "已断开",
    STATUS_ERROR:        "错误",
}


def _make_status_dot(status: str, size: int = 10) -> QPixmap:
    px = QPixmap(size, size)
    px.fill(Qt.GlobalColor.transparent)
    p = QPainter(px)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor(_STATUS_COLOR.get(status, "#6c7086")))
    p.drawEllipse(1, 1, size - 2, size - 2)
    p.end()
    return px


def _battery_display(pct):
    if type(pct) is not int or not 0 <= pct <= 100:
        return "—", "#9399b2"
    return f"{pct}%", "#a6e3a1" if pct > 20 else "#f9e2af" if pct > 10 else "#f38ba8"


def _battery_icon(pct, color):
    # Draw at 2x for a legible outline even at 0% and on high-DPI displays.
    icon = QPixmap(52, 24)
    icon.fill(Qt.GlobalColor.transparent)
    painter = QPainter(icon)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    ink = QColor(color)
    painter.setPen(QPen(ink, 2))
    painter.drawRoundedRect(1, 1, 44, 22, 4, 4)
    painter.fillRect(48, 7, 4, 10, ink)
    if type(pct) is int and 0 < pct <= 100:
        painter.fillRect(5, 5, max(1, round(36 * pct / 100)), 14, ink)
    painter.end()
    icon.setDevicePixelRatio(2)
    return icon


# ──────────────────────────────────────────────────────────
# RobotListItemWidget
# ──────────────────────────────────────────────────────────
class _DeviceLabel(QLabel):
    """Keep the full value on hover when a narrow list clips the name or address."""

    def __init__(self, mode):
        super().__init__()
        self._mode = mode
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)

    def set_value(self, text):
        self.setToolTip(text)
        self._fit()

    def _fit(self):
        self.setText(self.fontMetrics().elidedText(self.toolTip(), self._mode, self.width()))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit()


class RobotListItemWidget(QWidget):
    reconnectRequested = pyqtSignal(str)   # robot_id
    selectionToggled = pyqtSignal(str, bool)

    def __init__(self, robot: RobotInfo, parent=None):
        super().__init__(parent)
        self._robot_id = robot.id
        self._build(robot)

    def _build(self, robot: RobotInfo):
        row = QHBoxLayout(self)
        row.setContentsMargins(6, 5, 6, 5)
        row.setSpacing(5)
        self.setStyleSheet("RobotListItemWidget, QLabel, QCheckBox {background:transparent;}")

        self._select_cb = QCheckBox()
        self._select_cb.setFixedWidth(18)
        self._select_cb.setToolTip(tr("加入多选操作"))
        self._select_cb.toggled.connect(
            lambda checked: self.selectionToggled.emit(self._robot_id, checked))
        row.addWidget(self._select_cb)

        icon_lbl = QLabel("Go2" if robot.is_go2 else "G1")
        icon_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        icon_lbl.setFixedSize(34, 24)
        icon_lbl.setStyleSheet("background:#273349; color:#a4caff; border-radius:5px; font-size:11px;"
                               if robot.is_go2 else
                               "background:#372f4b; color:#d3baf7; border-radius:5px; font-size:11px;")
        row.addWidget(icon_lbl)

        identity = QVBoxLayout()
        identity.setSpacing(1)
        self._name_lbl = _DeviceLabel(Qt.TextElideMode.ElideRight)
        self._addr_lbl = _DeviceLabel(Qt.TextElideMode.ElideMiddle)
        self._addr_lbl.setStyleSheet("color:#9399b2; font-size:11px;")
        identity.addWidget(self._name_lbl)
        identity.addWidget(self._addr_lbl)
        row.addLayout(identity, 1)
        self.update_robot(robot)

        indicators = QVBoxLayout()
        indicators.setSpacing(1)
        battery = QHBoxLayout()
        battery.setSpacing(5)
        battery.addStretch()
        self._bat_icon = QLabel()
        self._bat_lbl = QLabel()
        self._bat_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self._bat_lbl.setAccessibleName(tr("电量"))
        battery.addWidget(self._bat_icon)
        battery.addWidget(self._bat_lbl)
        indicators.addLayout(battery)

        status = QHBoxLayout()
        status.setSpacing(4)
        status.addStretch()
        self._dot_lbl = QLabel()
        self._dot_lbl.setFixedWidth(12)
        self._status_lbl = QLabel()
        status.addWidget(self._dot_lbl)
        status.addWidget(self._status_lbl)
        indicators.addLayout(status)
        row.addLayout(indicators)

        # 每机器人独立重连按钮（仅在错误/断开时显示）
        self._recon_btn = QPushButton("↺")
        self._recon_btn.setFixedSize(26, 26)
        self._recon_btn.setToolTip(tr("重新连接此机器人"))
        self._recon_btn.setStyleSheet("""
            QPushButton {
                background: #1e3a5f; color: #89b4fa;
                border: 1px solid #3a6a9f; border-radius: 4px;
                font-size: 14px; font-weight: bold; padding: 0px;
            }
            QPushButton:hover   { background: #2a4a6f; border-color: #89b4fa; }
            QPushButton:pressed { background: #1a3050; }
        """)
        self._recon_btn.clicked.connect(
            lambda: self.reconnectRequested.emit(self._robot_id))
        self._recon_btn.setVisible(False)
        row.addWidget(self._recon_btn)

        self.update_status(robot.status, robot.error_msg or "")
        if self._connected:
            self.update_battery(robot.battery)

    def update_status(self, status: str, error_msg: str = ""):
        self._connected = status == STATUS_CONNECTED
        if not self._connected:
            self.update_battery(None)
        color = _STATUS_COLOR.get(status, "#6c7086")
        self.setToolTip(tr("错误：{msg}", msg=error_msg)
                        if status == STATUS_ERROR and error_msg else "")
        self._dot_lbl.setPixmap(_make_status_dot(status))
        self._status_lbl.setText(tr(_STATUS_TEXT.get(status, status)))
        self._status_lbl.setStyleSheet(f"color:{color}; font-size:11px;")
        # 错误或断开时显示重连按钮
        is_bad = status in (STATUS_ERROR, STATUS_DISCONNECTED)
        self._recon_btn.setVisible(is_bad)

    def update_battery(self, pct: Optional[int]):
        pct = pct if self._connected else None
        text, color = _battery_display(pct)
        self._bat_icon.setPixmap(_battery_icon(pct, color))
        self._bat_lbl.setText(text)
        self._bat_lbl.setStyleSheet(f"color:{color}; font-size:12px; font-weight:bold;")
        self._bat_lbl.setMinimumWidth(max(40, self._bat_lbl.fontMetrics().horizontalAdvance("100%") + 2))
        hint = tr("暂无电量数据") if text == "—" else tr("剩余电量 {value}", value=text)
        self._bat_icon.setToolTip(hint)
        self._bat_lbl.setToolTip(hint)

    def update_robot(self, robot: RobotInfo):
        self._name_lbl.set_value(robot.name)
        self._addr_lbl.set_value(robot.ip or robot.sn or "")

    def set_selected(self, selected: bool):
        with QSignalBlocker(self._select_cb):
            self._select_cb.setChecked(selected)

    @property
    def robot_id(self) -> str:
        return self._robot_id


# ──────────────────────────────────────────────────────────
# 共用对话框样式（替代原 SavedRobotsDialog 的内嵌样式）
# ──────────────────────────────────────────────────────────
_CONFIG_DIALOG_STYLE = """
    QDialog { background: #1e1e2e; }
    QLabel  { color: #cdd6f4; }
    QLineEdit {
        background: #2a2a3e; color: #cdd6f4;
        border: 1px solid #45475a; border-radius: 4px;
        padding: 5px 8px; selection-background-color: #585b70;
    }
    QLineEdit:focus { border-color: #89b4fa; }
    QRadioButton { color: #cdd6f4; spacing: 6px; }
    QPushButton {
        background: #313244; color: #cdd6f4;
        border: 1px solid #45475a; border-radius: 4px;
        padding: 5px 14px; min-width: 70px;
    }
    QPushButton:hover { background: #45475a; }
    QPushButton#ok {
        background: #89b4fa; color: #1e1e2e;
        font-weight: bold; border: none;
    }
    QPushButton#ok:hover { background: #74c7ec; }
    QPushButton#ok:disabled { background: #45475a; color: #6c7086; }
    QFrame { background: #252535; border-radius: 4px; }
    QScrollArea { border: none; }
"""


# ──────────────────────────────────────────────────────────
# SaveConfigDialog — 保存当前机器列表为命名配置
# ──────────────────────────────────────────────────────────
class SaveConfigDialog(QDialog):
    """输入配置名称 + 预览即将保存的机器人列表。返回时通过 config_name 取名称。"""

    def __init__(self, robots: List[dict], default_name: str = "",
                 existing_names: Optional[List[str]] = None, parent=None):
        super().__init__(parent)
        self.setWindowTitle(tr("保存当前配置"))
        self.setMinimumWidth(420)
        self.setStyleSheet(_CONFIG_DIALOG_STYLE)
        self._robots = robots
        self._existing = set(existing_names or [])
        self.config_name: str = ""
        self._build_ui(default_name)

    def _build_ui(self, default_name: str):
        root = QVBoxLayout(self)
        root.setSpacing(10)
        root.setContentsMargins(14, 14, 14, 14)

        if not self._robots:
            empty = QLabel(tr("当前机器人列表为空，请先添加再保存。"))
            empty.setStyleSheet("color:#f9e2af; font-size:13px;")
            empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
            root.addWidget(empty)
        else:
            hint = QLabel(tr("将保存当前 {n} 台机器人的 IP / AES 密钥：",
                             n=len(self._robots)))
            hint.setStyleSheet("color:#a6adc8; font-size:12px;")
            root.addWidget(hint)

            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            inner = QWidget()
            inner_v = QVBoxLayout(inner)
            inner_v.setSpacing(4)
            inner_v.setAlignment(Qt.AlignmentFlag.AlignTop)

            for r in self._robots:
                frame = QFrame()
                row = QHBoxLayout(frame)
                row.setContentsMargins(8, 4, 8, 4)
                row.setSpacing(8)

                icon = QLabel("🐕" if r.get("robot_type") == ROBOT_TYPE_GO2 else "🤖")
                icon.setFixedWidth(20)
                row.addWidget(icon)

                name_lbl = QLabel(r.get("name", "?"))
                name_lbl.setStyleSheet("font-weight: bold;")
                row.addWidget(name_lbl)

                addr = r.get("ip") or r.get("sn") or "?"
                addr_lbl = QLabel(addr)
                addr_lbl.setStyleSheet("color:#a6adc8; font-size:11px;")
                row.addWidget(addr_lbl)

                row.addStretch()

                key_lbl = QLabel(tr("✓ 含密钥") if r.get("aes_128_key") else tr("无密钥"))
                key_lbl.setStyleSheet(
                    "color:#a6e3a1; font-size:11px;" if r.get("aes_128_key")
                    else "color:#585b70; font-size:11px;")
                row.addWidget(key_lbl)

                inner_v.addWidget(frame)

            scroll.setWidget(inner)
            scroll.setMinimumHeight(160)
            root.addWidget(scroll, 1)

        name_row = QHBoxLayout()
        name_row.addWidget(QLabel(tr("配置名称：")))
        names = QComboBox()
        names.setEditable(True)
        names.addItems(sorted(self._existing))
        names.setCurrentIndex(-1)
        self._name_edit = names.lineEdit()
        self._name_edit.setText(default_name)
        self._name_edit.setPlaceholderText(tr("例：客厅3只 / 演出A组"))
        name_row.addWidget(names, 1)
        root.addLayout(name_row)

        self._hint_lbl = QLabel("")
        self._hint_lbl.setStyleSheet("color:#f9e2af; font-size:11px;")
        root.addWidget(self._hint_lbl)

        btn_row = QHBoxLayout()
        cancel = QPushButton(tr("取消"))
        ok_btn = QPushButton(tr("保存"))
        ok_btn.setObjectName("ok")
        ok_btn.setEnabled(bool(self._robots))
        def update_hint(text):
            overwrite = text.strip() in self._existing
            ok_btn.setText(tr("覆盖保存") if overwrite else tr("保存"))
            self._hint_lbl.setText(tr("保存后将直接替换同名配置中的全部设备。") if overwrite else "")
        self._name_edit.textChanged.connect(update_hint)
        update_hint(default_name)
        cancel.clicked.connect(self.reject)
        ok_btn.clicked.connect(self._on_ok)
        btn_row.addStretch()
        btn_row.addWidget(cancel)
        btn_row.addWidget(ok_btn)
        root.addLayout(btn_row)

    def _on_ok(self):
        name = self._name_edit.text().strip()
        if not name:
            self._hint_lbl.setText(tr("⚠ 请填写配置名称"))
            return
        self.config_name = name
        self.accept()


# ──────────────────────────────────────────────────────────
# ConfigPickerDialog — 选择一个已保存配置进行连接
# ──────────────────────────────────────────────────────────
class ConfigPickerDialog(QDialog):
    """单选一个已保存配置 → 连接此配置里的所有机器人。

    accepted 后通过 selected_config 取被选中的 dict（含 name / robots 列表）。
    """

    def __init__(self, config: ConfigManager, parent=None):
        super().__init__(parent)
        self.setWindowTitle(tr("配置连接"))
        self.setMinimumWidth(460)
        self.setMinimumHeight(360)
        self.setStyleSheet(_CONFIG_DIALOG_STYLE)
        self._config = config
        self._radios: List[tuple] = []  # (QRadioButton, cfg_dict, QFrame)
        self.selected_config: Optional[dict] = None
        self._btn_group = QButtonGroup(self)
        self._btn_group.setExclusive(True)
        self._build_ui()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(10)
        root.setContentsMargins(14, 14, 14, 14)

        saved = self._config.get_saved_configs()
        if not saved:
            empty = QLabel(tr(
                "还没有保存任何配置。\n\n"
                "先用 IP 添加 / 扫描添加把机器人加到列表，\n"
                "再点「💾 保存配置」给当前列表取名保存。"))
            empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
            empty.setStyleSheet("color:#585b70; font-size:13px;")
            root.addWidget(empty, 1)
        else:
            hint = QLabel(tr("共 {n} 个配置，选择一个连接：", n=len(saved)))
            hint.setStyleSheet("color:#a6adc8; font-size:12px;")
            root.addWidget(hint)

            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            inner = QWidget()
            inner_v = QVBoxLayout(inner)
            inner_v.setSpacing(4)
            inner_v.setAlignment(Qt.AlignmentFlag.AlignTop)

            self._rows = inner_v
            self._load_rows()

            scroll.setWidget(inner)
            root.addWidget(scroll, 1)

        btn_row = QHBoxLayout()
        cancel = QPushButton(tr("取消"))
        ok_btn = QPushButton(tr("连接此配置"))
        ok_btn.setObjectName("ok")
        ok_btn.setEnabled(bool(self._radios))
        cancel.clicked.connect(self.reject)
        ok_btn.clicked.connect(self._on_ok)
        btn_row.addStretch()
        btn_row.addWidget(cancel)
        btn_row.addWidget(ok_btn)
        root.addLayout(btn_row)

    def _load_rows(self, selected_name=None):
        for radio, _, frame in self._radios:
            self._btn_group.removeButton(radio)
            self._rows.removeWidget(frame)
            frame.deleteLater()
        self._radios.clear()
        for cfg in self._config.get_saved_configs():
            self._build_config_row(cfg, self._rows)
        if self._radios:
            current = next((radio for radio, cfg, _ in self._radios
                            if cfg["name"] == selected_name), self._radios[0][0])
            current.setChecked(True)

    def _edit_config(self, cfg):
        dialog = PresetEditorDialog(self._config, cfg, self)
        if dialog.exec():
            self._load_rows(dialog.config_name)

    def _build_config_row(self, cfg: dict, parent_layout: QVBoxLayout):
        frame = QFrame()
        outer = QVBoxLayout(frame)
        outer.setContentsMargins(8, 6, 8, 6)
        outer.setSpacing(4)

        # 顶行：单选 + 名字 + 数量 + 删除
        top = QHBoxLayout()
        top.setSpacing(8)

        radio = QRadioButton()
        self._btn_group.addButton(radio)
        top.addWidget(radio)

        name_lbl = QLabel(cfg.get("name", "?"))
        name_lbl.setTextFormat(Qt.TextFormat.PlainText)
        name_lbl.setStyleSheet("font-weight: bold; color: #cdd6f4;")
        top.addWidget(name_lbl)

        robots = cfg.get("robots", [])
        n_with_key = sum(1 for r in robots if r.get("aes_128_key"))
        count_lbl = QLabel(tr("{n} 台 · {k} 台含密钥",
                              n=len(robots), k=n_with_key))
        count_lbl.setStyleSheet("color:#a6adc8; font-size:11px;")
        top.addWidget(count_lbl)

        top.addStretch()

        edit_btn = QPushButton(tr("编辑配置"))
        edit_btn.setStyleSheet("padding:2px 8px;min-width:0;color:#89b4fa;")
        edit_btn.setFixedHeight(22)
        edit_btn.clicked.connect(lambda: self._edit_config(cfg))
        top.addWidget(edit_btn)

        del_btn = QPushButton(tr("删除"))
        del_btn.setStyleSheet(
            "QPushButton{background:#3d2535;color:#f38ba8;"
            "border:1px solid #7d3545;border-radius:3px;"
            "padding:2px 8px;font-size:11px;min-width:0;}"
            "QPushButton:hover{background:#4d2f40;}")
        del_btn.setFixedHeight(22)
        name = cfg.get("name", "")
        del_btn.clicked.connect(
            lambda _c, n=name, fr=frame, r=radio: self._delete_config(n, fr, r))
        top.addWidget(del_btn)
        outer.addLayout(top)

        # 子行：机器人列表（紧凑）
        for r in robots:
            key_str = tr("✓ 密钥") if r.get('aes_128_key') else tr("无密钥")
            sub = QLabel(
                f"  · {'🐕' if r.get('robot_type') == ROBOT_TYPE_GO2 else '🤖'} "
                f"{escape(r.get('name') or '?')}  "
                f"<span style='color:#585b70;'>{escape(r.get('ip') or r.get('sn') or '?')}</span>"
                f"  <span style='color:{'#a6e3a1' if r.get('aes_128_key') else '#585b70'};font-size:10px;'>"
                f"{key_str}</span>")
            sub.setStyleSheet("color:#a6adc8; font-size:11px;")
            outer.addWidget(sub)

        # 点 frame 任意处也能选中该 radio
        radio.toggled.connect(
            lambda checked, fr=frame: fr.setStyleSheet(
                "QFrame { background: #2a2a4e; border-radius: 4px; }"
                if checked else
                "QFrame { background: #252535; border-radius: 4px; }"))

        parent_layout.addWidget(frame)
        self._radios.append((radio, cfg, frame))

    def _delete_config(self, name: str, frame: QFrame, radio: QRadioButton):
        ret = QMessageBox.question(
            self, tr("删除配置"),
            tr("确定要删除配置「{name}」吗？此操作不可撤销。", name=name),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if ret != QMessageBox.StandardButton.Yes:
            return
        self._config.delete_saved_config(name)
        self._radios = [(r, c, f) for r, c, f in self._radios if c.get("name") != name]
        self._btn_group.removeButton(radio)
        frame.deleteLater()
        logger.info("ConfigPickerDialog: 删除配置 %s", name)

    def _on_ok(self):
        for radio, cfg, _frame in self._radios:
            if radio.isChecked():
                self.selected_config = cfg
                self.accept()
                return
        QMessageBox.information(self, tr("提示"), tr("请选择一个配置。"))


# ──────────────────────────────────────────────────────────
# _ToggleListWidget — 普通点击单选，Ctrl/Shift 扩展选择
# ──────────────────────────────────────────────────────────
class _ToggleListWidget(QListWidget):
    """Robot list with Qt's modifier selection and internal reordering."""
    orderChanged = pyqtSignal()   # 拖拽完成后发出

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
        self.setDefaultDropAction(Qt.DropAction.MoveAction)
        self.setDragEnabled(True)

    def dropEvent(self, event):
        super().dropEvent(event)
        self.orderChanged.emit()


# ──────────────────────────────────────────────────────────
# RobotListPanel — 左面板
# ──────────────────────────────────────────────────────────
class RobotListPanel(QWidget):
    selectionChanged = pyqtSignal(list)   # list[robot_id]

    def __init__(self, manager: RobotManager,
                 config: ConfigManager, parent=None):
        super().__init__(parent)
        self._mgr    = manager
        self._config = config
        self._item_map: Dict[str, QListWidgetItem] = {}
        self._widget_map: Dict[str, "RobotListItemWidget"] = {}
        self._auto_dlg: Optional[AutoAddDialog] = None
        self._pending_scan_sns: List[str] = []

        self._build_ui()
        self._connect_signals()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # 标题
        header = QWidget()
        header.setFixedHeight(40)
        header.setStyleSheet("background:#181825; border-bottom:1px solid #313244;")
        h_row = QHBoxLayout(header)
        h_row.setContentsMargins(10, 0, 10, 0)
        title = QLabel(tr("机器人列表"))
        title.setStyleSheet("color:#cdd6f4; font-weight:bold; font-size:14px;")
        h_row.addWidget(title)
        h_row.addStretch()

        # 🌐 语言切换按钮：显示的是"对面"的语言（点了就切）
        self._lang_btn = QPushButton(
            "🌐 EN" if get_language() == "zh" else "🌐 中")
        self._lang_btn.setFixedSize(52, 24)
        self._lang_btn.setToolTip(tr("切换语言"))
        self._lang_btn.setStyleSheet("""
            QPushButton { background:#2a2a3e; color:#cdd6f4;
                          border:1px solid #45475a; border-radius:4px;
                          font-size:11px; padding:0px; }
            QPushButton:hover { border-color:#89b4fa; }
        """)
        self._lang_btn.clicked.connect(self._on_lang_toggle)
        h_row.addWidget(self._lang_btn)

        root.addWidget(header)

        # 按钮容器：统一用 3 列 QGridLayout，所有按钮等宽填满左栏，
        # 避免之前 HBoxLayout + addStretch 造成的不对齐（第二排两个按钮中间
        # 出现一大截空白；各排长度不一）。
        btn_bar = QWidget()
        btn_bar.setStyleSheet("background:#1a1a2e;")
        btn_grid = QGridLayout(btn_bar)
        btn_grid.setContentsMargins(6, 6, 6, 6)
        btn_grid.setHorizontalSpacing(5)
        btn_grid.setVerticalSpacing(5)
        # 3 列等宽
        for c in range(3):
            btn_grid.setColumnStretch(c, 1)

        # 统一按钮高度，让三排看起来整齐
        _BTN_H = 28

        # ── 第 1 行：IP 添加 / 保存配置 / 配置连接 ──
        self._add_ip_btn   = QPushButton(tr("＋ IP 添加"))
        self._save_cfg_btn = QPushButton(tr("💾 保存配置"))
        self._saved_btn    = QPushButton(tr("📂 配置连接"))
        self._add_ip_btn.setStyleSheet(_LIST_BTN)
        self._save_cfg_btn.setStyleSheet(_SAVE_BTN)
        self._saved_btn.setStyleSheet(_SAVE_BTN)
        for b in (self._add_ip_btn, self._save_cfg_btn, self._saved_btn):
            b.setFixedHeight(_BTN_H)
        btn_grid.addWidget(self._add_ip_btn,   0, 0)
        btn_grid.addWidget(self._save_cfg_btn, 0, 1)
        btn_grid.addWidget(self._saved_btn,    0, 2)

        # ── 第 2 行：扫描添加 / 全选 / 删除（删除缩小到 1 列宽，比之前减半，
        # 避免误点；并且和上一排的「配置连接」对齐，视觉更整齐）──
        self._auto_add_btn = QPushButton(tr("📡 扫描添加"))
        self._sel_all_btn  = QPushButton(tr("☑ 全选"))
        self._auto_add_btn.setStyleSheet(_LIST_BTN)
        self._sel_all_btn.setStyleSheet(_LIST_BTN)
        self._sel_all_btn.setEnabled(False)
        self._del_btn = QPushButton(tr("🗑 删除"))
        self._del_btn.setStyleSheet(
            _DANGER_BTN.replace("padding: 5px 10px", "padding: 3px 6px"))
        self._del_btn.setEnabled(False)
        for b in (self._auto_add_btn, self._sel_all_btn, self._del_btn):
            b.setFixedHeight(_BTN_H)
        btn_grid.addWidget(self._auto_add_btn, 1, 0)
        btn_grid.addWidget(self._sel_all_btn,  1, 1)
        btn_grid.addWidget(self._del_btn,      1, 2)

        # ── 第 3 行：编辑 / 上移 / 下移 ──
        self._edit_btn = QPushButton(tr("✎ 编辑"))
        self._up_btn = QPushButton(tr("↑ 上移"))
        self._down_btn = QPushButton(tr("↓ 下移"))
        for b in (self._edit_btn, self._up_btn, self._down_btn):
            b.setStyleSheet(_LIST_BTN)
            b.setFixedHeight(_BTN_H)
        self._edit_btn.setEnabled(False)
        self._up_btn.setEnabled(False)
        self._down_btn.setEnabled(False)
        btn_grid.addWidget(self._edit_btn, 2, 0)
        btn_grid.addWidget(self._up_btn, 2, 1)
        btn_grid.addWidget(self._down_btn, 2, 2)

        # ── 第 4 行：编排 / 编排库 / 录制 ──
        _CHOREO_STYLE = """
            QPushButton {
                background: #2d1e4a; color: #cba6f7;
                border: 1px solid #5a3a8a; border-radius: 4px;
                padding: 4px 10px; font-size: 12px;
            }
            QPushButton:hover   { background: #3d2860; }
            QPushButton:pressed { background: #4d3270; }
        """
        _REC_IDLE = """
            QPushButton {
                background: #2d1e1e; color: #f38ba8;
                border: 1px solid #7d3a3a; border-radius: 4px;
                padding: 4px 10px; font-size: 12px;
            }
            QPushButton:hover   { background: #3d2828; }
            QPushButton:pressed { background: #4d3030; }
        """
        _REC_ACTIVE = """
            QPushButton {
                background: #7d2020; color: #ffffff;
                border: 1px solid #f38ba8; border-radius: 4px;
                padding: 4px 10px; font-size: 12px; font-weight: bold;
            }
            QPushButton:hover   { background: #8d2828; }
            QPushButton:pressed { background: #9d3030; }
        """
        self._choreo_btn = QPushButton(tr("🎬 编排"))
        self._choreo_btn.setStyleSheet(_CHOREO_STYLE)
        self._choreo_btn.setToolTip(tr(
            "打开编排编辑器：为多个机器人设计动作时间线，保存到 choreo_auto/"))

        self._lib_btn = QPushButton(tr("📂 编排库"))
        self._lib_btn.setStyleSheet(_CHOREO_STYLE)
        self._lib_btn.setToolTip(tr(
            "扫描 choreo_auto/ 目录，选择兼容的编排直接播放"))

        self._rec_btn = QPushButton(tr("⏺ 录制"))
        self._rec_btn.setStyleSheet(_REC_IDLE)
        self._rec_btn.setToolTip(tr(
            "开始录制：记录对所有机器人的操作，停止后保存为可回放的 JSON 文件"))
        self._rec_btn._style_idle   = _REC_IDLE
        self._rec_btn._style_active = _REC_ACTIVE

        for b in (self._choreo_btn, self._lib_btn, self._rec_btn):
            b.setFixedHeight(_BTN_H)
        btn_grid.addWidget(self._choreo_btn, 3, 0)
        btn_grid.addWidget(self._lib_btn,    3, 1)
        btn_grid.addWidget(self._rec_btn,    3, 2)

        root.addWidget(btn_bar)

        # 录制会话状态（不在 __init__ 初始化以便集中在一处）
        self._recording: Optional[RecordingSession] = None

        # 选中计数标签
        self._sel_count_lbl = QLabel("")
        self._sel_count_lbl.setStyleSheet(
            "color:#585b70; font-size:11px; padding: 0 6px 2px 6px;")
        self._sel_count_lbl.setAlignment(Qt.AlignmentFlag.AlignRight)
        root.addWidget(self._sel_count_lbl)

        # ── 列表（普通点击单选，Ctrl/Shift 或行复选框多选）──
        self._list = _ToggleListWidget()
        self._list.setStyleSheet("""
            QListWidget { background: #181825; border: none; outline: none; }
            QListWidget::item { border-bottom: 1px solid #252535; padding: 2px 0; }
            QListWidget::item:selected { background: #2a2a4e; }
            QListWidget::item:hover:!selected { background: #252535; }
        """)
        self._list.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._list.itemSelectionChanged.connect(self._on_selection_changed)
        self._list.orderChanged.connect(self._on_order_changed)
        self._list.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self._list.customContextMenuRequested.connect(self._on_list_context_menu)
        root.addWidget(self._list, 1)

        self._add_ip_btn.clicked.connect(self._on_add_ip)
        self._auto_add_btn.clicked.connect(self._on_auto_add)
        self._save_cfg_btn.clicked.connect(self._on_save_config)
        self._saved_btn.clicked.connect(self._on_config_connect)
        self._sel_all_btn.clicked.connect(self._on_select_all)
        self._del_btn.clicked.connect(self._on_delete)
        self._edit_btn.clicked.connect(self._on_edit)
        self._up_btn.clicked.connect(lambda: self._move_selected(-1))
        self._down_btn.clicked.connect(lambda: self._move_selected(1))
        self._choreo_btn.clicked.connect(self._on_open_choreo)
        self._lib_btn.clicked.connect(self._on_open_choreo_lib)
        self._rec_btn.clicked.connect(self._on_record_toggle)

    def _on_open_choreo(self):
        logger.info("[用户操作] 打开编排编辑器")
        ordered = self.get_ordered_robot_infos()
        dlg = ChoreoEditorDialog(
            self._mgr, self,
            ordered_robots=ordered,
            get_ordered_robots=self.get_ordered_robot_infos)
        dlg.exec()

    def _on_open_choreo_lib(self):
        logger.info("[用户操作] 打开编排库")
        dlg = ChoreoLibraryDialog(
            self._mgr, self,
            get_ordered_robots=self.get_ordered_robot_infos)
        dlg.exec()

    # ── 录制 ──────────────────────────────────────────────

    def _on_record_toggle(self):
        if self._recording is None:
            self._start_recording()
        else:
            self._stop_recording()

    def _start_recording(self):
        from backend import STATUS_CONNECTED
        # 录制保留完整设备列表顺序：每个位置都会成为一条轨道，
        # 没有操作到的位置自然是空轨道，文件里如实记录布局。
        robot_infos   = self.get_ordered_robot_infos()
        connected     = [r for r in robot_infos if r.status == STATUS_CONNECTED]

        if not robot_infos:
            QMessageBox.warning(self, tr("无法录制"),
                                tr("列表中没有机器人，请先添加并连接机器人。"))
            return
        if not connected:
            QMessageBox.warning(self, tr("注意"), tr(
                "当前没有已连接的机器人。录制会记录设备列表的布局，"
                "但至少需要连接一台机器人才能实际捕获动作。\n\n"
                "录制已开始，连接机器人后的操作将被记录。"))

        self._recording = RecordingSession(robot_infos)
        self._mgr.set_recording_hook(self._recording.on_event)
        self._rec_btn.setText(tr("⏹ 停止录制"))
        self._rec_btn.setStyleSheet(self._rec_btn._style_active)
        # 录制期间禁用编排/编排库，防止同时播放编排导致录制内容混乱
        self._choreo_btn.setEnabled(False)
        self._lib_btn.setEnabled(False)
        logger.info("[录制] 开始录制，机器人顺序：%s",
                    [f"#{i+1} {r.robot_type} {r.name}"
                     for i, r in enumerate(robot_infos)])

    def _stop_recording(self):
        if self._recording is None:
            return
        self._mgr.clear_recording_hook()
        self._recording.flush_joystick()

        self._rec_btn.setText(tr("⏺ 录制"))
        self._rec_btn.setStyleSheet(self._rec_btn._style_idle)
        self._choreo_btn.setEnabled(True)
        self._lib_btn.setEnabled(True)

        script = self._recording.build_script()
        self._recording = None

        # 如果录制期间没有任何操作，提示用户并跳过保存
        if not script.has_any_steps():
            logger.info("[录制] 录制内容为空，跳过保存")
            QMessageBox.information(
                self, tr("录制为空"), tr(
                "录制期间没有捕获到任何操作，未保存文件。\n"
                "请确认在录制期间有对机器人执行动作（移动、sport 指令等）。"))
            return

        # 保存（名字做一次过滤，防止里面的非法字符影响文件名或逃出目录）
        safe = _sanitize_filename(script.name)
        save_path = os.path.join(CHOREO_AUTO_DIR, f"{safe}.json")
        try:
            script.save(save_path)
        except Exception as e:
            QMessageBox.critical(self, tr("保存失败"), str(e))
            return

        logger.info("[录制] 录制完成，已保存：%s", save_path)

        box = QMessageBox(self)
        box.setWindowTitle(tr("录制完成"))
        box.setText(tr("录制已保存：\n{path}", path=save_path))
        box.setInformativeText(tr("是否立即在编排编辑器中打开以查看或继续编辑？"))
        box.setStandardButtons(
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        box.setDefaultButton(QMessageBox.StandardButton.Yes)
        if box.exec() == QMessageBox.StandardButton.Yes:
            loaded = ChoreoScript.load(save_path)
            dlg = ChoreoEditorDialog(
                self._mgr, self,
                initial_script=loaded,
                get_ordered_robots=self.get_ordered_robot_infos)
            dlg.exec()

    def _connect_signals(self):
        m = self._mgr
        m.robot_added.connect(self._on_robot_added)
        m.robot_removed.connect(self._on_robot_removed)
        updated_signal = getattr(m, "robot_updated", None)
        if updated_signal is not None:
            updated_signal.connect(self._on_robot_updated)
        m.robot_status_changed.connect(self._on_status_changed)
        m.robot_battery_updated.connect(self._on_battery_updated)
        m.scan_progress.connect(self._on_scan_progress)
        m.scan_finished.connect(self._on_scan_finished)

    def _on_robot_added(self, robot_id: str):
        robot = self._mgr.get_robot(robot_id)
        if not robot:
            return
        item   = QListWidgetItem()
        widget = RobotListItemWidget(robot)
        widget.reconnectRequested.connect(self._on_item_reconnect)
        widget.selectionToggled.connect(self._on_checkbox_selection)
        item.setSizeHint(QSize(0, max(56, widget.sizeHint().height() + 5)))
        item.setData(Qt.ItemDataRole.UserRole, robot_id)
        self._list.addItem(item)
        self._list.setItemWidget(item, widget)
        self._item_map[robot_id] = item
        self._widget_map[robot_id] = widget
        self._update_sel_all_btn()

    def _on_robot_updated(self, robot_id: str):
        item = self._item_map.get(robot_id)
        robot = self._mgr.get_robot(robot_id)
        if not item or not robot:
            return
        widget = self._widget_map.get(robot_id)
        if widget:
            widget.update_robot(robot)
            widget.update_battery(robot.battery)

    def _on_checkbox_selection(self, robot_id: str, checked: bool):
        item = self._item_map.get(robot_id)
        if item is None:
            return
        if checked:
            item.setSelected(True)
            self._list.setCurrentItem(item,
                QItemSelectionModel.SelectionFlag.NoUpdate)
        else:
            item.setSelected(False)

    def _on_order_changed(self):
        """拖拽排序后 Qt 会清掉 setItemWidget，重新绑定所有条目的 widget。
        同时重建 _item_map —— InternalMove 可能创建新的 QListWidgetItem 对象，
        旧引用会失效，必须用 item.data(UserRole) 里存储的 robot_id 来匹配。"""
        for i in range(self._list.count()):
            item = self._list.item(i)
            if item is None:
                continue
            rid = item.data(Qt.ItemDataRole.UserRole)
            if rid and rid in self._widget_map:
                self._item_map[rid] = item          # 刷新引用
                self._list.setItemWidget(item, self._widget_map[rid])
        self._on_selection_changed()

    def _move_selected(self, direction: int):
        selected = self._list.selectedItems()
        if len(selected) != 1:
            return
        source = self._list.row(selected[0])
        target = source + direction
        if target < 0 or target >= self._list.count():
            return
        destination = target if direction < 0 else target + 1
        if self._list.model().moveRows(QModelIndex(), source, 1,
                                       QModelIndex(), destination):
            self._on_order_changed()
            self._list.setCurrentRow(target,
                QItemSelectionModel.SelectionFlag.ClearAndSelect)

    def get_ordered_robot_ids(self) -> List[str]:
        """返回按列表视觉顺序排列的 robot_id 列表。"""
        result = []
        for i in range(self._list.count()):
            item = self._list.item(i)
            if item is None:
                continue
            rid = item.data(Qt.ItemDataRole.UserRole)
            if rid:
                result.append(rid)
        return result

    def get_ordered_robot_infos(self) -> List[RobotInfo]:
        """返回按列表视觉顺序排列的 RobotInfo 列表（编排按位置映射用）。"""
        infos: List[RobotInfo] = []
        for rid in self.get_ordered_robot_ids():
            r = self._mgr.get_robot(rid)
            if r is not None:
                infos.append(r)
        return infos

    def _on_item_reconnect(self, robot_id: str):
        robot = self._mgr.get_robot(robot_id)
        if robot:
            self._mgr.log_user_action(f"列表重连 [{robot.name}]")
            self._mgr.reconnect_robot(robot_id)

    def _on_robot_removed(self, robot_id: str):
        item = self._item_map.pop(robot_id, None)
        self._widget_map.pop(robot_id, None)
        if item:
            self._list.takeItem(self._list.row(item))
        self._update_sel_all_btn()
        self._on_selection_changed()

    def _on_status_changed(self, robot_id: str, status: str, error_msg: str):
        item = self._item_map.get(robot_id)
        if not item:
            return
        w = self._list.itemWidget(item)
        if isinstance(w, RobotListItemWidget):
            w.update_status(status, error_msg)
            robot = self._mgr.get_robot(robot_id)
            if status == STATUS_CONNECTED and robot:
                w.update_battery(robot.battery)

    def _on_battery_updated(self, robot_id: str, pct: int):
        # Ignore a queued reading after a disconnect, replacement or newer SOC.
        robot = self._mgr.get_robot(robot_id)
        w = self._widget_map.get(robot_id)
        if w and robot and robot.status == STATUS_CONNECTED and robot.battery == pct:
            w.update_battery(pct)

    def _on_selection_changed(self):
        sel   = self._list.selectedItems()
        total = self._list.count()
        has_sel = bool(sel)
        self._del_btn.setEnabled(has_sel)
        # 全选按钮：有机器人时始终可用
        self._sel_all_btn.setEnabled(total > 0)
        # 全选按钮文字随实时状态更新
        if total > 0 and len(sel) == total:
            self._sel_all_btn.setText(tr("☐ 全不选"))
        else:
            self._sel_all_btn.setText(tr("☑ 全选"))
        # 计数标签
        if has_sel:
            self._sel_count_lbl.setText(tr("已选 {n} / {t}", n=len(sel), t=total))
        else:
            self._sel_count_lbl.setText("")
        for rid, item in self._item_map.items():
            widget = self._widget_map.get(rid)
            if widget:
                widget.set_selected(item.isSelected())
        selected_rows = [self._list.row(item) for item in sel]
        selected_row = selected_rows[0] if len(sel) == 1 else -1
        self._edit_btn.setEnabled(len(sel) == 1)
        self._up_btn.setEnabled(len(sel) == 1 and selected_row > 0)
        self._down_btn.setEnabled(
            len(sel) == 1 and selected_row >= 0 and selected_row < total - 1)
        self._emit_selection()

    def _update_sel_all_btn(self):
        self._sel_all_btn.setEnabled(self._list.count() > 0)

    def _on_lang_toggle(self):
        cur = get_language()
        new = "en" if cur == "zh" else "zh"
        set_language(new)
        self._config.set_language(new)
        # 静态 QLabel/QPushButton 的 text 大多在构造时写入，热替换代价高，
        # 让用户重启：给个明确提示，不强制退出。
        ret = QMessageBox.question(
            self, tr("切换语言"),
            tr("语言已切换。") + "\n" + tr("重启后完全生效。") + "\n\n"
            + tr("现在退出？"),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if ret == QMessageBox.StandardButton.Yes:
            QApplication.instance().quit()

    def _emit_selection(self):
        self.selectionChanged.emit(self._selected_ids())

    def _selected_ids(self) -> List[str]:
        ids = []
        for index in range(self._list.count()):
            item = self._list.item(index)
            if item.isSelected():
                rid = item.data(Qt.ItemDataRole.UserRole)
                if rid:
                    ids.append(rid)
        return ids

    def _on_select_all(self):
        """全选：若已全选则取消全选（toggle）。"""
        total = self._list.count()
        sel   = len(self._list.selectedItems())
        if sel == total and total > 0:
            # 全部已选 → 取消全选
            logger.info("[用户操作] 取消全选")
            self._list.clearSelection()
            self._sel_all_btn.setText(tr("☑ 全选"))
        else:
            # 否则全选
            logger.info("[用户操作] 全选 (%d 台)", total)
            self._list.selectAll()
            self._sel_all_btn.setText(tr("☐ 全不选"))

    # ── 按钮处理 ──

    def _on_add_ip(self):
        logger.info("[用户操作] 点击 IP 手动添加")
        dlg = AddByIPDialog(config=self._config, parent=self)
        if dlg.exec() and dlg.result:
            r = dlg.result
            logger.info("[用户操作] 确认手动添加：name=%s type=%s ip=%s sn=%s aes=%s",
                        r["name"], r["robot_type"], r.get("ip"), r.get("sn"),
                        "*" * 8 if r.get("aes_128_key") else "(空)")
            # 不再自动写入 saved_robots —— 用户通过「保存配置」显式保存当前列表
            self._mgr.add_robot(
                name=r["name"], robot_type=r["robot_type"],
                ip=r.get("ip"), sn=r.get("sn"), token=r.get("token", ""),
                aes_128_key=r.get("aes_128_key", ""))

    def _on_auto_add(self):
        logger.info("[用户操作] 点击扫描添加")
        if self._auto_dlg and self._auto_dlg.isVisible():
            self._auto_dlg.raise_()
            return
        self._auto_dlg = AutoAddDialog(self._config, self)
        self._auto_dlg.scan_requested.connect(self._start_scan)
        if self._auto_dlg.exec():
            for dev in self._auto_dlg.selected_devices:
                logger.info("[用户操作] 扫描添加：name=%s type=%s ip=%s sn=%s",
                            dev["name"], dev["robot_type"], dev["ip"], dev.get("sn"))
                self._mgr.add_robot(
                    name=dev["name"], robot_type=dev["robot_type"],
                    ip=dev["ip"], sn=dev.get("sn"), token=dev.get("token", ""),
                    aes_128_key=dev.get("aes_128_key", ""))

    def _on_save_config(self):
        """保存当前机器列表（IP / SN / AES 密钥）为一个命名配置。"""
        logger.info("[用户操作] 点击保存配置")
        # 把当前列表里的机器人按可见顺序快照下来
        snapshot = [robot.preset_entry() for robot in self.get_ordered_robot_infos()]
        if not snapshot:
            QMessageBox.information(self, tr("提示"),
                tr("当前机器人列表为空，请先添加机器人再保存配置。"))
            return
        existing = [c.get("name", "") for c in self._config.get_saved_configs()]
        dlg = SaveConfigDialog(snapshot, existing_names=existing, parent=self)
        if dlg.exec() and dlg.config_name:
            if not self._config.save_config(dlg.config_name, snapshot):
                QMessageBox.warning(self, tr("保存当前配置"), tr("无法更新配置，请检查名称冲突和文件权限。"))
                return
            QMessageBox.information(self, tr("已保存"),
                tr("配置「{name}」已保存（{n} 台机器人）。",
                   name=dlg.config_name, n=len(snapshot)))

    def _on_config_connect(self):
        """从已保存的配置中选一个，遍历其中的 (ip, aes_128_key) 全部连接。"""
        logger.info("[用户操作] 点击配置连接")
        dlg = ConfigPickerDialog(self._config, self)
        if dlg.exec() and dlg.selected_config:
            cfg = dlg.selected_config
            robots = cfg.get("robots", [])
            logger.info("[用户操作] 加载配置「%s」：%d 台机器人",
                        cfg.get("name"), len(robots))
            for dev in robots:
                name = dev.get("name") or "?"
                robot_type = dev.get("robot_type")
                if not robot_type:
                    logger.warning("配置 %s 中机器人 %s 缺 robot_type，跳过",
                                   cfg.get("name"), name)
                    continue
                self._mgr.add_robot(
                    name=name, robot_type=robot_type,
                    ip=dev.get("ip") or None,
                    sn=dev.get("sn") or None,
                    token=dev.get("token", ""),
                    aes_128_key=dev.get("aes_128_key", ""))

    def _start_scan(self, sns: List[str], save: bool, timeout: float):
        self._pending_scan_sns = sns
        self._mgr.scan_network(timeout)

    def _on_scan_progress(self, msg: str):
        if self._auto_dlg:
            self._auto_dlg.on_scan_progress(msg)

    def _on_scan_finished(self, result: dict):
        if self._auto_dlg:
            self._auto_dlg.on_scan_finished(result, self._pending_scan_sns)

    def _on_delete(self):
        ids   = self._selected_ids()
        # 保持 id 和 robot 配对，过滤掉已不存在的
        pairs = [(i, self._mgr.get_robot(i)) for i in ids]
        pairs = [(i, r) for i, r in pairs if r]
        if not pairs:
            return
        names = [r.name for _, r in pairs]
        logger.info("[用户操作] 请求删除：%s", names)
        dlg = ConfirmDeleteDialog(names, self)
        if dlg.exec():
            for rid, robot in pairs:
                if robot.sn:
                    self._config.remove_robot_by_sn(robot.sn)
                    self._config.remove_saved_entry_by_sn(robot.sn)
                elif robot.cfg_id:
                    self._config.remove_saved_robot(robot.cfg_id)
                self._mgr.remove_robot(rid)

    def _on_list_context_menu(self, pos: QPoint):
        item = self._list.itemAt(pos)
        if item is None:
            return
        rid = item.data(Qt.ItemDataRole.UserRole)
        robot = self._mgr.get_robot(rid) if rid else None
        if not robot:
            return

        menu = QMenu(self)
        edit = menu.addAction(tr("✎ 编辑机器人…"))
        chosen = menu.exec(self._list.viewport().mapToGlobal(pos))
        if chosen is edit:
            self._on_edit(robot)

    def _on_edit(self, robot: Optional[RobotInfo] = None):
        if robot is None:
            ids = self._selected_ids()
            robot = self._mgr.get_robot(ids[0]) if len(ids) == 1 else None
        if not robot:
            return
        dlg = EditRobotDialog(robot, self, config=self._config)
        if not dlg.exec() or not dlg.result:
            return
        values = dlg.result
        self._mgr.update_robot(robot.id, **values)
        logger.info("[用户操作] 编辑机器人 [%s]", robot.name)

    def _edit_aes_key(self, robot: RobotInfo):
        from dialogs import UnitreeCloudLoginDialog
        if not robot.sn:
            QMessageBox.information(self, tr("需要 SN"), tr(
                "此机器人没有 SN，无法从云端拉取 AES 密钥。"
                "请先删除后用「IP 添加」重新创建并填写 SN。"))
            return
        dlg = UnitreeCloudLoginDialog(
            sn=robot.sn, robot_type=robot.robot_type,
            config=self._config, parent=self)
        if dlg.exec() and dlg.fetched_key:
            robot.aes_128_key = dlg.fetched_key
            if robot.cfg_id:
                self._config.update_saved_robot_aes_key(
                    robot.cfg_id, dlg.fetched_key)
            QMessageBox.information(self, tr("已更新"),
                tr("AES 密钥已更新，请尝试重新连接此机器人。"))
            logger.info("[用户操作] 已为 %s 更新 AES 密钥", robot.name)


# ──────────────────────────────────────────────────────────
# ActionButton（带日志的动作按钮）
# ──────────────────────────────────────────────────────────
class ActionButton(QPushButton):
    def __init__(self, label: str, callback, log_label: str = "",
                 manager: Optional[RobotManager] = None, parent=None):
        super().__init__(label, parent)
        self.setStyleSheet(_ACTION_BTN)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setFixedHeight(38)
        self._log_label  = log_label or label
        self._manager    = manager

        def _on_click():
            if self._manager:
                self._manager.log_user_action(f"点击动作按钮 [{self._log_label}]")
            callback()

        self.clicked.connect(_on_click)


# ──────────────────────────────────────────────────────────
# Go2ControlTab
# ──────────────────────────────────────────────────────────
class Go2ControlTab(QWidget):
    actionRequested = pyqtSignal(int, str)
    actionsStopped = pyqtSignal()

    def __init__(self, manager: RobotManager, parent=None):
        super().__init__(parent)
        self._mgr       = manager
        self._robot_ids : List[str] = []
        self._audio_list_request_id: Optional[int] = None
        self._upload_robot_id: Optional[str] = None
        self._audio_delete_target: Optional[tuple[str, str]] = None
        self._build_ui()

    def set_robots(self, ids: List[str]):
        if ids[:1] != self._robot_ids[:1]:
            self._audio_list_request_id = None
            self._audio_items.clear()
            self._audio_list_widget.clear()
            self._upload_controls.setVisible(bool(ids and ids[0] == self._upload_robot_id))
        self._robot_ids = ids
        self._stop_actions_btn.setEnabled(bool(ids))

    def _send(self, api_id: int, label: str):
        self._mgr.log_user_action(
            f"Go2 动作 [{label}(api_id={api_id})]",
            f"目标={self._robot_ids}")
        self.actionRequested.emit(api_id, label)
        self._mgr.send_sport_cmd(self._robot_ids, api_id)

    def _stop_actions(self):
        self.actionsStopped.emit()
        self._mgr.stop_go2_actions(self._robot_ids)

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(8)

        tabs = QTabWidget()
        for category, actions in GO2_ACTIONS.items():
            page = QWidget()
            grid = QGridLayout(page)
            grid.setSpacing(5)
            grid.setContentsMargins(4, 4, 4, 4)
            for idx, (api_id, label) in enumerate(actions):
                btn = ActionButton(tr(label),
                                   lambda a=api_id, lbl=label: self._send(a, lbl),
                                   log_label=label, manager=None)
                grid.addWidget(btn, idx // 3, idx % 3)
            tabs.addTab(page, tr(category))
        root.addWidget(tabs)

        self._stop_actions_btn = QPushButton(tr("停止动作"))
        self._stop_actions_btn.setStyleSheet(_ACTION_BTN)
        self._stop_actions_btn.setEnabled(False)
        self._stop_actions_btn.clicked.connect(self._stop_actions)
        root.addWidget(self._stop_actions_btn, alignment=Qt.AlignmentFlag.AlignLeft)

        # 高级设置
        adv = QGroupBox(tr("高级设置"))
        adv_v = QVBoxLayout(adv)
        adv_v.setSpacing(6)

        # LED 颜色
        color_row = QHBoxLayout()
        color_row.addWidget(QLabel(tr("LED 颜色：")))
        self._color_combo = QComboBox()
        for c, lbl in VUI_COLORS:
            self._color_combo.addItem(tr(lbl), c)
        self._color_combo.setFixedWidth(70)
        set_color_btn = QPushButton(tr("设置"))
        set_color_btn.setStyleSheet(_PRIMARY_BTN)
        set_color_btn.setFixedWidth(56)
        set_color_btn.clicked.connect(self._set_color)
        color_row.addWidget(self._color_combo)
        color_row.addWidget(set_color_btn)
        color_row.addStretch()
        adv_v.addLayout(color_row)

        # 亮度
        bright_row = QHBoxLayout()
        bright_row.addWidget(QLabel(tr("LED 亮度：")))
        self._bright_slider = QSlider(Qt.Orientation.Horizontal)
        self._bright_slider.setRange(0, 10)
        self._bright_slider.setValue(5)
        self._bright_slider.setFixedWidth(110)
        self._bright_lbl = QLabel("5")
        self._bright_lbl.setFixedWidth(18)
        self._bright_slider.valueChanged.connect(
            lambda v: self._bright_lbl.setText(str(v)))
        set_bright_btn = QPushButton(tr("设置"))
        set_bright_btn.setStyleSheet(_PRIMARY_BTN)
        set_bright_btn.setFixedWidth(56)
        set_bright_btn.clicked.connect(self._set_brightness)
        bright_row.addWidget(self._bright_slider)
        bright_row.addWidget(self._bright_lbl)
        bright_row.addWidget(set_bright_btn)
        bright_row.addStretch()
        adv_v.addLayout(bright_row)

        # 运动模式
        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel(tr("运动模式：")))
        normal_btn = QPushButton(tr("普通"))
        ai_btn     = QPushButton(tr("AI"))
        for b in (normal_btn, ai_btn):
            b.setStyleSheet(_PRIMARY_BTN)
            b.setFixedWidth(60)
        normal_btn.clicked.connect(lambda: (
            self._mgr.log_user_action("Go2 切换运动模式 [normal]"),
            self._mgr.send_motion_mode(self._robot_ids, "normal")))
        ai_btn.clicked.connect(lambda: (
            self._mgr.log_user_action("Go2 切换运动模式 [ai]"),
            self._mgr.send_motion_mode(self._robot_ids, "ai")))
        mode_row.addWidget(normal_btn)
        mode_row.addWidget(ai_btn)
        mode_row.addStretch()
        adv_v.addLayout(mode_row)

        root.addWidget(adv)

        # ── 音乐播放 ──
        music = QGroupBox(tr("音乐播放"))
        music_v = QVBoxLayout(music)
        music_v.setSpacing(6)

        # 音频上传进度与取消操作
        self._upload_controls = QWidget()
        upload_row = QHBoxLayout(self._upload_controls)
        upload_row.setContentsMargins(0, 0, 0, 0)
        self._upload_bar = QProgressBar()
        self._upload_bar.setFixedHeight(16)
        self._upload_bar.setStyleSheet(
            "QProgressBar { background:#181825; border:1px solid #313244; "
            "border-radius:4px; text-align:center; color:#cdd6f4; font-size:11px; }"
            "QProgressBar::chunk { background:#89b4fa; border-radius:3px; }")
        upload_row.addWidget(self._upload_bar, 1)
        self._cancel_upload_btn = QPushButton(tr("取消上传"))
        self._cancel_upload_btn.setStyleSheet(_DANGER_BTN)
        self._cancel_upload_btn.clicked.connect(self._cancel_upload)
        upload_row.addWidget(self._cancel_upload_btn)
        self._upload_controls.hide()
        music_v.addWidget(self._upload_controls)

        # 机器人内置音频（AudioHub）
        hub_lbl = QLabel(tr("机器人内置音频："))
        hub_lbl.setStyleSheet("color:#a6adc8; font-size:12px;")
        music_v.addWidget(hub_lbl)

        ctrl_row = QHBoxLayout()
        self._music_refresh_btn = QPushButton(tr("刷新列表"))
        self._music_refresh_btn.setStyleSheet(_PRIMARY_BTN)
        self._music_refresh_btn.clicked.connect(self._refresh_audio_list)
        self._music_play_btn = QPushButton(tr("▶ 播放"))
        self._music_play_btn.setStyleSheet(_PRIMARY_BTN)
        self._music_play_btn.clicked.connect(self._play_selected_audio)
        self._music_pause_btn = QPushButton(tr("⏸ 暂停"))
        self._music_pause_btn.setStyleSheet(_PRIMARY_BTN)
        self._music_pause_btn.clicked.connect(self._pause_audio)
        self._music_resume_btn = QPushButton(tr("⏵ 继续"))
        self._music_resume_btn.setStyleSheet(_PRIMARY_BTN)
        self._music_resume_btn.clicked.connect(self._resume_audio)
        self._music_upload_btn = QPushButton(tr("上传"))
        self._music_upload_btn.setStyleSheet(_PRIMARY_BTN)
        self._music_upload_btn.clicked.connect(self._upload_audio)
        self._music_delete_btn = QPushButton(tr("删除音频"))
        self._music_delete_btn.setStyleSheet(_DANGER_BTN)
        self._music_delete_btn.setEnabled(False)
        self._music_delete_btn.clicked.connect(self._delete_selected_audio)
        ctrl_row.addWidget(self._music_refresh_btn)
        ctrl_row.addWidget(self._music_play_btn)
        ctrl_row.addWidget(self._music_pause_btn)
        ctrl_row.addWidget(self._music_resume_btn)
        ctrl_row.addWidget(self._music_upload_btn)
        ctrl_row.addWidget(self._music_delete_btn)
        ctrl_row.addStretch()
        music_v.addLayout(ctrl_row)

        # 音频列表
        self._audio_list_widget = QListWidget()
        self._audio_list_widget.setFixedHeight(100)
        self._audio_list_widget.setStyleSheet(
            "QListWidget { background:#181825; color:#cdd6f4; "
            "border:1px solid #313244; border-radius:4px; font-size:12px; }"
            "QListWidget::item:selected { background:#45475a; }")
        self._audio_list_widget.doubleClicked.connect(self._play_selected_audio)
        self._audio_list_widget.currentRowChanged.connect(self._update_delete_audio_button)
        music_v.addWidget(self._audio_list_widget)

        self._audio_items: list = []  # [{name, uuid}, ...]
        root.addWidget(music)

        # 连接信号
        self._mgr.audio_list_result.connect(self._on_audio_list_result)
        self._mgr.audio_upload_progress.connect(self._on_upload_progress)
        self._mgr.audio_upload_done.connect(self._on_upload_done)
        self._mgr.audio_upload_cancelled.connect(self._finish_upload)
        self._mgr.audio_delete_done.connect(self._on_audio_delete_done)

    def _set_color(self):
        color = self._color_combo.currentData()
        self._mgr.log_user_action(f"Go2 设置 LED 颜色 [{color}]")
        self._mgr.send_vui_color(self._robot_ids, color, 5)

    def _set_brightness(self):
        level = self._bright_slider.value()
        self._mgr.log_user_action(f"Go2 设置 LED 亮度 [{level}]")
        self._mgr.send_vui_brightness(self._robot_ids, level)

    def _refresh_audio_list(self):
        if not self._robot_ids:
            return
        self._audio_list_request_id = self._mgr.next_audio_list_request_id()
        self._audio_list_widget.clear()
        self._audio_items.clear()
        self._audio_list_widget.addItem(tr("正在加载…"))
        self._mgr.fetch_audio_list(self._robot_ids[0], self._audio_list_request_id)

    def _on_audio_list_result(self, robot_id: str, items: list, error: str, request_id: int):
        if self._robot_ids[:1] != [robot_id] or request_id != self._audio_list_request_id:
            return
        self._audio_list_widget.clear()
        self._audio_items = items
        if error:
            item = QListWidgetItem(tr("获取音频列表失败：{err}", err=error))
            item.setToolTip(item.text())
            self._audio_list_widget.addItem(item)
            return
        if not items:
            self._audio_list_widget.addItem(tr("（无音频文件）"))
            return
        for item in items:
            self._audio_list_widget.addItem(item["name"])

    def _update_delete_audio_button(self):
        row = self._audio_list_widget.currentRow()
        self._music_delete_btn.setEnabled(
            self._audio_delete_target is None and 0 <= row < len(self._audio_items))

    def _delete_selected_audio(self):
        row = self._audio_list_widget.currentRow()
        if (not self._robot_ids or self._audio_delete_target is not None
                or not 0 <= row < len(self._audio_items)):
            return
        robot_id = self._robot_ids[0]
        item = self._audio_items[row]
        robot = self._mgr.get_robot(robot_id)
        answer = QMessageBox.question(
            self, tr("删除音频"),
            tr("确定从 {robot} 删除音频「{name}」吗？",
               robot=robot.name if robot else robot_id, name=item["name"]),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes or self._robot_ids[:1] != [robot_id]:
            return
        self._audio_delete_target = (robot_id, item["uuid"])
        self._update_delete_audio_button()
        self._mgr.delete_audio(robot_id, item["uuid"], item["name"])

    def _on_audio_delete_done(self, robot_id: str, audio_uuid: str, ok: bool, error: str):
        if self._audio_delete_target != (robot_id, audio_uuid):
            return
        self._audio_delete_target = None
        self._update_delete_audio_button()
        if self._robot_ids[:1] != [robot_id]:
            return
        if ok:
            self._refresh_audio_list()
        else:
            QMessageBox.warning(self, tr("音频删除失败"), error)

    def _play_selected_audio(self):
        if not self._robot_ids or not self._audio_items:
            return
        row = self._audio_list_widget.currentRow()
        if row < 0 or row >= len(self._audio_items):
            return
        item = self._audio_items[row]
        self._mgr.log_user_action(
            f"Go2 播放音频 [{item['name']}]",
            f"目标={self._robot_ids}")
        self._mgr.play_audio(self._robot_ids, item["uuid"], item["name"])

    def _pause_audio(self):
        if not self._robot_ids:
            return
        self._mgr.log_user_action("Go2 暂停音频", f"目标={self._robot_ids}")
        self._mgr.pause_audio(self._robot_ids)

    def _resume_audio(self):
        if not self._robot_ids:
            return
        self._mgr.log_user_action("Go2 恢复音频", f"目标={self._robot_ids}")
        self._mgr.resume_audio(self._robot_ids)

    # ── 机器人内置音频上传 ──

    def _upload_audio(self):
        if not self._robot_ids or self._upload_robot_id is not None:
            return
        robot_id = self._robot_ids[0]
        path, _ = QFileDialog.getOpenFileName(
            self, tr("选择音频文件"), "",
            tr("音频文件 (*.mp3 *.wav);;MP3 (*.mp3);;WAV (*.wav)"))
        if not path or self._robot_ids[:1] != [robot_id]:
            return
        self._upload_robot_id = robot_id
        self._upload_bar.setRange(0, 0)
        self._cancel_upload_btn.setText(tr("取消上传"))
        self._cancel_upload_btn.setEnabled(True)
        self._upload_controls.show()
        self._music_upload_btn.setEnabled(False)
        self._mgr.log_user_action(
            f"Go2 上传音频 [{os.path.basename(path)}]",
            f"目标={robot_id}")
        self._mgr.upload_audio(robot_id, path)

    def _cancel_upload(self):
        if self._upload_robot_id is None:
            return
        self._cancel_upload_btn.setText(tr("正在取消…"))
        self._cancel_upload_btn.setEnabled(False)
        self._mgr.cancel_audio_upload(self._upload_robot_id)

    def _on_upload_progress(self, robot_id: str, current: int, total: int):
        if robot_id != self._upload_robot_id:
            return
        self._upload_bar.setMaximum(total)
        self._upload_bar.setValue(current)
        self._upload_bar.setFormat(f"{current}/{total}")

    def _finish_upload(self, robot_id: str) -> bool:
        if robot_id != self._upload_robot_id:
            return False
        self._upload_robot_id = None
        self._upload_controls.hide()
        self._music_upload_btn.setEnabled(True)
        return True

    def _on_upload_done(self, robot_id: str, ok: bool, msg: str):
        if not self._finish_upload(robot_id) or self._robot_ids[:1] != [robot_id]:
            return
        if ok:
            self._refresh_audio_list()
        else:
            QMessageBox.warning(self, tr("音频上传失败"), msg)


# ──────────────────────────────────────────────────────────
# G1ControlTab
# ──────────────────────────────────────────────────────────
class G1ControlTab(QWidget):
    def __init__(self, manager: RobotManager, parent=None):
        super().__init__(parent)
        self._mgr       = manager
        self._robot_ids : List[str] = []
        self._build_ui()

    def set_robots(self, ids: List[str]):
        self._robot_ids = ids

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(8)

        arm_group = QGroupBox(tr("手臂动作"))
        arm_grid  = QGridLayout(arm_group)
        arm_grid.setSpacing(5)
        arm_grid.setContentsMargins(4, 8, 4, 4)
        for idx, (data, label) in enumerate(G1_ARM_ACTIONS):
            btn = ActionButton(
                tr(label),
                lambda d=data: self._mgr.send_g1_arm_action(self._robot_ids, d),
                log_label=label, manager=self._mgr)
            arm_grid.addWidget(btn, idx // 4, idx % 4)
        root.addWidget(arm_group)

        mode_group = QGroupBox(tr("运动模式"))
        mode_row   = QHBoxLayout(mode_group)
        mode_row.setSpacing(8)
        for code, label in G1_MOVE_MODES:
            btn = QPushButton(tr(label))
            btn.setStyleSheet(_PRIMARY_BTN)
            btn.clicked.connect(
                lambda checked, c=code, lbl=label: (
                    self._mgr.log_user_action(f"G1 切换模式 [{lbl}({c})]"),
                    self._mgr.send_g1_switch_mode(self._robot_ids, c)))
            mode_row.addWidget(btn)
        mode_row.addStretch()
        root.addWidget(mode_group)
        root.addStretch()


# ──────────────────────────────────────────────────────────
# LogPanel — 底部日志面板
# ──────────────────────────────────────────────────────────
class LogPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._build_ui()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # 标题栏
        bar = QWidget()
        bar.setFixedHeight(26)
        bar.setStyleSheet("background:#181825; border-top:1px solid #313244;")
        bar_row = QHBoxLayout(bar)
        bar_row.setContentsMargins(8, 0, 8, 0)

        self._toggle_btn = QToolButton()
        self._toggle_btn.setArrowType(Qt.ArrowType.DownArrow)
        self._toggle_btn.setStyleSheet("border:none; color:#89b4fa;")
        self._toggle_btn.clicked.connect(self._toggle)

        bar_lbl = QLabel(tr("日志"))
        bar_lbl.setStyleSheet("color:#89b4fa; font-size:12px;")

        self._log_path_lbl = QLabel("")
        self._log_path_lbl.setStyleSheet("color:#45475a; font-size:10px;")

        self._clear_btn = QPushButton(tr("清空"))
        self._clear_btn.setStyleSheet(
            "QPushButton{background:transparent;color:#585b70;border:none;font-size:11px;}"
            "QPushButton:hover{color:#a6adc8;}")
        self._clear_btn.setFixedHeight(20)
        self._clear_btn.clicked.connect(self._clear)

        bar_row.addWidget(self._toggle_btn)
        bar_row.addWidget(bar_lbl)
        bar_row.addWidget(self._log_path_lbl)
        bar_row.addStretch()
        bar_row.addWidget(self._clear_btn)
        root.addWidget(bar)

        self._log_edit = QTextEdit()
        self._log_edit.setReadOnly(True)
        self._log_edit.setFixedHeight(140)
        self._log_edit.setLineWrapMode(QTextEdit.LineWrapMode.WidgetWidth)
        root.addWidget(self._log_edit)

        self._expanded = True

    def set_log_path(self, path: str):
        self._log_path_lbl.setText(f"  →  {path}")
        self._log_path_lbl.setToolTip(path)

    def _toggle(self):
        self._expanded = not self._expanded
        self._log_edit.setVisible(self._expanded)
        self._toggle_btn.setArrowType(
            Qt.ArrowType.DownArrow if self._expanded else Qt.ArrowType.RightArrow)

    def _clear(self):
        self._log_edit.clear()

    def append(self, msg: str):
        # 按内容着色
        if "❌" in msg or "失败" in msg or "错误" in msg or "异常" in msg:
            color = "#f38ba8"
        elif "⚠" in msg or "警告" in msg or "跳过" in msg or "已取消" in msg or "中断" in msg:
            color = "#f9e2af"
        elif "✅" in msg or "✓" in msg or "成功" in msg or ("[MCP]" in msg and "完成" in msg):
            color = "#a6e3a1"
        elif "⏳" in msg or "▶" in msg or "发送" in msg or "正在" in msg:
            color = "#89b4fa"
        elif "🚨" in msg or "紧急" in msg:
            color = "#fab387"
        elif "用户操作" in msg or "[MCP]" in msg:
            color = "#cba6f7"
        else:
            color = "#a6adc8"

        self._log_edit.append(
            f'<span style="color:{color};">{escape(msg)}</span>')
        sb = self._log_edit.verticalScrollBar()
        sb.setValue(sb.maximum())


# ──────────────────────────────────────────────────────────
# ControlPanel — 右面板
# ──────────────────────────────────────────────────────────
class ControlPanel(QWidget):
    manual_control_requested = pyqtSignal()

    def __init__(self, manager: RobotManager, log_panel: LogPanel, parent=None):
        super().__init__(parent)
        self._mgr        = manager
        self._log        = log_panel
        self._robot_ids  : List[str] = []
        self._lx = self._ly = self._rx = self._ry = 0.0
        self._precision_future: Optional[Future] = None
        self._precision_robot_id: Optional[str] = None
        self._precision_stopping = False
        self._mapping_dialog: Optional[MappingDialog] = None
        self._pending_formation: Optional[str] = None
        self._manual_hold_future: Optional[Future] = None
        self._layout_startup: Optional[Future] = None
        self._input_context = None
        self._gesture_ready_hold = None
        self._pending_dance_resume = None
        self._dance_resume_timer = QTimer(self)
        self._dance_resume_timer.setSingleShot(True)
        self._dance_resume_timer.timeout.connect(self._resume_after_dance)

        # 100ms 定时器持续推送摇杆
        self._joystick_timer = QTimer(self)
        self._joystick_timer.setInterval(100)
        self._joystick_timer.timeout.connect(self._tick_joystick)

        self._build_ui()
        self._connect_signals()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # 顶部信息栏
        self._header = QWidget()
        self._header.setFixedHeight(44)
        self._header.setStyleSheet(
            "background:#181825; border-bottom:1px solid #313244;")
        h_row = QHBoxLayout(self._header)
        h_row.setContentsMargins(12, 0, 12, 0)
        self._header_lbl = QLabel(tr("请在左侧选择机器人"))
        self._header_lbl.setStyleSheet("color:#a6adc8; font-size:13px;")
        h_row.addWidget(self._header_lbl)
        h_row.addStretch()

        self._mapping_btn = QPushButton(tr("三维建图"))
        self._mapping_btn.setStyleSheet(_PRIMARY_BTN)
        self._mapping_btn.setToolTip(tr("手动采集 LiDAR 点云并打开离线三维视图"))
        self._mapping_btn.clicked.connect(self._open_mapping_dialog)
        h_row.addWidget(self._mapping_btn)

        self._reconnect_btn = QPushButton(tr("↺ 重连"))
        self._reconnect_btn.setStyleSheet(_PRIMARY_BTN)
        self._reconnect_btn.setVisible(False)
        self._reconnect_btn.clicked.connect(self._on_reconnect)
        h_row.addWidget(self._reconnect_btn)
        root.addWidget(self._header)

        self._safety_panel = Go2SafetyPanel(self._mgr, self)
        root.addWidget(self._safety_panel)
        self._live_preview = LivePreviewPanel(self._mgr)
        root.addWidget(self._live_preview)

        # 内容堆叠
        self._stack = QStackedWidget()

        # Page 0: 空状态
        empty = QWidget()
        ev    = QVBoxLayout(empty)
        ev.setAlignment(Qt.AlignmentFlag.AlignCenter)
        el = QLabel(tr("← 在左侧选择机器人\n"
                       "单选：显示该机器人全部控制\n"
                       "多选（Ctrl/Shift）：显示通用移动控制"))
        el.setAlignment(Qt.AlignmentFlag.AlignCenter)
        el.setStyleSheet("color:#45475a; font-size:13px; line-height:1.8;")
        ev.addWidget(el)
        self._stack.addWidget(empty)         # idx 0

        # Page 1: Go2
        self._go2_page = self._build_robot_page("go2")
        self._stack.addWidget(self._go2_page)  # idx 1

        # Page 2: G1
        self._g1_page = self._build_robot_page("g1")
        self._stack.addWidget(self._g1_page)   # idx 2

        # Page 3: 混合
        self._mixed_page = self._build_mixed_page()
        self._stack.addWidget(self._mixed_page) # idx 3

        root.addWidget(self._stack, 1)

    def _open_mapping_dialog(self):
        selected_ids = [
            rid for rid in self._robot_ids
            if (robot := self._mgr.get_robot(rid))
            and robot.is_go2 and robot.status == STATUS_CONNECTED
        ]
        if self._mapping_dialog is None:
            self._mapping_dialog = MappingDialog(
                self._mgr, selected_robot_ids=selected_ids, parent=self)
            alignment_signal = getattr(self._mapping_dialog, "alignment_confirmed", None)
            if alignment_signal is not None:
                alignment_signal.connect(self._on_ground_alignment_confirmed)
            finished_signal = getattr(self._mapping_dialog, "finished", None)
            if finished_signal is not None:
                finished_signal.connect(self._on_mapping_dialog_finished)
        else:
            self._mapping_dialog.select_robots(selected_ids)
        self._mapping_dialog.show()
        self._mapping_dialog.raise_()
        self._mapping_dialog.activateWindow()

    def _on_ground_alignment_confirmed(self, reference_id, _merged_map,
                                       transforms, _frames):
        reference = self._mgr.get_robot(reference_id)
        name = reference.name if reference else reference_id
        logger.info("[三维建图] 已确认点云配准，参考设备=%s，设备数=%d",
                    name, len(transforms))
        self._log.append(tr("已确认点云校准，可用于主界面多机控制和编排。"))
        if not self.isEnabled():
            self._pending_formation = None
            return
        if not self._mgr.can_hold_manual_relative_position(self._robot_ids):
            if self._pending_formation is not None:
                self._manual_hold_status.setText(
                    tr("本次校准未包含当前选中的所有设备，请重新校准。"))
            return
        pending = self._pending_formation
        self._pending_formation = None
        logger.info("主界面校准确认后继续挂起队形动作 pending=%r devices=%s",
                    pending, self._robot_ids)
        if pending == "review_straighten":
            self._auto_straighten()
        elif pending == "straighten":
            self._start_manual_formation(straighten=True)
        elif pending == "layout":
            self._open_formation_layout_dialog()
        else:
            self._manual_hold_check.setChecked(True)

    def _make_movement_panel(self, tag: str) -> MovementButtonPanel:
        panel = MovementButtonPanel()
        panel.gestureStarted.connect(self._begin_manual_gesture)
        panel.joystickChanged.connect(self._on_joystick_changed)
        panel.emergencyStop.connect(self._on_emergency_stop)  # ← 直接调后端
        setattr(self, f"_mvpanel_{tag}", panel)
        return panel

    def _build_robot_page(self, robot_type: str) -> QWidget:
        page = QWidget()
        v    = QVBoxLayout(page)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(6)

        move_group = QGroupBox(tr("移动控制 (W/S/A/D + Q/E 旋转 | Z/X 侧走 | Space 停止)"))
        mg_v       = QVBoxLayout(move_group)
        mg_v.setContentsMargins(4, 8, 4, 4)
        panel = self._make_movement_panel(robot_type)
        mg_v.addWidget(panel)
        if robot_type == "go2":
            hold_row = QHBoxLayout()
            self._manual_hold_check = QCheckBox(tr("保持相对位置"))
            self._manual_hold_check.toggled.connect(self._toggle_manual_hold)
            hold_row.addWidget(self._manual_hold_check)
            self._manual_calibrate_btn = QPushButton(tr("点云校准"))
            self._manual_calibrate_btn.setStyleSheet(_ACTION_BTN)
            self._manual_calibrate_btn.clicked.connect(self._open_mapping_dialog)
            hold_row.addWidget(self._manual_calibrate_btn)
            self._formation_layout_btn = QPushButton(tr("队形排布"))
            self._formation_layout_btn.setStyleSheet(_ACTION_BTN)
            self._formation_layout_btn.setToolTip(tr("在电脑上设置队形，让机器狗自动调整位置和朝向"))
            self._formation_layout_btn.clicked.connect(self._open_formation_layout_dialog)
            hold_row.addWidget(self._formation_layout_btn)
            self._auto_straighten_btn = QPushButton(tr("自动摆正"))
            self._auto_straighten_btn.setStyleSheet(_ACTION_BTN)
            self._auto_straighten_btn.setToolTip(tr("保持当前相对站位，只把各设备朝向对齐到基准设备"))
            self._auto_straighten_btn.clicked.connect(self._auto_straighten)
            hold_row.addWidget(self._auto_straighten_btn)
            self._manual_hold_stop_btn = QPushButton(tr("停止移动"))
            self._manual_hold_stop_btn.setStyleSheet(_ACTION_BTN)
            self._manual_hold_stop_btn.clicked.connect(self._stop_manual_hold_or_formation)
            hold_row.addWidget(self._manual_hold_stop_btn)
            hold_row.addStretch()
            mg_v.addLayout(hold_row)
            self._manual_hold_status = QLabel()
            self._manual_hold_status.setTextFormat(Qt.TextFormat.PlainText)
            self._manual_hold_status.setWordWrap(True)
            mg_v.addWidget(self._manual_hold_status)
            self._update_manual_hold_controls()

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(6)
        content_layout.addWidget(move_group)
        if robot_type == "go2":
            self._go2_tab = Go2ControlTab(self._mgr)
            self._go2_tab.actionRequested.connect(self._on_go2_action_requested)
            self._go2_tab.actionsStopped.connect(self._on_go2_actions_stopped)
            content_layout.addWidget(self._build_precision_group())
            content_layout.addWidget(self._go2_tab, 1)
        else:
            self._g1_tab = G1ControlTab(self._mgr)
            content_layout.addWidget(self._g1_tab, 1)
        scroll.setWidget(content)
        v.addWidget(scroll, 1)
        return page

    def _build_precision_group(self) -> QGroupBox:
        group = QGroupBox(tr("精细移动"))
        layout = QVBoxLayout(group)
        self._precision_inputs = PrecisionMoveInputs()
        self._precision_inputs.valueChanged.connect(self._update_precision_controls)
        layout.addWidget(self._precision_inputs)

        buttons = QHBoxLayout()
        self._precision_start_btn = QPushButton(tr("执行精细移动"))
        self._precision_start_btn.setStyleSheet(_PRIMARY_BTN)
        self._precision_start_btn.clicked.connect(self._start_precision_move)
        self._precision_stop_btn = QPushButton(tr("停止移动"))
        self._precision_stop_btn.setStyleSheet(_ACTION_BTN)
        self._precision_stop_btn.clicked.connect(self._cancel_precision_move)
        buttons.addWidget(self._precision_start_btn)
        buttons.addWidget(self._precision_stop_btn)
        buttons.addStretch()
        layout.addLayout(buttons)

        self._precision_status = QLabel()
        self._precision_status.setTextFormat(Qt.TextFormat.PlainText)
        self._precision_status.setWordWrap(True)
        layout.addWidget(self._precision_status)
        self._update_precision_controls()
        return group

    def _precision_target(self) -> Optional[RobotInfo]:
        if len(self._robot_ids) != 1:
            return None
        robot = self._mgr.get_robot(self._robot_ids[0])
        if robot and robot.is_go2 and robot.status == STATUS_CONNECTED:
            return robot
        return None

    def _update_precision_controls(self):
        available = self._precision_target() is not None
        running = self._precision_future is not None
        self._precision_inputs.setEnabled(available and not running)
        self._precision_start_btn.setEnabled(
            available and not running and any(self._precision_inputs.values()))
        self._precision_stop_btn.setEnabled(running and not self._precision_stopping)
        self._precision_start_btn.setToolTip("" if available else tr("请选择一台已连接的 Go2"))

    def _start_precision_move(self):
        robot = self._precision_target()
        distance_m, angle_deg, lateral_m = self._precision_inputs.values()
        if robot is None or self._precision_future is not None or not (distance_m or angle_deg or lateral_m):
            return
        panel = self.get_active_panel()
        if panel:
            panel.release_all()
        self._lx = self._ly = self._rx = self._ry = 0.0
        self._precision_robot_id = robot.id
        self._precision_future = self._mgr.start_precision_move(
            robot.id, distance_m, angle_deg, lateral_m=lateral_m,
            speed_mps=self._precision_inputs.speed())
        self._precision_status.setText(tr("正在精细移动…"))
        self._update_precision_controls()

    def _cancel_precision_move(self):
        if self._precision_future is None or self._precision_future.done() or self._precision_stopping:
            return
        self._precision_stopping = True
        self._mgr.cancel_precision_move(self._precision_robot_id)
        self._precision_status.setText(tr("正在停止移动…"))
        self._update_precision_controls()

    def _finish_precision_move(self):
        try:
            self._precision_future.result()
        except CancelledError:
            self._precision_status.setText(tr("已停止移动"))
        except Exception as exc:
            self._precision_status.setText(tr("精细移动失败：{msg}", msg=str(exc)))
        else:
            text = "已停止移动" if self._precision_stopping else "精细移动完成"
            self._precision_status.setText(tr(text))
        self._precision_future = None
        self._precision_robot_id = None
        self._precision_stopping = False
        self._update_precision_controls()

    def _build_mixed_page(self) -> QWidget:
        page = QWidget()
        v    = QVBoxLayout(page)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(6)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(6)

        note = QLabel(tr("ℹ️  同时选中了 Go2 和 G1 机器人 — 混合模式下仅显示移动控制"))
        note.setStyleSheet("color:#fab387; font-size:12px;")
        note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        content_layout.addWidget(note)

        move_group = QGroupBox(tr("移动控制（全部选中的机器人）"))
        mg_v       = QVBoxLayout(move_group)
        mg_v.setContentsMargins(4, 8, 4, 4)
        panel = self._make_movement_panel("mixed")
        mg_v.addWidget(panel)
        content_layout.addWidget(move_group)
        content_layout.addStretch()
        scroll.setWidget(content)
        v.addWidget(scroll, 1)
        return page

    def _connect_signals(self):
        self._mgr.robot_status_changed.connect(self._on_any_status_changed)
        self._mgr.command_result.connect(self._on_command_result)
        self._mgr.ground_alignment_changed.connect(self._on_manual_calibration_changed)
        self._mgr.relative_position_status.connect(self._on_manual_hold_status)
        self._mgr.relative_position_failed.connect(self._on_manual_hold_failed)
        self._mgr.relative_position_preempted.connect(self._on_manual_hold_preempted)
        self._mgr.local_adjustment_requested.connect(self._confirm_local_adjustment)

    def _update_manual_hold_controls(self):
        robots = [self._mgr.get_robot(rid) for rid in self._robot_ids]
        multi_go2 = len(robots) >= 2 and all(robot and robot.is_go2 for robot in robots)
        connected = multi_go2 and all(robot.status == STATUS_CONNECTED for robot in robots)
        calibrated = connected and self._mgr.can_hold_manual_relative_position(self._robot_ids)
        self._manual_hold_check.setVisible(multi_go2)
        self._manual_calibrate_btn.setVisible(multi_go2)
        self._manual_hold_stop_btn.setVisible(multi_go2)
        self._formation_layout_btn.setVisible(multi_go2)
        self._auto_straighten_btn.setVisible(multi_go2)
        self._manual_hold_status.setVisible(multi_go2)
        self._manual_hold_check.setEnabled(calibrated)
        self._manual_calibrate_btn.setEnabled(connected)
        self._manual_hold_stop_btn.setEnabled(self._manual_hold_check.isChecked())
        self._formation_layout_btn.setEnabled(connected)
        self._auto_straighten_btn.setEnabled(connected)
        if not self._manual_hold_check.isChecked():
            self._manual_hold_status.setText(tr(
                "已校准" if calibrated else
                "未校准：点击“队形排布”或“自动摆正”会自动打开点云校准" if connected else
                "相对位置保持需要所有设备已连接"))

    def _toggle_manual_hold(self, enabled):
        logger.info("主界面保持勾选变化 enabled=%s devices=%s",
                    enabled, self._robot_ids)
        self._stop_manual_hold_movement(stop_joystick=enabled)
        if enabled:
            self._cancel_pending_dance_resume("hold_enabled")
            try:
                self._manual_hold_future = self._mgr.start_manual_relative_position_hold(self._robot_ids)
            except Exception as exc:
                logger.exception("主界面保持启动失败")
                with QSignalBlocker(self._manual_hold_check):
                    self._manual_hold_check.setChecked(False)
                self._manual_hold_future = None
                self._update_manual_hold_controls()
                self._manual_hold_status.setText(tr("保持相对位置已停止：{error}", error=str(exc)))
                return
            self._manual_hold_status.setText(tr("正在等待所有 Go2 的有效位姿反馈…"))
        else:
            self._layout_startup = None
            self._mgr.cancel_relative_position_hold("manual")
            self._manual_hold_future = None
        self._update_manual_hold_controls()

    def _stop_manual_hold_movement(self, *, stop_joystick=False):
        if self._discard_stale_gesture():
            return
        pending_joystick_stop = (any((self._lx, self._ly, self._rx, self._ry))
                                 or getattr(self, "_zero_send_count", None) == 0)
        panel = self.get_active_panel()
        if panel:
            panel.release_all()
        if any((self._lx, self._ly, self._rx, self._ry)):
            self._on_joystick_changed(0.0, 0.0, 0.0, 0.0)
        if (stop_joystick and pending_joystick_stop and self._input_context
                and getattr(self, "_zero_send_count", 0) == 0):
            self._mgr.send_joystick(list(self._input_context), 0.0, 0.0, 0.0, 0.0,
                                    context=self._input_context)

    def _on_manual_calibration_changed(self):
        logger.info(
            "主界面校准变化，取消保持勾选 devices=%s was_checked=%s",
            self._robot_ids, self._manual_hold_check.isChecked())
        self._cancel_pending_dance_resume("calibration_changed")
        self._manual_hold_check.setChecked(False)
        self._update_manual_hold_controls()

    def _on_manual_hold_status(self, hold_id, message):
        logger.info("主界面保持状态 hold=%s message=%s checked=%s",
                    hold_id, message, self._manual_hold_check.isChecked())
        if hold_id == "manual" and self._manual_hold_check.isChecked():
            self._manual_hold_status.setText(message)

    def _on_manual_hold_failed(self, hold_id, error):
        logger.warning("主界面保持失败 hold=%s error=%s checked=%s",
                       hold_id, error, self._manual_hold_check.isChecked())
        if hold_id == "manual" and self._manual_hold_check.isChecked():
            self._manual_hold_check.setChecked(False)
            self._manual_hold_status.setText(tr("保持相对位置已停止：{error}", error=error))

    def _on_manual_hold_preempted(self, hold_id, message):
        logger.info("主界面保持被手动动作接管 hold=%s message=%s checked=%s",
                    hold_id, message, self._manual_hold_check.isChecked())
        if hold_id == "manual" and self._manual_hold_check.isChecked():
            self._manual_hold_check.setChecked(False)
            if self._pending_dance_resume is not None:
                self._manual_hold_status.setText(tr(
                    "舞蹈动作执行中，相对位置保持已暂停；完成后将自动恢复并返回原队形。"))
            else:
                self._manual_hold_status.setText(message)

    def _cancel_pending_dance_resume(self, reason):
        pending = self._pending_dance_resume
        if pending is None:
            return
        self._pending_dance_resume = None
        self._dance_resume_timer.stop()
        logger.info("取消舞蹈后自动恢复保持 reason=%s devices=%s",
                    reason, pending.get("ids"))

    def _on_go2_actions_stopped(self):
        self._cancel_pending_dance_resume("stop_actions")

    def _on_go2_action_requested(self, api_id, label):
        # Snapshot the formation before the dance.  Post-dance poses must never
        # become the new target, otherwise displacements would be remembered
        # instead of being corrected back to the pre-dance relative layout.
        dance_ids = {aid for aid, _name in GO2_ACTIONS.get("舞蹈动作", ())}
        if api_id not in dance_ids:
            self._cancel_pending_dance_resume(f"action:{label}")
            return
        delay_ms = get_sport_duration_ms(api_id) + 1500
        pending = self._pending_dance_resume
        if pending is not None:
            pending["api_id"], pending["label"] = api_id, label
            self._dance_resume_timer.start(delay_ms)
            logger.info("舞蹈动作接续，重置自动恢复计时 api_id=%s devices=%s delay_ms=%s",
                        api_id, pending["ids"], delay_ms)
            return
        if not hasattr(self, "_manual_hold_check") or not self._manual_hold_check.isChecked():
            return
        if self._hold_is_starting():
            logger.info("舞蹈开始时保持任务仍在启动，跳过自动恢复 api_id=%s", api_id)
            return
        ids = list(self._robot_ids)
        reference = self._formation_reference()
        slots = self._mgr.manual_relative_slots(ids, reference)
        if slots is None:
            logger.info("舞蹈开始时未取得保持槽位，跳过自动恢复 api_id=%s devices=%s",
                        api_id, ids)
            return
        layout = {
            rid: (slot.forward_m, slot.left_m, slot.yaw_deg)
            for rid, slot in slots.items()
        }
        self._pending_dance_resume = {
            "ids": ids, "reference": reference, "layout": layout,
            "api_id": api_id, "label": label,
        }
        self._dance_resume_timer.start(delay_ms)
        logger.info("舞蹈动作期间暂停保持，计划自动恢复 api_id=%s label=%s devices=%s "
                    "reference=%s layout=%r delay_ms=%s",
                    api_id, label, ids, reference, layout, delay_ms)

    def _resume_after_dance(self):
        pending = self._pending_dance_resume
        if pending is None:
            return
        self._pending_dance_resume = None
        ids, reference = pending["ids"], pending["reference"]
        logger.info("舞蹈结束，准备恢复保持并返回原队形 devices=%s reference=%s layout=%r",
                    ids, reference, pending["layout"])
        if ids != self._robot_ids:
            logger.info("舞蹈自动恢复取消：选择设备已变化 expected=%s actual=%s",
                        ids, self._robot_ids)
            return
        if self._manual_hold_check.isChecked():
            logger.info("舞蹈自动恢复跳过：保持已被手动重新启用 devices=%s", ids)
            return
        if self._formation_reference() != reference:
            logger.info("舞蹈自动恢复取消：参考设备已变化 expected=%s actual=%s",
                        reference, self._formation_reference())
            return
        if not self._mgr.can_hold_manual_relative_position(ids):
            self._manual_hold_status.setText(tr(
                "舞蹈已结束，但连接或校准暂不可用，未自动恢复保持。"))
            return
        self._start_manual_formation(layout=pending["layout"], prompt_local=False)
        self._manual_hold_status.setText(tr(
            "舞蹈结束，正在自动恢复保持并返回原队形…"))

    def _stop_manual_hold_or_formation(self):
        self.manual_control_requested.emit()
        self._pending_formation = None
        if self._layout_startup is not None:
            self._manual_hold_check.setChecked(False)
            return
        logger.info("主界面用户点击停止移动/队形 devices=%s hold_checked=%s",
                    self._robot_ids, self._manual_hold_check.isChecked())
        self._cancel_pending_dance_resume("user_stop")
        self._stop_manual_hold_movement()
        self._mgr.cancel_manual_formation(self._robot_ids)

    def _formation_reference(self):
        state = self._mgr._manual_hold_state
        if state is not None and tuple(state["robot_ids"]) == tuple(self._robot_ids):
            return state["reference_id"]
        alignment = self._mgr.ground_alignment
        if alignment and alignment[0] in self._robot_ids:
            return alignment[0]
        return self._robot_ids[0]

    def _formation_names(self):
        names = {}
        for rid in self._robot_ids:
            robot = self._mgr.get_robot(rid)
            names[rid] = robot.name if robot else rid
        return names

    def _hold_is_starting(self):
        return self._manual_hold_future is not None and not self._manual_hold_future.done()

    def _queue_formation_after_calibration(self, action):
        logger.info("主界面队形入口动作挂起等校准 action=%s devices=%s",
                    action, self._robot_ids)
        self._pending_formation = action
        self._manual_hold_status.setText(
            tr("请先完成点云校准；确认后会自动继续。"))
        self._open_mapping_dialog()

    def _on_mapping_dialog_finished(self, _result):
        if self._pending_formation is not None:
            logger.info("主界面关闭校准窗口，取消挂起队形动作 action=%s",
                        self._pending_formation)
            self._pending_formation = None
            self._manual_hold_status.setText(tr("已取消校准后的自动队形流程。"))

    def _open_formation_layout_dialog(self):
        logger.info(
            "主界面队形排布入口 devices=%s calibrated=%s hold_checked=%s "
            "hold_future_pending=%s",
            self._robot_ids,
            self._mgr.can_hold_manual_relative_position(self._robot_ids),
            self._manual_hold_check.isChecked(), self._hold_is_starting())
        if self._hold_is_starting() or self._layout_startup is not None:
            logger.info("主界面队形排布被阻止 reason=hold_starting")
            self._manual_hold_status.setText(tr("保持任务正在启动，请稍后再试"))
            return
        if not self._mgr.can_hold_manual_relative_position(self._robot_ids):
            self._queue_formation_after_calibration("layout")
            return
        if not self._manual_hold_check.isChecked():
            # Calibration transforms alone do not tell us which side the
            # follower is on. Start a stationary hold to get actual positions.
            self._manual_hold_check.setChecked(True)
            self._layout_startup = self._manual_hold_future
            if self._layout_startup is not None:
                self._manual_hold_status.setText(tr("正在读取当前站位，收到位姿后打开队形排布…"))
            return
        self._edit_current_formation(temporary=False)

    def _edit_current_formation(self, *, temporary):
        ids = list(self._robot_ids)
        hold = self._mgr._manual_hold_state
        stale = tr("当前站位不可用或已变化，请等待位姿稳定后重新打开队形排布。")

        def cancel(message=None):
            # Never release a previously active hold or a replacement session.
            if temporary and self._mgr._manual_hold_state is hold and ids == self._robot_ids:
                self._manual_hold_check.setChecked(False)
            if message:
                self._manual_hold_status.setText(message)

        if not self.isEnabled() or hold is None:
            return cancel(stale)
        if hold["moving"] or hold["formation_spec"] is not None:
            return cancel(tr("请先停止当前移动或队形调整。"))
        reference_id = self._formation_reference()
        slots = self._mgr.manual_relative_slots(ids, reference_id)
        if slots is None:
            return cancel(stale)
        try:
            dialog = FormationLayoutDialog(
                ids, self._formation_names(), reference_id, self, current_slots=slots)
        except ValueError:
            return cancel(stale)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return cancel()
        # Qt keeps delivering disconnect, calibration and stop events while
        # the editor is open. A stale preview must not start another hold.
        if (not self.isEnabled() or ids != self._robot_ids or self._mgr._manual_hold_state is not hold
                or not self._manual_hold_check.isChecked() or hold["moving"]
                or hold["formation_spec"] is not None):
            return cancel(stale)
        current = self._mgr.manual_relative_slots(ids, reference_id)
        if current is None or current.keys() != slots.keys() or any(
                math.hypot(current[rid].forward_m - slot.forward_m,
                           current[rid].left_m - slot.left_m) > .05
                or abs(math.remainder(current[rid].yaw_deg - slot.yaw_deg, 360)) > 3.
                for rid, slot in slots.items()):
            return cancel(stale)
        options = {}
        if dialog.mode == "layout" and len(ids) == 2:
            follower = next(rid for rid in ids if rid != reference_id)
            approved = getattr(dialog, "column_start", None)
            if isinstance(approved, FormationSlot):
                if (approved != slots[follower] or not plan_column_transition(
                        current[follower], dialog.layout[follower])):
                    return cancel(stale)
                options["column_start"] = approved
        if not self._start_manual_formation(layout=dialog.layout, straighten=dialog.mode == "straighten",
                                            **options):
            cancel(self._manual_hold_status.text())

    def _auto_straighten(self):
        logger.info(
            "主界面自动摆正入口 devices=%s calibrated=%s hold_checked=%s "
            "hold_future_pending=%s",
            self._robot_ids,
            self._mgr.can_hold_manual_relative_position(self._robot_ids),
            self._manual_hold_check.isChecked(), self._hold_is_starting())
        if self._hold_is_starting() or self._layout_startup is not None:
            logger.info("主界面自动摆正被阻止 reason=hold_starting")
            self._manual_hold_status.setText(tr("保持任务正在启动，请稍后再试"))
            return
        ids = list(self._robot_ids)
        if self._needs_local_adjustment_confirmation():
            # Ask once with live headings and per-device read-back, after
            # calibration. Do not stack a generic question on top of it.
            if self._mgr.can_hold_manual_relative_position(ids):
                self._start_manual_formation(straighten=True, prompt_local=True)
            else:
                self._queue_formation_after_calibration("review_straighten")
            return
        hold = self._mgr._manual_hold_state
        connections = [getattr(self._mgr.get_robot(rid), "conn", None) for rid in ids]
        reply = QMessageBox.question(
            self, tr("自动摆正"),
            tr("将保持当前相对站位，把所有设备朝向对齐到基准设备。\n"
               "若尚未校准，会先打开点云校准；确认校准后自动继续。\n"
               "调整期间不会自动关闭避障。请确认设备与目标路线周围没有障碍。\n"
               "机器人会以低速自动移动，确定继续吗？"),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        logger.info("主界面自动摆正确认 reply=%s", reply.name if hasattr(reply, "name") else reply)
        if reply != QMessageBox.StandardButton.Yes:
            return
        if (not self.isEnabled() or self._robot_ids != ids or self._mgr._manual_hold_state is not hold
                or any(conn is None or not (robot := self._mgr.get_robot(rid)) or robot.conn is not conn
                       or robot.status != STATUS_CONNECTED for rid, conn in zip(ids, connections))):
            self._manual_hold_status.setText(tr(
                "当前站位不可用或已变化，请等待位姿稳定后重新打开队形排布。"))
            return
        if self._mgr.can_hold_manual_relative_position(self._robot_ids):
            self._start_manual_formation(straighten=True)
        else:
            self._queue_formation_after_calibration("straighten")

    def _confirm_local_adjustment(self, request):
        from formation_dialog import LocalAdjustmentDialog

        def current():
            hold = self._mgr._manual_hold_state
            return (not request.decision.done() and self.isEnabled() and self._manual_hold_check.isChecked()
                    and tuple(self._robot_ids) == request.robot_ids and hold is not None
                    and hold.get("pending_local_adjustment") is request)

        if not current():
            request.decision.cancel()
            return
        dialog = LocalAdjustmentDialog(request, self._formation_names(), self)
        timer = QTimer(dialog)
        timer.setInterval(100)
        timer.timeout.connect(lambda: None if current() else dialog.reject())

        def finished(result):
            timer.stop()
            accepted = result == QDialog.DialogCode.Accepted and current()
            try:
                request.decision.set_result(accepted)
            except InvalidStateError:
                pass  # A stop, stale pose or timeout already revoked the request.
            dialog.deleteLater()

        dialog.finished.connect(finished)
        timer.start()
        dialog.open()

    def _needs_local_adjustment_confirmation(self):
        return len(self._robot_ids) == 2 and any(
            not self._mgr.avoidance_state(rid).verified_on for rid in self._robot_ids)

    def _start_manual_formation(self, *, layout=None, straighten=False, column_start=None,
                                prompt_local=None) -> bool:
        if not self.isEnabled():
            return False
        self.manual_control_requested.emit()
        self._cancel_pending_dance_resume("formation_request")
        logger.info(
            "主界面开始队形请求 mode=%s layout=%r devices=%s reference=%s "
            "calibrated=%s hold_checked=%s hold_future_pending=%s",
            "straighten" if straighten else "layout", layout,
            self._robot_ids, self._formation_reference(),
            self._mgr.can_hold_manual_relative_position(self._robot_ids),
            self._manual_hold_check.isChecked(), self._hold_is_starting())
        if self._hold_is_starting():
            logger.info("主界面队形请求被阻止 reason=hold_starting")
            self._manual_hold_status.setText(tr("保持任务正在启动，请稍后再试"))
            return False
        if not self._mgr.can_hold_manual_relative_position(self._robot_ids):
            logger.warning("主界面队形请求被阻止 reason=not_calibrated devices=%s",
                           self._robot_ids)
            self._manual_hold_status.setText(tr("请先校准当前选中的所有 Go2"))
            return False
        self._stop_manual_hold_movement(stop_joystick=True)
        # A released key may still own valid hold tickets. Its neutral input
        # must not brake the new formation at every 100 ms joystick tick.
        self._input_context = None
        was_checked = self._manual_hold_check.isChecked()
        if not was_checked:
            with QSignalBlocker(self._manual_hold_check):
                self._manual_hold_check.setChecked(True)
        try:
            options = {"column_start": column_start} if column_start is not None else {}
            if prompt_local is None:
                prompt_local = self._needs_local_adjustment_confirmation()
            if len(self._robot_ids) == 2:
                options["prompt_local"] = prompt_local
            self._manual_hold_future = self._mgr.start_manual_formation(
                self._robot_ids, layout=layout, straighten=straighten,
                disable_avoidance=False, **options)
        except Exception as exc:
            logger.exception(
                "主界面队形请求提交失败 mode=%s devices=%s",
                "straighten" if straighten else "layout", self._robot_ids)
            if not was_checked:
                with QSignalBlocker(self._manual_hold_check):
                    self._manual_hold_check.setChecked(False)
            self._manual_hold_status.setText(tr("队形调整未开始。{error}", error=str(exc)))
            return False
        logger.info(
            "主界面队形请求已提交 mode=%s devices=%s future=%r",
            "straighten" if straighten else "layout", self._robot_ids,
            self._manual_hold_future)
        self._manual_hold_status.setText(tr("正在准备队形调整…"))
        self._update_manual_hold_controls()
        return True

    # ── 公开 API ──

    def on_selection_changed(self, robot_ids: List[str]):
        selection_changed = self._robot_ids != robot_ids
        self._stop_manual_hold_movement(stop_joystick=selection_changed)
        if selection_changed:
            self._cancel_pending_dance_resume("selection_changed")
            self._manual_hold_check.setChecked(False)
            self._pending_formation = None
            self._input_context = None
        self._robot_ids = robot_ids
        self._safety_panel.set_selection(robot_ids)
        self._update_manual_hold_controls()
        self._update_live_preview()
        if self._precision_robot_id is not None and robot_ids != [self._precision_robot_id]:
            self._cancel_precision_move()
        self._update_precision_controls()

        if not robot_ids:
            self._go2_tab.set_robots([])
            self._stack.setCurrentIndex(0)
            self._header_lbl.setText(tr("请在左侧选择机器人"))
            self._reconnect_btn.setVisible(False)
            if self._precision_future is None:
                self._joystick_timer.stop()
            return

        robots = [self._mgr.get_robot(i) for i in robot_ids
                  if self._mgr.get_robot(i)]
        types  = {r.robot_type for r in robots}
        names  = "、".join(r.name for r in robots[:3])
        if len(robots) > 3:
            names += tr(" 等 {n} 台", n=len(robots))
        self._header_lbl.setText(names)

        any_bad = any(r.status in (STATUS_ERROR, STATUS_DISCONNECTED)
                      for r in robots)
        self._reconnect_btn.setVisible(any_bad)

        go2_ids = [r.id for r in robots if r.is_go2]
        g1_ids  = [r.id for r in robots if r.is_g1]

        all_go2 = types == {ROBOT_TYPE_GO2}
        self._go2_tab.set_robots(go2_ids if all_go2 else [])
        if all_go2:
            self._stack.setCurrentIndex(1)
        elif len(types) == 1 and ROBOT_TYPE_G1 in types:
            self._g1_tab.set_robots(g1_ids)
            self._stack.setCurrentIndex(2)
        else:
            self._stack.setCurrentIndex(3)

        self._joystick_timer.start()

    def _update_live_preview(self):
        robot = self._mgr.get_robot(self._robot_ids[0]) if len(self._robot_ids) == 1 else None
        if robot is None:
            self._live_preview.set_robot(None, False, False)
        else:
            self._live_preview.set_robot(robot.id, robot.status == STATUS_CONNECTED, robot.is_go2)

    def get_active_panel(self) -> Optional[MovementButtonPanel]:
        idx = self._stack.currentIndex()
        if idx == 1:
            return getattr(self, "_mvpanel_go2", None)
        if idx == 2:
            return getattr(self, "_mvpanel_g1", None)
        if idx == 3:
            return getattr(self, "_mvpanel_mixed", None)
        return None

    # ── 摇杆 ──

    def _on_joystick_changed(self, lx: float, ly: float, rx: float, ry: float):
        if self._discard_stale_gesture():
            return
        if self._input_context is None and any((lx, ly, rx, ry)):
            self._begin_manual_gesture()
        was_active = any((self._lx, self._ly, self._rx))
        active = any((lx, ly, rx))
        self._lx, self._ly, self._rx, self._ry = lx, ly, rx, ry
        if was_active and not active and self._manual_hold_check.isChecked() and self._manual_hold_future is None:
            self._mgr.update_manual_relative_position_input(self._robot_ids, 0.0, 0.0, 0.0,
                                                            context=self._input_context)
        if lx != 0.0 or ly != 0.0 or rx != 0.0 or ry != 0.0:
            self._zero_send_count = 0
            if self._precision_robot_id in self._robot_ids:
                self._cancel_precision_move()
        if (active != was_active and not self._manual_hold_check.isChecked()
                and self._input_context and self.isEnabled()):
            # Send both edges now. The 100 ms timer only sustains the gesture
            # and repeats neutral, so a quick tap cannot be missed entirely.
            self._send_direct_joystick()

    def _begin_manual_gesture(self):
        self.manual_control_requested.emit()
        future = self._manual_hold_future
        self._gesture_ready_hold = future if future is not None and future.done() else None
        ids = [rid for rid in self._robot_ids if (robot := self._mgr.get_robot(rid))
               and robot.status == STATUS_CONNECTED]
        self._input_context = self._mgr.begin_manual_gesture(ids)
        if self._input_context and not self._manual_hold_check.isChecked():
            self._update_manual_hold_controls()
        # A tap can start and end between joystick ticks. Revoke the previewed
        # route on press, even if the controller only ever sees the release.
        hold = self._mgr._manual_hold_state
        if (self._input_context and self._manual_hold_check.isChecked()
                and hold is not None and not hold.get("mcp_control")
                and tuple(hold["robot_ids"]) == tuple(ids)
                and (hold.get("formation_spec") is not None or self._hold_is_starting())):
            self._mgr.cancel_manual_formation(ids)

    def _discard_stale_gesture(self):
        ctx = self._input_context
        if ctx is None or self._mgr.motion_context_current(ctx):
            return False
        self._input_context = None
        self._lx = self._ly = self._rx = self._ry = 0.
        self._zero_send_count = 4
        panel = self.get_active_panel()
        if panel:
            with QSignalBlocker(panel):
                panel.release_all()
        # Stop only still-owned members, never the new owner of a reused ID.
        remaining = {rid: t for rid, t in ctx.items() if self._mgr.motion_context_current({rid: t})}
        if remaining:
            self._mgr.send_joystick(list(remaining), 0., 0., 0., 0., context=remaining)
        return True

    def _tick_joystick(self):
        if self._precision_future is not None and self._precision_future.done():
            self._finish_precision_move()
        if self._discard_stale_gesture():
            return

        if self._manual_hold_check.isChecked():
            if self._manual_hold_future is not None:
                if not self._manual_hold_future.done():
                    return
                try:
                    result = self._manual_hold_future.result()
                except CancelledError:
                    logger.info("主界面保持启动任务被取消")
                    self._manual_hold_check.setChecked(False)
                    return
                except Exception as exc:
                    logger.warning("主界面保持启动任务失败 error=%s", exc)
                    self._on_manual_hold_failed("manual", str(exc))
                    return
                logger.info("主界面保持/队形启动任务完成 result=%r", result)
                open_layout = self._layout_startup is self._manual_hold_future
                fresh_press = self._gesture_ready_hold is self._manual_hold_future
                self._manual_hold_future = self._layout_startup = None
                self._gesture_ready_hold = None
                # A real press after the handshake can beat this timer tick.
                # Never carry an earlier, held-down key through startup.
                if open_layout or not fresh_press:
                    self._stop_manual_hold_movement()
                if open_layout:
                    self._edit_current_formation(temporary=True)
                    return
            if self._input_context is not None:
                self._mgr.update_manual_relative_position_input(
                    self._robot_ids, self._lx, self._ly, self._rx, context=self._input_context)
            return

        self._send_direct_joystick()

    def _send_direct_joystick(self):
        if not self._robot_ids:
            if self._precision_future is None:
                self._joystick_timer.stop()
            return
            
        if self._lx == 0.0 and self._ly == 0.0 and self._rx == 0.0 and self._ry == 0.0:
            self._zero_send_count = getattr(self, "_zero_send_count", 0) + 1
            if self._zero_send_count > 3:
                return  # Stop spamming 0.0 to allow choreography/scripts to move the robot
                
        connected = [rid for rid in self._robot_ids
                     if rid != self._precision_robot_id and self._mgr.get_robot(rid) and
                     self._mgr.get_robot(rid).status == STATUS_CONNECTED]
        if connected and self._input_context:
            ids = [rid for rid in connected if rid in self._input_context]
            if ids:
                self._mgr.send_joystick(ids, self._lx, self._ly, self._rx, self._ry,
                                        context=self._input_context)

    def _on_emergency_stop(self):
        """摇杆面板的紧急停止按钮按下 → 立即调后端。

        Go2 部分安全，立即执行；G1 急停是切阻尼，走跑中被打断会直接摔倒，风险和
        Go2 不是一个量级，弹二次确认，用户确认后才对 G1 发。
        """
        self._pending_formation = None
        self._cancel_pending_dance_resume("emergency_stop")
        self._lx = self._ly = self._rx = self._ry = 0.0
        self._zero_send_count = 0
        self._manual_hold_check.setChecked(False)
        self.manual_control_requested.emit()
        self._cancel_precision_move()
        connected = [rid for rid in self._robot_ids
                     if self._mgr.get_robot(rid) and
                     self._mgr.get_robot(rid).status == STATUS_CONNECTED]
        if not connected:
            return

        self._mgr.log_user_action("🚨 紧急停止", f"目标={connected}")
        self._mgr.emergency_stop_go2(connected)
        self.confirm_g1_emergency(connected)

    def confirm_g1_emergency(self, ids):
        # Confirmation runs a nested Qt loop. Never transfer consent to a
        # replacement robot/connection that appeared while the prompt was up.
        targets = {rid: (r, r.conn) for rid in ids if (r := self._mgr.get_robot(rid))
                   and r.is_g1 and r.status == STATUS_CONNECTED and r.conn is not None}
        if targets:
            g1_names = [r.name for r, _ in targets.values()]
            ret = QMessageBox.warning(
                self, tr("⚠️ 确认对 G1 急停？"),
                tr("G1 急停会立即切阻尼、腿部瞬间卸力——如果这时候正在走跑，会直接摔倒。\n"
                   "这个场景没有实测验证过安全性，确定要继续吗？\n\n"
                   "目标：{names}", names="、".join(g1_names)),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if ret == QMessageBox.StandardButton.Yes:
                current = [rid for rid, (r, conn) in targets.items()
                           if self._mgr.get_robot(rid) is r and r.conn is conn
                           and r.status == STATUS_CONNECTED and r.is_g1]
                if current:
                    self._mgr.log_user_action("🚨 G1 急停确认", f"目标={current}")
                    self._mgr.emergency_stop_g1(current)

    # ── 状态 ──

    def _on_any_status_changed(self, robot_id: str, status: str, _msg: str):
        if robot_id not in self._robot_ids:
            return
        self._update_live_preview()
        if not self._mgr.can_hold_manual_relative_position(self._robot_ids):
            self._manual_hold_check.setChecked(False)
        if status != STATUS_CONNECTED:
            self._pending_formation = None
            self._cancel_pending_dance_resume("status_changed")
        self._update_manual_hold_controls()
        if robot_id == self._precision_robot_id and status != STATUS_CONNECTED:
            self._cancel_precision_move()
        self._update_precision_controls()
        robots  = [self._mgr.get_robot(i) for i in self._robot_ids
                   if self._mgr.get_robot(i)]
        any_bad = any(r.status in (STATUS_ERROR, STATUS_DISCONNECTED)
                      for r in robots)
        self._reconnect_btn.setVisible(any_bad)
        if self._mapping_dialog and self._mapping_dialog.isVisible():
            self._mapping_dialog._refresh_targets()

    def _on_reconnect(self):
        for rid in self._robot_ids:
            robot = self._mgr.get_robot(rid)
            if robot and robot.status in (STATUS_ERROR, STATUS_DISCONNECTED):
                self._mgr.log_user_action(f"手动重连 [{robot.name}]")
                self._mgr.reconnect_robot(rid)

    def _on_command_result(self, robot_id: str, ok: bool, msg: str):
        if not ok and robot_id in self._robot_ids:
            robot = self._mgr.get_robot(robot_id)
            name  = robot.name if robot else robot_id
            self._log.append(
                f"[{time.strftime('%H:%M:%S')}] ❌ 指令失败 [{name}]: {msg}")


# ──────────────────────────────────────────────────────────
# MainWindow
# ──────────────────────────────────────────────────────────
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(tr("Unitree 多机器人控制台"))
        self.resize(1200, 760)
        self.setMinimumSize(880, 580)
        self.setStyleSheet(APP_STYLE)

        self._config  = ConfigManager()
        self._manager = RobotManager(parent=self, config=self._config)

        self._build_ui()
        self._mcp = MCPController(self)
        self._mcp.bridge.changed.connect(self._refresh_mcp_status)
        self._install_keyboard_filter()

        # 状态栏刷新
        self._status_timer = QTimer(self)
        self._status_timer.setInterval(2000)
        self._status_timer.timeout.connect(self._refresh_statusbar)
        self._status_timer.start()
        self._message_timer = QTimer(self)
        self._message_timer.setSingleShot(True)
        self._message_timer.timeout.connect(self._sb_cmd_lbl.clear)
        self._refresh_mcp_status()

        self._manager.command_result.connect(self._on_command_result_sb)
        self._manager.robot_status_changed.connect(self._on_status_change_sb)
        self._manager.log_message.connect(self._log_panel.append)

        # 在日志面板显示文件路径
        from backend import _LOG_FILE
        self._log_panel.set_log_path(_LOG_FILE)
        logger.info("主窗口初始化完成，日志文件：%s", _LOG_FILE)

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        outer   = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self._mcp_bar = self._build_mcp_bar()
        outer.addWidget(self._mcp_bar)
        h_splitter = QSplitter(Qt.Orientation.Horizontal)
        self._workspace = h_splitter
        h_splitter.setHandleWidth(3)

        self._list_panel = RobotListPanel(self._manager, self._config)
        h_splitter.addWidget(self._list_panel)

        # 右侧：控制面板 + 日志（竖向）
        right_widget = QWidget()
        right_v      = QVBoxLayout(right_widget)
        right_v.setContentsMargins(0, 0, 0, 0)
        right_v.setSpacing(0)

        self._log_panel     = LogPanel()
        self._control_panel = ControlPanel(self._manager, self._log_panel)

        right_v.addWidget(self._control_panel, 1)
        right_v.addWidget(self._log_panel)

        h_splitter.addWidget(right_widget)
        h_splitter.setSizes([280, 920])
        h_splitter.setCollapsible(0, False)
        h_splitter.setCollapsible(1, False)

        outer.addWidget(h_splitter, 1)
        self._mcp_monitor = self._build_mcp_monitor()
        outer.addWidget(self._mcp_monitor, 1)

        self._list_panel.selectionChanged.connect(
            self._control_panel.on_selection_changed)

        # 状态栏
        sb = self.statusBar()
        self._sb_robots_lbl = QLabel(tr("机器人：{n}", n=0))
        self._sb_conn_lbl   = QLabel(tr("已连接：{n}", n=0))
        self._sb_cmd_lbl    = QLabel("")
        sb.addWidget(self._sb_robots_lbl)
        sb.addWidget(QLabel("  |  "))
        sb.addWidget(self._sb_conn_lbl)
        sb.addPermanentWidget(self._sb_cmd_lbl)
        self._mcp_btn = QPushButton()
        self._mcp_btn.setToolTip(tr("MCP 设置"))
        self._mcp_btn.clicked.connect(self._open_mcp)
        sb.addPermanentWidget(self._mcp_btn)

    def _build_mcp_bar(self):
        bar = QFrame()
        bar.setObjectName("mcpBar")
        bar.setStyleSheet("""
            QFrame#mcpBar { background:#181825; border-bottom:1px solid #45475a; }
            QLabel { background:transparent; color:#a6adc8; }
            QPushButton { padding:8px 22px; border-radius:5px; font-weight:bold;
                          font-size:15px; background:#89b4fa; color:#11111b; }
            QPushButton:hover { background:#b4d4ff; }
            QPushButton#emergency { background:#ed5567; color:#11111b; }
            QPushButton#emergency:hover { background:#ff8796; }
        """)
        row = QHBoxLayout(bar)
        row.setContentsMargins(16, 10, 16, 10)
        row.setSpacing(12)
        details = QVBoxLayout()
        details.setSpacing(2)
        self._mcp_title = QLabel()
        self._mcp_title.setWordWrap(True)
        self._mcp_title.setStyleSheet("font-size:16px; font-weight:bold; color:#cdd6f4;")
        self._mcp_activity = QLabel()
        self._mcp_activity.setTextFormat(Qt.TextFormat.PlainText)
        self._mcp_activity.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        details.addWidget(self._mcp_title)
        details.addWidget(self._mcp_activity)
        row.addLayout(details, 1)
        self._mcp_takeover = QPushButton(tr("接管"))
        self._mcp_takeover.setToolTip(tr("关闭 MCP，停止远程任务并恢复手动操作。保留设备连接。"))
        self._mcp_takeover.clicked.connect(self._take_over_mcp)
        self._mcp_estop = QPushButton(tr("紧急停止"))
        self._mcp_estop.setObjectName("emergency")
        self._mcp_estop.setToolTip(tr("停止全部已连接设备，G1 切阻尼需单独确认。快捷键 Space。"))
        self._mcp_estop.clicked.connect(self._emergency_stop_mcp)
        for button in (self._mcp_takeover, self._mcp_estop):
            button.setMinimumHeight(46)
            row.addWidget(button)
        self._mcp_space = QShortcut(QKeySequence("Space"), self)
        self._mcp_space.setAutoRepeat(False)
        self._mcp_space.activated.connect(self._emergency_stop_mcp)
        return bar

    def _build_mcp_monitor(self):
        """Read-only view. The regular widgets stay alive for the fleet dispatcher."""
        monitor = QWidget()
        layout = QVBoxLayout(monitor)
        layout.setContentsMargins(16, 10, 16, 14)
        layout.setSpacing(10)
        self._mcp_progress = QProgressBar()
        self._mcp_progress.setTextVisible(False)
        self._mcp_progress.setFixedHeight(5)
        self._mcp_progress.setStyleSheet(
            "QProgressBar{background:#313244;border:0;} QProgressBar::chunk{background:#89b4fa;}")
        layout.addWidget(self._mcp_progress)
        self._mcp_progress.hide()
        layout.addWidget(QLabel(tr("设备状态")))
        table = self._mcp_robots = QTableWidget(0, 5)
        table.setHorizontalHeaderLabels([tr("设备"), tr("机型"), tr("连接状态"), tr("电量"), tr("控制状态")])
        table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeMode.Fixed)
        table.setColumnWidth(3, 100)
        table.horizontalHeader().setSectionsClickable(False)
        table.verticalHeader().hide()
        table.verticalHeader().setDefaultSectionSize(38)
        table.setIconSize(QSize(26, 12))
        table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setShowGrid(False)
        table.setAlternatingRowColors(True)
        table.setStyleSheet("""
            QTableWidget { background:#181825; alternate-background-color:#202031;
                           border:1px solid #313244; border-radius:5px; }
            QHeaderView::section { background:#313244; color:#bac2de; border:0; padding:8px; }
        """)
        layout.addWidget(table, 3)
        layout.addWidget(QLabel(tr("日志")))
        log = QTextEdit()
        log.setDocument(self._log_panel._log_edit.document())
        log.setReadOnly(True)
        log.setTextInteractionFlags(Qt.TextInteractionFlag.NoTextInteraction)
        log.setLineWrapMode(QTextEdit.LineWrapMode.WidgetWidth)
        scroll = log.verticalScrollBar()
        scroll.rangeChanged.connect(lambda _, maximum: scroll.setValue(maximum))
        layout.addWidget(log, 2)
        for view in (table, log):
            view.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            view.setContextMenuPolicy(Qt.ContextMenuPolicy.NoContextMenu)
        return monitor

    def _refresh_mcp_robots(self):
        robots = self._list_panel.get_ordered_robot_infos()
        table = self._mcp_robots
        table.setRowCount(len(robots))
        owners = {"idle": tr("空闲"), "formation": tr("保持队形"), "choreography": tr("编排播放"),
                  "stopping": tr("停止中")}
        for index, robot in enumerate(robots):
            owner = self._manager.motion_status(robot.id).owner
            pct = robot.battery if robot.status == STATUS_CONNECTED else None
            battery, color = _battery_display(pct)
            values = (f"#{index + 1}  {robot.name}", "Go2" if robot.is_go2 else "G1",
                      tr(_STATUS_TEXT.get(robot.status, robot.status)),
                      battery,
                      owners.get(owner, owner) if robot.status == STATUS_CONNECTED else "—")
            for col, text in enumerate(values):
                item = table.item(index, col)
                if item is not None and item.text() == text:
                    continue
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                if col == 2:
                    item.setForeground(QColor(_STATUS_COLOR.get(robot.status, "#a6adc8")))
                elif col == 3:
                    item.setIcon(QIcon(_battery_icon(pct, color)))
                    item.setForeground(QColor(color))
                table.setItem(index, col, item)

    def _open_mcp(self):
        if self._mcp.frozen:
            return
        dialog = self.findChild(MCPSettingsDialog)
        if dialog is None:
            dialog = MCPSettingsDialog(self._mcp.bridge, self._mcp.shutdown, self)
            dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()

    def _refresh_mcp_status(self):
        bridge = self._mcp.bridge
        frozen = self._mcp.frozen
        if frozen and self._workspace.isEnabled():
            panel = self._control_panel
            for movement in panel.findChildren(MovementButtonPanel):
                movement.release_all()
            panel._input_context = None
            panel._zero_send_count = 4
        self._workspace.setEnabled(not frozen)
        self._workspace.setVisible(not frozen)
        self._mcp_monitor.setVisible(frozen)
        self._status_timer.setInterval(500 if frozen else 2000)
        self._mcp_btn.setEnabled(not frozen)
        self._mcp_btn.setVisible(not frozen)
        self._mcp_bar.setVisible(frozen)
        self._mcp_space.setEnabled(frozen)
        self._update_keyboard_panel()
        for dialog in self.findChildren(MCPSettingsDialog):
            if frozen:
                dialog.hide()
            dialog.setEnabled(not frozen)
        if frozen:
            self._refresh_statusbar()
            return
        if not bridge.is_listening():
            self._mcp_btn.setText(tr("MCP 设置"))
            self._mcp_btn.setStyleSheet(_LIST_BTN)
            return
        label = tr("MCP · 局域网") if bridge.lan else tr("MCP · 本机")
        if not bridge.token:
            label += tr(" · 无令牌")
        self._mcp_btn.setText(label)
        self._mcp_btn.setStyleSheet(_SAVE_BTN if bridge.token else _DANGER_BTN)

    def _refresh_mcp_activity(self):
        self._mcp_progress.setVisible(self._mcp.player is not None and not self._mcp.emergency)
        if self._mcp.emergency:
            self._mcp_title.setText(tr("已请求紧急停止"))
            self._mcp_activity.setText(tr("MCP 已关闭。请现场确认设备状态后接管。"))
        elif self._mcp.initialized:
            if self._mcp.bridge.allow_unverified_avoidance:
                self._mcp_title.setText(tr("MCP 控制中 · 允许避障关闭或未知时双机移动"))
            else:
                self._mcp_title.setText(tr("MCP 控制中") if self._mcp.bridge.allow_control
                                        else tr("MCP 已连接 · 未授权实机控制"))
            if self._mcp.player:
                dance = self._mcp._dance_status()
                self._mcp_progress.setRange(0, dance["duration_ms"])
                self._mcp_progress.setValue(dance["elapsed_ms"])
                self._mcp_activity.setText(tr("正在播放 {name}  ·  {elapsed:.1f} / {total:.1f} 秒",
                                               name=dance["filename"], elapsed=dance["elapsed_ms"] / 1000,
                                               total=dance["duration_ms"] / 1000))
            else:
                self._mcp_activity.setText(tr("本地操作已锁定。接管将关闭 MCP 并停止远程任务。"))

    def _take_over_mcp(self):
        if not self._mcp.frozen:
            return
        try:
            self._mcp.shutdown()
        except OSError:
            logger.warning("清理 MCP 本机连接文件失败")
        self._mcp.emergency = False
        self._refresh_mcp_status()
        self._manager.log_user_action("本地接管，MCP 已关闭")

    def _emergency_stop_mcp(self):
        if not self._mcp.frozen:
            return
        try:
            self._mcp.emergency_stop()
        except OSError:
            logger.warning("清理 MCP 本机连接文件失败")
        self._refresh_mcp_status()
        self._control_panel.confirm_g1_emergency(list(self._manager.robots))

    def _update_keyboard_panel(self):
        self._kb_filter.set_panel(None if self._mcp.frozen else self._control_panel.get_active_panel())

    def _install_keyboard_filter(self):
        self._kb_filter = KeyboardMoveFilter(parent=self)
        self._control_panel._stack.currentChanged.connect(self._update_keyboard_panel)
        self.installEventFilter(self._kb_filter)

    def _refresh_statusbar(self):
        if self._mcp.frozen:
            self._refresh_mcp_robots()
            self._refresh_mcp_activity()
        robots = self._manager.robots
        total  = len(robots)
        conn   = sum(1 for r in robots.values()
                     if r.status == STATUS_CONNECTED)
        self._sb_robots_lbl.setText(tr("机器人：{n}", n=total))
        self._sb_conn_lbl.setText(tr("已连接：{n}", n=conn))

    def _on_command_result_sb(self, robot_id: str, ok: bool, msg: str):
        robot = self._manager.get_robot(robot_id)
        name  = robot.name if robot else robot_id
        if ok:
            self._sb_cmd_lbl.setText(tr("✓ {name} 指令成功", name=name))
        else:
            self._sb_cmd_lbl.setText(f"✗ {name}: {msg[:50]}")
        self._message_timer.start(3000)

    def _on_status_change_sb(self, robot_id: str, status: str, msg: str):
        robot = self._manager.get_robot(robot_id)
        name  = robot.name if robot else robot_id
        if status == STATUS_ERROR:
            self._sb_cmd_lbl.setText(f"⚠ {name}: {msg[:50]}")
            self._message_timer.start(6000)
        elif status == STATUS_CONNECTED:
            self._sb_cmd_lbl.setText(tr("✓ {name} 已连接", name=name))
            self._message_timer.start(3000)

    def changeEvent(self, event):
        """窗口失焦时释放所有按键，防止机器人在后台继续移动。"""
        super().changeEvent(event)
        if event.type() == event.Type.ActivationChange and not self.isActiveWindow():
            panel = self._control_panel.get_active_panel()
            if panel:
                panel.release_all()

    def closeEvent(self, event):
        logger.info("应用关闭，断开所有连接")
        self._message_timer.stop()
        self._status_timer.stop()
        try:
            self._mcp.shutdown()
        except OSError:
            logger.warning("清理 MCP 本机连接文件失败")
        mapping_dialog = getattr(self._control_panel, "_mapping_dialog", None)
        if mapping_dialog:
            mapping_dialog.close()
        self._control_panel._joystick_timer.stop()
        self._manager.shutdown()
        event.accept()
