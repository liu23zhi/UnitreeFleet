"""Configure the app's MCP listener without importing the robot SDK."""
import ipaddress

from PyQt6.QtNetwork import QNetworkInterface
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QToolTip,
    QVBoxLayout,
)

from fleet_mcp import ToolError
from i18n import tr
from mcp_bridge import valid_lan, valid_token


def lan_interfaces():
    """Offer concrete IPv4 bindings only, with the interface's actual prefix."""
    flag = QNetworkInterface.InterfaceFlag
    for card in QNetworkInterface.allInterfaces():
        flags = card.flags()
        if not flags & flag.IsUp or not flags & flag.IsRunning or flags & flag.IsLoopBack:
            continue
        for entry in card.addressEntries():
            try:
                lan = ipaddress.IPv4Interface((entry.ip().toString(), entry.prefixLength()))
            except ValueError:
                continue
            if valid_lan(lan):
                yield card.humanReadableName(), lan


class MCPSettingsDialog(QDialog):
    def __init__(self, bridge, stop_callback, parent=None):
        super().__init__(parent)
        self._bridge = bridge
        self._stop_callback = stop_callback
        self.setWindowTitle(tr("MCP 设置"))
        self.setMinimumWidth(560)
        self.setStyleSheet("""
            QDialog { background: #1e1e2e; }
            QLabel, QCheckBox { color: #cdd6f4; }
            QPushButton, QLineEdit, QComboBox, QSpinBox { background: #313244; color: #cdd6f4;
                border: 1px solid #45475a; border-radius: 4px; padding: 6px; }
            QPushButton:hover { background: #45475a; }
            QLineEdit:disabled { color: #7f849c; }
            QPushButton#apply { background: #89b4fa; color: #1e1e2e; font-weight: bold; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(12)
        self._status = QLabel()
        self._status.setStyleSheet("color:#89b4fa;font-weight:bold;")
        layout.addWidget(self._status)
        self._addresses = []
        for i in range(2):
            button = QPushButton()
            button.clicked.connect(lambda _, index=i: self._copy(index))
            self._addresses.append(button)
            layout.addWidget(button)

        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self._network = QComboBox()
        self._network.addItem(tr("仅本机"))
        for name, lan in lan_interfaces():
            self._network.addItem(f"{name} · {lan}", lan)
        form.addRow(tr("允许局域网连接"), self._network)
        self._port = QSpinBox()
        self._port.setRange(0, 65535)
        self._port.setSpecialValueText(tr("自动分配"))
        form.addRow(tr("监听端口"), self._port)
        self._auth = QCheckBox(tr("要求访问令牌（Bearer）"))
        self._copy_token = QPushButton(tr("复制当前令牌"))
        self._copy_token.clicked.connect(lambda: self._copy(None))
        form.addRow(self._auth, self._copy_token)
        self._token = QLineEdit()
        self._token.setEchoMode(QLineEdit.EchoMode.Password)
        self._token.setPlaceholderText(tr("留空沿用或自动生成"))
        self._token.setToolTip(tr("请输入 32 至 256 位 Bearer 令牌，或留空。"))
        self.finished.connect(self._token.clear)
        form.addRow(tr("新令牌"), self._token)
        layout.addLayout(form)
        self._control = QCheckBox(tr("允许实机控制和写入设备配置（仅本次）"))
        layout.addWidget(self._control)
        self._warning = QLabel()
        self._warning.setWordWrap(True)
        self._warning.setStyleSheet("color:#f9e2af;")
        layout.addWidget(self._warning)

        actions = QHBoxLayout()
        self._stop = QPushButton(tr("关闭 MCP"))
        self._stop.setStyleSheet("color:#f38ba8;")
        self._stop.clicked.connect(self._disable)
        actions.addWidget(self._stop)
        actions.addStretch()
        close = QPushButton(tr("关闭"))
        close.clicked.connect(self.accept)
        actions.addWidget(close)
        self._apply = QPushButton()
        self._apply.setObjectName("apply")
        self._apply.clicked.connect(self._enable)
        actions.addWidget(self._apply)
        layout.addLayout(actions)
        for button in self.findChildren(QPushButton):
            button.setAutoDefault(False)
        self._auth.toggled.connect(self._update_warning)
        self._network.currentIndexChanged.connect(self._update_warning)
        bridge.changed.connect(self._sync)
        self._sync()

    def _sync(self):
        bridge = self._bridge
        active = bridge.is_listening()
        lan, auth, port = (bridge.lan, bool(bridge.token), bridge.port) if active else bridge.saved_options()
        self._port.setValue(port)
        self._status.setText(tr("MCP 已开启") if active else tr("MCP 已关闭"))
        self._stop.setVisible(active)
        self._apply.setText(tr("应用并重启 MCP") if active else tr("开启 MCP"))
        self._copy_token.setVisible(active and auth)
        self._control.setChecked(bridge.allow_control)
        self._auth.setChecked(auth)
        self._token.clear()
        urls = bridge.urls
        for i, button in enumerate(self._addresses):
            button.setVisible(i < len(urls))
            if i < len(urls):
                label = tr("复制本机地址") if i == 0 else tr("复制局域网地址")
                button.setText(f"{label}   {urls[i]}")
        index = next((i for i in range(self._network.count())
                      if self._network.itemData(i) == lan), 0)
        self._network.setCurrentIndex(index)
        self._update_warning()

    def _update_warning(self):
        self._token.setEnabled(self._auth.isChecked())
        notes = []
        if self._bridge.is_listening():
            notes.append(tr("应用更新或关闭 MCP 会停止 MCP 任务。"))
        if self._network.currentData() is not None:
            notes.append(tr("HTTP 未加密。仅在可信网络中开放给所选网卡的同一子网。"))
        elif self._network.count() == 1:
            notes.append(tr("未发现可用的私网 IPv4 网卡。"))
        if not self._auth.isChecked():
            notes.append(tr("关闭令牌后，所有可连接的客户端都能使用已开放的工具。"))
        self._warning.setText("\n".join(notes))
        self._warning.setVisible(bool(notes))
        self.adjustSize()

    def _copy(self, index):
        button = self._copy_token if index is None else self._addresses[index]
        value = self._bridge.token if index is None else self._bridge.urls[index]
        QApplication.clipboard().setText(value)
        QToolTip.showText(button.mapToGlobal(button.rect().center()), tr("已复制"), button)

    def _disable(self):
        try:
            self._stop_callback()
        except (OSError, ToolError):
            QMessageBox.warning(self, self.windowTitle(), tr("关闭 MCP 时出错，请检查服务状态。"))

    def _enable(self):
        token = self._token.text() if self._auth.isChecked() else ""
        if token and not valid_token(token):
            QMessageBox.warning(self, self.windowTitle(),
                                tr("请输入 32 至 256 位 Bearer 令牌，或留空。"))
            return
        options = dict(lan=self._network.currentData(), port=self._port.value(), require_token=self._auth.isChecked(),
                       token=token, allow_control=self._control.isChecked())
        try:
            if self._bridge.is_listening():
                self._stop_callback()
            self._bridge.start(**options)
        except ToolError as exc:
            QMessageBox.warning(self, self.windowTitle(), tr(str(exc)))
        except (OSError, RuntimeError):
            QMessageBox.warning(self, self.windowTitle(),
                                tr("无法应用 MCP 设置，请检查网卡、端口和配置目录权限。"))
