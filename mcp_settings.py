"""Configure the app's MCP listener without importing the robot SDK."""
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QToolTip,
    QVBoxLayout,
    QWidget,
)

from fleet_mcp import SERVER_VERSION, ToolError
from i18n import tr
from mcp_bridge import valid_token


class MCPSettingsDialog(QDialog):
    def __init__(self, bridge, stop_callback, parent=None):
        super().__init__(parent)
        self._bridge = bridge
        self._stop_callback = stop_callback
        self.setWindowTitle(f'{tr("MCP 设置")} · {SERVER_VERSION}')
        self.setMinimumWidth(560)
        self.setStyleSheet("""
            QDialog, QScrollArea, QWidget#addressPanel { background: #1e1e2e; }
            QLabel, QCheckBox { color: #cdd6f4; }
            QCheckBox:disabled { color: #9399b2; }
            QPushButton, QLineEdit, QSpinBox { background: #313244; color: #cdd6f4;
                border: 1px solid #45475a; border-radius: 4px; padding: 6px; }
            QPushButton:hover { background: #45475a; }
            QLineEdit:disabled { color: #7f849c; }
            QPushButton#apply { background: #89b4fa; color: #1e1e2e; font-weight: bold; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(12)
        header = QHBoxLayout()
        self._status = QLabel()
        self._status.setStyleSheet("color:#89b4fa;font-weight:bold;")
        header.addWidget(self._status, 1)
        self._refresh = QPushButton(tr("刷新地址"))
        self._refresh.clicked.connect(self._refresh_urls)
        header.addWidget(self._refresh)
        layout.addLayout(header)
        self._avoidance_status = QLabel()
        self._avoidance_status.setWordWrap(True)
        layout.addWidget(self._avoidance_status)
        self._addresses = QScrollArea()
        self._addresses.setFrameShape(QFrame.Shape.NoFrame)
        self._addresses.setWidgetResizable(True)
        layout.addWidget(self._addresses)

        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self._network = QCheckBox(tr("允许局域网连接（监听 0.0.0.0）"))
        form.addRow(self._network)
        self._port = QSpinBox()
        self._port.setRange(0, 65535)
        self._port.setSpecialValueText(tr("自动分配"))
        form.addRow(tr("监听端口"), self._port)
        self._auth = QCheckBox(tr("要求访问令牌（Bearer）"))
        self._copy_token = QPushButton(tr("复制当前令牌"))
        self._copy_token.clicked.connect(lambda: self._copy(self._copy_token, self._bridge.token))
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
        self._allow_unverified_avoidance = QCheckBox()
        self._allow_unverified_avoidance.setToolTip(tr("请先允许实机控制。关闭 MCP 或本地接管后，此授权失效。"))
        layout.addWidget(self._allow_unverified_avoidance)
        hint = QLabel(tr("请先复制地址和令牌。客户端初始化成功后，界面只保留「接管」和「紧急停止」。"))
        hint.setWordWrap(True)
        hint.setStyleSheet("color:#a6adc8;")
        layout.addWidget(hint)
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
        self._network.toggled.connect(self._update_warning)
        self._control.toggled.connect(self._update_permissions)
        self._allow_unverified_avoidance.toggled.connect(self._update_warning)
        bridge.changed.connect(self._sync)
        self._sync()

    def _sync(self):
        bridge = self._bridge
        active = bridge.is_listening()
        lan, auth, port = (bridge.lan, bool(bridge.token), bridge.port) if active else bridge.saved_options()
        self._port.setValue(port)
        if active:
            host, bound_port = bridge.bind_address
            self._status.setText(tr("MCP 已开启") + f"  ·  {host}:{bound_port}")
        else:
            self._status.setText(tr("MCP 已关闭"))
        self._avoidance_status.setVisible(active)
        if bridge.allow_unverified_avoidance:
            self._avoidance_status.setText(tr("当前服务允许在避障关闭或未知时进行双机移动。"))
            self._avoidance_status.setStyleSheet("color:#fab387;font-weight:bold;")
        else:
            self._avoidance_status.setText(tr("当前服务未授权在避障关闭或未知时进行双机移动。"))
            self._avoidance_status.setStyleSheet("color:#a6adc8;")
        self._refresh.setVisible(bridge.lan)
        self._stop.setVisible(active)
        self._apply.setText(tr("应用并重启 MCP") if active else tr("开启 MCP"))
        self._copy_token.setVisible(active and auth)
        self._control.setChecked(bridge.allow_control)
        # This box grants permission for exactly one launch. Display the
        # running listener's state separately so a restart cannot inherit it.
        self._allow_unverified_avoidance.setText(
            tr("避障关闭或未知时仍允许双机移动（仅下次启动）") if active
            else tr("避障关闭或未知时仍允许双机移动（仅本次）"))
        self._allow_unverified_avoidance.setChecked(False)
        self._update_permissions()
        self._auth.setChecked(auth)
        self._token.clear()
        self._network.setChecked(lan)
        self._refresh_urls()
        self._update_warning()

    def _refresh_urls(self):
        # Keep the list compact even on hosts with many VPN/virtual interfaces.
        urls = self._bridge.urls
        panel = QWidget()
        panel.setObjectName("addressPanel")
        rows = QVBoxLayout(panel)
        rows.setContentsMargins(0, 0, 0, 0)
        rows.setSpacing(4)
        for i, url in enumerate(urls):
            label = tr("复制本机地址") if i == 0 else tr("复制局域网地址")
            button = QPushButton(f"{label}   {url}")
            button.setAutoDefault(False)
            button.clicked.connect(lambda _, b=button, value=url: self._copy(b, value))
            rows.addWidget(button)
        self._addresses.setWidget(panel)
        if urls:
            height = rows.itemAt(0).widget().sizeHint().height()
            self._addresses.setFixedHeight((height + rows.spacing()) * min(3, len(urls)) - rows.spacing())
        self._addresses.setVisible(bool(urls))
        self.adjustSize()

    def _update_permissions(self):
        enabled = self._control.isChecked()
        self._allow_unverified_avoidance.setEnabled(enabled)
        if not enabled:
            self._allow_unverified_avoidance.setChecked(False)

    def _update_warning(self):
        self._token.setEnabled(self._auth.isChecked())
        notes = []
        if self._bridge.allow_unverified_avoidance or self._allow_unverified_avoidance.isChecked():
            notes.append(tr("此授权不会更改设备避障开关。请确认路线畅通，全程现场看护并准备紧急停止。"))
        if self._bridge.is_listening():
            notes.append(tr("应用更新或关闭 MCP 会停止 MCP 任务。"))
        if self._network.isChecked():
            notes.append(tr("HTTP 未加密。所有 IPv4 网卡均可接收连接，访问不限于同一子网。"))
        if not self._auth.isChecked():
            notes.append(tr("关闭令牌后，所有可连接的客户端都能使用已开放的工具。"))
        self._warning.setText("\n".join(notes))
        self._warning.setVisible(bool(notes))
        self.adjustSize()

    def _copy(self, button, value):
        QApplication.clipboard().setText(value)
        QToolTip.showText(button.mapToGlobal(button.rect().center()), tr("已复制"), button)

    def _disable(self):
        try:
            self._stop_callback()
        except (OSError, ToolError):
            QMessageBox.warning(self, self.windowTitle(), tr("关闭 MCP 时出错，请检查服务状态。"))

    def _enable(self):
        allow_unverified = self._control.isChecked() and self._allow_unverified_avoidance.isChecked()
        self._allow_unverified_avoidance.setChecked(False)
        token = self._token.text() if self._auth.isChecked() else ""
        if token and not valid_token(token):
            QMessageBox.warning(self, self.windowTitle(),
                                tr("请输入 32 至 256 位 Bearer 令牌，或留空。"))
            return
        options = dict(lan=self._network.isChecked(), port=self._port.value(), require_token=self._auth.isChecked(),
                       token=token, allow_control=self._control.isChecked(),
                       allow_unverified_avoidance=allow_unverified)
        try:
            if self._bridge.is_listening():
                self._stop_callback()
            self._bridge.start(**options)
        except ToolError as exc:
            QMessageBox.warning(self, self.windowTitle(), tr(str(exc)))
        except (OSError, RuntimeError):
            QMessageBox.warning(self, self.windowTitle(),
                                tr("无法应用 MCP 设置，请检查端口和配置目录权限。"))
