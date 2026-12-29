"""MCP preferences and listener lifecycle. All sockets bind to loopback only."""
import http.client
import ipaddress
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtNetwork import QHostAddress, QNetworkAddressEntry, QNetworkInterface
from PyQt6.QtWidgets import QApplication, QLineEdit

from fleet_mcp import ToolError
from mcp_bridge import LocalBridge, _Server, valid_lan
from mcp_settings import MCPSettingsDialog, lan_interfaces

LAN = ipaddress.ip_interface("192.168.12.9/24")


class SettingsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.bridge = LocalBridge(Mock(), directory=self.directory, port=0)
        self.addCleanup(self.bridge.stop)

    def dialog(self):
        with patch("mcp_settings.lan_interfaces", return_value=[("Wi-Fi", LAN)]):
            dialog = MCPSettingsDialog(self.bridge, Mock(side_effect=self.bridge.stop))
        self.addCleanup(dialog.close)
        return dialog

    def ping(self, token=None):
        address = self.bridge.urls[0].split("/")[2]
        connection = http.client.HTTPConnection(address, timeout=3)
        try:
            headers = {"Content-Type": "application/json"}
            if token:
                headers["Authorization"] = f"Bearer {token}"
            connection.request("POST", "/mcp", '{"jsonrpc":"2.0","method":"ping","id":1}', headers)
            response = connection.getresponse()
            response.read()
            return response.status
        finally:
            connection.close()

    def test_enumerate_only_active_private_subnets(self):
        for bad in ("127.0.0.1/8", "0.0.0.0/0", "::1", "10.1.2.3/7", "10.1.2.3/32"):
            self.assertFalse(valid_lan(ipaddress.ip_interface(bad)))

        def card(active):
            mock = Mock()
            flags = QNetworkInterface.InterfaceFlag
            mock.flags.return_value = flags.IsUp | flags.IsRunning if active else flags.IsUp
            mock.humanReadableName.return_value = "adapter"
            entries = []
            for address, prefix in (("192.168.12.9", 24), ("2001:db8::1", 64),
                                    ("203.0.113.42", 24), ("169.254.1.2", 16)):
                entry = QNetworkAddressEntry()
                entry.setIp(QHostAddress(address))
                entry.setPrefixLength(prefix)
                entries.append(entry)
            mock.addressEntries.return_value = entries
            return mock

        with patch.object(QNetworkInterface, "allInterfaces", return_value=[card(True), card(False)]):
            self.assertEqual(list(lan_interfaces()), [("adapter", LAN)])

    def test_update_replaces_token_and_control_is_session_only(self):
        dialog = self.dialog()
        self.assertFalse(self.bridge.is_listening())
        self.assertEqual(dialog._token.echoMode(), QLineEdit.EchoMode.Password)
        self.assertTrue(dialog._auth.isChecked())
        self.assertIsNone(dialog._network.currentData())
        self.assertFalse(dialog._control.isChecked())
        dialog._control.setChecked(True)
        dialog._apply.click()
        self.assertTrue(self.bridge.allow_control)
        old = self.bridge.token
        self.assertEqual(self.ping(old), 200)
        new = "A" * 48
        dialog._token.setText(new)
        dialog._apply.click()
        dialog._stop_callback.assert_called_once_with()
        self.assertEqual(dialog._token.text(), "")
        self.assertEqual(self.ping(old), 401)
        self.assertEqual(self.ping(new), 200)
        self.assertTrue(self.bridge.allow_control)
        dialog._stop.click()
        self.assertFalse(self.bridge.allow_control)
        self.assertFalse((self.directory / "mcp-local.json").exists())
        self.assertEqual((self.directory / "mcp-token").read_text(), new)
        self.assertEqual(json.loads((self.directory / "mcp-settings.json").read_text()),
                         {"lan": None, "require_token": True, "port": 0})
        dialog._apply.click()
        self.assertFalse(self.bridge.allow_control)
        self.assertEqual(self.ping(new), 200)

    def test_lan_and_token_preferences_survive_reopening(self):
        requested = []

        def loopback(interface, port, token, dispatch):
            requested.append(interface)
            return _Server(ipaddress.ip_interface("127.0.0.1/32"), port, token, dispatch)

        dialog = self.dialog()
        dialog._network.setCurrentIndex(1)
        dialog._auth.setChecked(False)
        self.assertFalse(dialog._token.isEnabled())
        with patch("mcp_bridge._Server", side_effect=loopback):
            dialog._apply.click()
        self.assertEqual(requested, [ipaddress.ip_interface("127.0.0.1/32"), LAN])
        self.assertEqual(len(self.bridge.urls), 2)
        self.assertEqual(self.ping(), 200)
        self.assertFalse((self.directory / "mcp-token").exists())
        dialog._stop.click()
        again = self.dialog()
        self.assertEqual(again._network.currentData(), LAN)
        self.assertFalse(again._auth.isChecked())
        self.assertFalse(self.bridge.is_listening())
        again._network.setCurrentIndex(0)
        again._auth.setChecked(True)
        again._apply.click()
        self.assertEqual(self.bridge.saved_options(), (None, True, 0))
        self.assertEqual(self.ping(), 401)

    def test_port_override_persists_and_refreshes_stdio_discovery(self):
        dialog = self.dialog()
        dialog._apply.click()
        port = json.loads((self.directory / "mcp-local.json").read_text())["port"]
        dialog._port.setValue(port)
        dialog._apply.click()
        self.assertEqual(self.ping(self.bridge.token), 200)
        self.assertEqual(self.bridge.urls, [f"http://127.0.0.1:{port}/mcp"])
        dialog._stop.click()
        self.assertEqual(LocalBridge(Mock(), directory=self.directory).saved_options(), (None, True, port))

    def test_invalid_token_does_not_stop_a_running_service(self):
        self.bridge.start()
        dialog = self.dialog()
        with patch("mcp_settings.QMessageBox.warning") as warning:
            for bad in ("short", "a " * 32, "a" * 257):
                dialog._token.setText(bad)
                dialog._apply.click()
                self.assertNotIn(bad, warning.call_args.args[-1])
        dialog._stop_callback.assert_not_called()
        self.assertTrue(self.bridge.is_listening())

    def test_corrupt_preferences_are_not_open_access(self):
        (self.directory / "mcp-settings.json").write_text(
            '{"lan":"0.0.0.0/0","require_token":false}')
        (self.directory / "mcp-token").write_bytes(b"invalid\xff")
        self.assertEqual(self.bridge.saved_options(), (None, True, 0))
        with self.assertRaises(ToolError):
            self.bridge.start()
        self.assertFalse(self.bridge.is_listening())
        self.bridge.start(token="C" * 32)
        self.assertEqual(self.ping(), 401)

    def test_failed_lan_bind_releases_local_listener_and_preserves_settings(self):
        self.bridge.start()
        previous = self.bridge.token
        self.bridge.stop()

        def fail_lan(interface, port, token, dispatch):
            if interface == LAN:
                raise OSError("unavailable")
            return _Server(interface, port, token, dispatch)

        with patch("mcp_bridge._Server", side_effect=fail_lan), self.assertRaises(OSError):
            self.bridge.start(lan=LAN, token="b" * 32, allow_control=True)
        self.assertFalse(self.bridge.is_listening())
        self.assertFalse(self.bridge.allow_control)
        self.assertEqual(self.bridge.urls, [])
        self.assertEqual(self.bridge.saved_options(), (None, True, 0))
        self.bridge.start()
        self.assertEqual(self.ping(previous), 200)
        with self.assertRaises(ToolError):
            LocalBridge(Mock(), directory=self.directory, port=0).start()
