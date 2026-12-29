"""MCP preferences and listener lifecycle. All sockets bind to loopback only."""
import http.client
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtNetwork import QHostAddress, QNetworkInterface
from PyQt6.QtWidgets import QApplication, QCheckBox, QComboBox, QLineEdit, QPushButton

from fleet_mcp import ToolError
from mcp_bridge import LocalBridge, _Server
from mcp_settings import MCPSettingsDialog


def loopback_server(host, port, token, dispatch):
    # Keep the test isolated while simulating a wildcard server_address.
    # The accepted connection still has its real 127.0.0.1 destination.
    server = _Server("127.0.0.1", port, token, dispatch)
    server.server_address = host, server.server_port
    return server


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
        dialog = MCPSettingsDialog(self.bridge, Mock(side_effect=self.bridge.stop))
        self.addCleanup(dialog.close)
        return dialog

    def ping(self, token=None, **extra_headers):
        address = self.bridge.urls[0].split("/")[2]
        connection = http.client.HTTPConnection(address, timeout=3)
        try:
            headers = {"Content-Type": "application/json", **extra_headers}
            if token:
                headers["Authorization"] = f"Bearer {token}"
            connection.request("POST", "/mcp", '{"jsonrpc":"2.0","method":"ping","id":1}', headers)
            response = connection.getresponse()
            response.read()
            return response.status
        finally:
            connection.close()

    def test_wildcard_uses_one_port_and_actual_destination_for_host(self):
        with patch("mcp_bridge._Server", side_effect=loopback_server) as listen:
            self.bridge.start(lan=True)
        self.assertEqual(listen.call_count, 1)
        self.assertEqual(listen.call_args.args[:2], ("0.0.0.0", 0))
        host, port = self.bridge.bind_address
        self.assertEqual(host, "0.0.0.0")
        self.assertGreater(port, 0)
        self.assertEqual(self.ping(), 401)
        self.assertEqual(self.ping(self.bridge.token), 200)
        for wrong in ("0.0.0.0", "192.168.12.9", "example.org"):
            self.assertEqual(self.ping(self.bridge.token, Host=f"{wrong}:{port}"), 403)
        self.assertEqual(self.ping(self.bridge.token, Origin="https://example.org"), 403)
        self.assertTrue(self.bridge._server.verify_request(Mock(), ("10.10.1.2", 5555)))

    def test_no_interface_needed_and_refresh_preserves_current_service(self):
        dialog = self.dialog()
        self.assertIsInstance(dialog._network, QCheckBox)
        self.assertFalse(dialog.findChildren(QComboBox))
        dialog._network.setChecked(True)
        with (patch.object(QNetworkInterface, "allAddresses", return_value=[]) as addresses,
              patch("mcp_bridge._Server", side_effect=loopback_server)):
            dialog._apply.click()
            host, port = self.bridge.bind_address
            self.assertIn(f"0.0.0.0:{port}", dialog._status.text())
            self.assertEqual(self.bridge.urls, [f"http://127.0.0.1:{port}/mcp"])
            addresses.return_value = [QHostAddress(ip) for ip in (
                "127.0.0.1", "0.0.0.0", "::1", "192.168.12.9", "10.4.0.9", "10.4.0.9")]
            dialog._port.setValue(18900)
            dialog._refresh.click()
            self.assertEqual(dialog._port.value(), 18900)
            self.assertEqual(self.bridge.bind_address, (host, port))
            expected = [f"http://{ip}:{port}/mcp" for ip in ("127.0.0.1", "192.168.12.9", "10.4.0.9")]
            self.assertEqual(self.bridge.urls, expected)
            buttons = dialog._addresses.widget().findChildren(QPushButton)
            self.assertEqual(len(buttons), len(expected))
            for button, url in zip(buttons, expected):
                self.assertIn(url, button.text())
                with patch("mcp_settings.QApplication.clipboard") as clipboard, patch("mcp_settings.QToolTip.showText"):
                    button.click()
                    clipboard.return_value.setText.assert_called_once_with(url)
            dialog._stop_callback.assert_not_called()

    def test_old_settings_keep_lan_preference_without_saved_adapter(self):
        path = self.directory / "mcp-settings.json"
        for old, enabled in [(None, False), ("192.168.20.4/24", True)]:
            path.write_text(json.dumps({"lan": old, "require_token": False, "port": 18901}))
            self.assertEqual(self.bridge.saved_options(), (enabled, False, 18901))
            self.assertEqual(self.dialog()._network.isChecked(), enabled)
            self.assertFalse(self.bridge.is_listening())

    def test_update_replaces_token_and_control_is_session_only(self):
        dialog = self.dialog()
        self.assertFalse(self.bridge.is_listening())
        self.assertEqual(dialog._token.echoMode(), QLineEdit.EchoMode.Password)
        self.assertTrue(dialog._auth.isChecked())
        self.assertFalse(dialog._network.isChecked())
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
                         {"lan": False, "require_token": True, "port": 0})
        dialog._apply.click()
        self.assertFalse(self.bridge.allow_control)
        self.assertEqual(self.ping(new), 200)

    def test_lan_and_token_preferences_survive_reopening(self):
        dialog = self.dialog()
        dialog._network.setChecked(True)
        dialog._auth.setChecked(False)
        self.assertFalse(dialog._token.isEnabled())
        with patch("mcp_bridge._Server", side_effect=loopback_server):
            dialog._apply.click()
        self.assertEqual(self.bridge.bind_address[0], "0.0.0.0")
        self.assertEqual(self.ping(), 200)
        self.assertFalse((self.directory / "mcp-token").exists())
        dialog._stop.click()
        again = self.dialog()
        self.assertTrue(again._network.isChecked())
        self.assertFalse(again._auth.isChecked())
        self.assertFalse(self.bridge.is_listening())
        again._network.setChecked(False)
        again._auth.setChecked(True)
        again._apply.click()
        self.assertEqual(self.bridge.bind_address[0], "127.0.0.1")
        self.assertEqual(self.bridge.saved_options(), (False, True, 0))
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
        self.assertEqual(LocalBridge(Mock(), directory=self.directory).saved_options(), (False, True, port))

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
        self.assertEqual(self.bridge.saved_options(), (False, True, 0))
        with self.assertRaises(ToolError):
            self.bridge.start()
        self.assertFalse(self.bridge.is_listening())
        self.bridge.start(token="C" * 32)
        self.assertEqual(self.ping(), 401)

    def test_failed_lan_bind_releases_local_listener_and_preserves_settings(self):
        self.bridge.start()
        previous = self.bridge.token
        self.bridge.stop()

        with patch("mcp_bridge._Server", side_effect=OSError("unavailable")), self.assertRaises(OSError):
            self.bridge.start(lan=True, token="b" * 32, allow_control=True)
        self.assertFalse(self.bridge.is_listening())
        self.assertFalse(self.bridge.allow_control)
        self.assertEqual(self.bridge.urls, [])
        self.assertEqual(self.bridge.saved_options(), (False, True, 0))
        self.bridge.start()
        self.assertEqual(self.ping(previous), 200)
        with self.assertRaises(ToolError):
            LocalBridge(Mock(), directory=self.directory, port=0).start()
