"""Exercise the actual stdio transport without starting the app or a WebRTC client."""
import http.client
import ipaddress
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtWidgets import QApplication

import fleet_mcp
from mcp_bridge import LocalBridge, valid_lan


class TransportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.calls = []
        self.bridge = LocalBridge(self.dispatch, directory=Path(tmp.name), port=0)
        self.addCleanup(self.bridge.stop)
        env = dict(os.environ, UNITREE_MCP_DIR=tmp.name)
        self.client = subprocess.Popen([sys.executable, fleet_mcp.__file__], env=env,
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(self.client.communicate, timeout=3)
        self.reader = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(self.reader.shutdown, wait=False)
        result = self.rpc("initialize", {"protocolVersion": "2025-06-18",
                                         "clientInfo": {"name": "test", "version": "1"},
                                         "capabilities": {}})
        self.assertEqual(result["result"]["protocolVersion"], "2025-06-18")
        self.send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def dispatch(self, name, arguments):
        self.calls.append(name)
        return {"robots": ["左", "右"]}

    def send(self, packet):
        self.client.stdin.write(json.dumps(packet).encode() + b"\n")
        self.client.stdin.flush()

    def rpc(self, method, params=None):
        self.send({"jsonrpc": "2.0", "id": 7, "method": method, "params": params or {}})
        line = self.reader.submit(self.client.stdout.readline)
        until = time.monotonic() + 5
        while not line.done() and time.monotonic() < until:
            self.app.processEvents()
            time.sleep(.003)
        response = json.loads(line.result(timeout=.1))
        self.assertEqual(response["id"], 7)
        return response

    def test_same_client_survives_switch_and_reuses_handler(self):
        tools = self.rpc("tools/list")["result"]["tools"]
        self.assertIn("adjust_formation", {tool["name"] for tool in tools})
        for enabled in (False, True, True, False, True):
            if enabled and not self.bridge.is_listening():
                self.bridge.start()
            if not enabled:
                self.bridge.stop()
            result = self.rpc("tools/call", {"name": "fleet_status"})["result"]
            self.assertEqual(result["isError"], not enabled)
            if enabled:
                self.assertEqual(json.loads(result["content"][0]["text"])["robots"], ["左", "右"])
        self.assertEqual(self.calls, ["fleet_status"] * 3)

    def test_rejects_unknown_functions_and_extra_values(self):
        self.bridge.start()
        for name, args in [("send_sport_cmd", {}), ("fleet_status", {"token": "no"}),
                           ("drive_hold", {"duration_ms": True})]:
            answer = self.rpc("tools/call", {"name": name, "arguments": args})
            self.assertIn("error", answer)
        self.assertEqual(self.calls, [])
        self.assertEqual(self.rpc("ping")["result"], {})

    def post(self, headers=None, method="ping", notification=False):
        address = self.bridge.urls[0].split("/")[2]
        client = http.client.HTTPConnection(address, timeout=3)
        packet = {"jsonrpc": "2.0", "method": method, "params": {"name": "stop"}}
        if not notification:
            packet["id"] = 1
        try:
            client.request("POST", "/mcp", json.dumps(packet),
                           {"Content-Type": "application/json", **(headers or {})})
            response = client.getresponse()
            return response.status, response.read()
        finally:
            client.close()

    def test_http_auth_is_optional_but_browser_and_foreign_host_always_rejected(self):
        self.bridge.start()
        self.assertEqual(self.post()[0], 401)
        self.assertEqual(self.post({"Authorization": "Bearer wrong"})[0], 401)
        auth = {"Authorization": "Bearer " + self.bridge.token}
        self.assertEqual(self.post(auth)[0], 200)
        self.bridge.stop()
        self.bridge.start(require_token=False)
        self.assertEqual(self.post()[0], 200)
        self.assertEqual(self.post({"Origin": "https://example.org"})[0], 403)
        self.assertEqual(self.post({"Host": "attacker.example"})[0], 403)
        self.assertEqual(self.post(method="tools/call", notification=True), (202, b""))
        self.assertFalse(self.calls)
        self.assertFalse(valid_lan(ipaddress.ip_interface("0.0.0.0/0")))
        self.assertTrue(valid_lan(ipaddress.ip_interface("192.168.110.10/24")))

    def test_timeout_cannot_replay_in_gui(self):
        self.bridge.start(require_token=False)
        status, result = self.post(method="tools/call")  # Deliberately stall the Qt thread.
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(result)["result"]["isError"])
        self.app.processEvents()
        self.assertFalse(self.calls)
