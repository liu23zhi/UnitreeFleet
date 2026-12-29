"""Exercise the actual stdio transport without starting the app or a WebRTC client."""
import http.client
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QApplication

import fleet_mcp
from mcp_bridge import LocalBridge

INIT = {"protocolVersion": "2025-06-18", "clientInfo": {"name": "test", "version": "1"},
        "capabilities": {}}


class TransportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.calls = []
        self.initializations = []
        self.reject_init = False
        self.bridge = LocalBridge(self.dispatch, directory=Path(tmp.name), port=0,
                                  on_initialize=self.initialize)
        self.addCleanup(self.bridge.stop)
        env = dict(os.environ, UNITREE_MCP_DIR=tmp.name)
        self.client = subprocess.Popen([sys.executable, fleet_mcp.__file__], env=env,
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(self.client.communicate, timeout=3)
        self.reader = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(self.reader.shutdown, wait=False)
        result = self.rpc("initialize", INIT)
        self.assertEqual(result["result"]["protocolVersion"], "2025-06-18")
        self.send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def initialize(self):
        if self.reject_init:
            raise fleet_mcp.ToolError("控制任务正在执行")
        self.initializations.append(threading.get_ident())

    def dispatch(self, name, arguments):
        self.calls.append(name)
        return {"robots": ["左", "右"]}

    def send(self, packet):
        self.client.stdin.write(json.dumps(packet).encode() + b"\n")
        self.client.stdin.flush()

    def rpc(self, method, params=None):
        self.send({"jsonrpc": "2.0", "id": 7, "method": method, "params": params or {}})
        response = json.loads(self.wait_for(self.reader.submit(self.client.stdout.readline)))
        self.assertEqual(response["id"], 7)
        return response

    def wait_for(self, future):
        until = time.monotonic() + 5
        while not future.done() and time.monotonic() < until:
            self.app.processEvents()
            time.sleep(.003)
        return future.result(timeout=.1)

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
        self.assertEqual(self.initializations, [threading.get_ident()] * 2)

    def test_rejects_unknown_functions_and_extra_values(self):
        self.bridge.start()
        for name, args in [("send_sport_cmd", {}), ("fleet_status", {"token": "no"}),
                           ("drive_hold", {"duration_ms": True})]:
            answer = self.rpc("tools/call", {"name": name, "arguments": args})
            self.assertIn("error", answer)
        self.assertEqual(self.calls, [])
        self.assertEqual(self.rpc("ping")["result"], {})

    def post(self, headers=None, method="ping", notification=False, params=None):
        address = self.bridge.urls[0].split("/")[2]
        client = http.client.HTTPConnection(address, timeout=3)
        packet = {"jsonrpc": "2.0", "method": method,
                  "params": {"name": "stop"} if params is None else params}
        if not notification:
            packet["id"] = 1
        try:
            client.request("POST", "/mcp", json.dumps(packet),
                           {"Content-Type": "application/json", **(headers or {})})
            response = client.getresponse()
            return response.status, response.read()
        finally:
            client.close()

    def test_initialize_http_and_stdio_run_on_gui_thread_before_success(self):
        self.bridge.start()
        auth = {"Authorization": "Bearer " + self.bridge.token}
        self.assertEqual(self.post(auth, "tools/list")[0], 200)
        self.assertFalse(self.initializations)
        status, body = self.wait_for(self.reader.submit(self.post, auth, "initialize", params=INIT))
        self.assertEqual(status, 200)
        self.assertIn("result", json.loads(body))
        self.assertEqual(self.initializations, [threading.get_ident()])
        self.assertIn("result", self.rpc("initialize", INIT))
        self.assertEqual(self.initializations, [threading.get_ident()] * 2)
        self.assertFalse(self.calls)

    def test_initialize_filters_auth_notifications_and_invalid_requests(self):
        self.bridge.start()
        auth = {"Authorization": "Bearer " + self.bridge.token}
        self.assertEqual(self.post(method="initialize", params=INIT)[0], 401)
        self.assertEqual(self.post(auth, "initialize", True, INIT), (202, b""))
        self.assertEqual(self.post(auth, "notifications/initialized", True), (202, b""))
        for params in ({}, dict(INIT, capabilities=[]), dict(INIT, clientInfo={}),
                       dict(INIT, protocolVersion=1)):
            _, body = self.post(auth, "initialize", params=params)
            self.assertEqual(json.loads(body)["error"]["code"], -32602)
        _, body = self.post(auth, "initialize", params=dict(INIT, protocolVersion="future"))
        self.assertEqual(json.loads(body)["result"]["protocolVersion"], fleet_mcp.VERSIONS[0])
        self.app.processEvents()
        self.assertFalse(self.initializations)

    def test_rejection_notices_are_bounded_and_never_echo_request_values(self):
        self.bridge.start()
        notices = []
        self.bridge.rejected.connect(lambda name, reason: notices.append((name, reason)))
        for _ in range(3):
            self.assertEqual(self.post({"Authorization": "Bearer private-header"})[0], 401)
            for name in ("drive_hold", "private-tool"):
                self.post({"Authorization": "Bearer " + self.bridge.token}, method="tools/call",
                          params={"name": name, "arguments": {"token": "private-argument"}})
        self.app.processEvents()
        self.assertEqual([name for name, _ in notices], ["HTTP", "drive_hold", "tools/call"])
        self.assertNotIn("private", str(notices))
        self.assertNotIn(self.bridge.token, str(notices))
        self.assertFalse(self.calls)

    def test_gui_refusal_propagates_to_stdio_and_can_retry(self):
        self.bridge.start()
        self.reject_init = True
        self.assertEqual(self.rpc("initialize", INIT)["error"],
                         {"code": -32000, "message": "控制任务正在执行"})
        self.assertFalse(self.initializations)
        self.reject_init = False
        self.assertIn("result", self.rpc("initialize", INIT))
        self.assertEqual(len(self.initializations), 1)

    def test_initialize_queued_before_listener_restart_cannot_lock_new_generation(self):
        self.bridge.start(require_token=False)
        queued = threading.Event()
        self.bridge._request.connect(lambda *_: queued.set(), Qt.ConnectionType.DirectConnection)
        pending = self.reader.submit(self.post, method="initialize", params=INIT)
        self.assertTrue(queued.wait(timeout=1))
        self.bridge.stop()
        self.bridge.start(require_token=False)
        _, body = self.wait_for(pending)
        self.assertEqual(json.loads(body)["error"]["code"], -32000)
        self.assertFalse(self.initializations)

    def test_initialize_timeout_cannot_lock_later(self):
        self.bridge.start(require_token=False)
        _, body = self.post(method="initialize", params=INIT)
        self.assertEqual(json.loads(body)["error"]["code"], -32000)
        self.app.processEvents()
        self.assertFalse(self.initializations)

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
        self.assertEqual(self.bridge.bind_address[0], "127.0.0.1")

    def test_timeout_cannot_replay_in_gui(self):
        self.bridge.start(require_token=False)
        status, result = self.post(method="tools/call")  # Deliberately stall the Qt thread.
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(result)["result"]["isError"])
        self.app.processEvents()
        self.assertFalse(self.calls)
