"""Stateless Streamable HTTP endpoint; only the Qt thread can accept a tool."""
import ipaddress
import json
import logging
import os
import re
import secrets
import tempfile
import threading
import time
from concurrent.futures import Future, TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PyQt6.QtCore import QLockFile, QObject, pyqtSignal

from fleet_mcp import DIRECTORY, MAX_BYTES, PORT, VERSIONS, ToolError, error, rpc

logger = logging.getLogger("unitree.mcp")
PRIVATE = tuple(map(ipaddress.ip_network, ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")))


def valid_lan(interface):
    return (isinstance(interface, ipaddress.IPv4Interface)
            and interface.network.prefixlen < 32
            and any(interface.network.subnet_of(block) for block in PRIVATE))


def valid_token(token):
    return 32 <= len(token) <= 256 and re.fullmatch(r"[A-Za-z0-9._~+/-]+=*", token) is not None


class _Server(ThreadingHTTPServer):
    # Allow immediate reconfiguration despite TIME_WAIT on Unix. Windows
    # SO_REUSEADDR would also permit concurrent listeners on the same port.
    allow_reuse_address = os.name != "nt"

    def __init__(self, interface, port, token, dispatch):
        self.network = interface.network
        self.token = token
        self.dispatch = dispatch
        self.capacity = threading.BoundedSemaphore(16)
        super().__init__((str(interface.ip), port), _Handler)
        self.authority = "%s:%d" % self.server_address

    def verify_request(self, request, address):
        request.settimeout(3)
        return ipaddress.ip_address(address[0]) in self.network

    def process_request(self, request, client_address):
        if not self.capacity.acquire(False):
            self.shutdown_request(request)
            return
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.capacity.release()

    def handle_error(self, request, client_address):
        logger.debug("MCP client disconnected")


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # Never log request paths, client headers or tokens.

    def reply(self, code, packet=None):
        payload = json.dumps(packet).encode() if packet is not None else b""
        self.send_response(code)
        if code == 401:
            self.send_header("WWW-Authenticate", 'Bearer realm="Unitree Fleet"')
        if code == 405:
            self.send_header("Allow", "POST")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        if payload:
            self.wfile.write(payload)

    def do_GET(self):
        self.reply(405)

    do_DELETE = do_GET

    def do_POST(self):
        if self.path != "/mcp":
            return self.reply(404)
        # Native MCP clients only. Reject browser origins even without authentication.
        if "Origin" in self.headers or self.headers.get_all("Host") != [self.server.authority]:
            return self.reply(403)
        token = self.server.token
        if token and (len(self.headers.get_all("Authorization", [])) != 1
                      or not secrets.compare_digest(self.headers["Authorization"].encode(),
                                                    b"Bearer " + token.encode())):
            return self.reply(401)
        if self.headers.get("MCP-Protocol-Version", VERSIONS[0]) not in VERSIONS:
            return self.reply(400)
        if self.headers.get_content_type() != "application/json":
            return self.reply(415)
        if "Transfer-Encoding" in self.headers or len(self.headers.get_all("Content-Length", [])) != 1:
            return self.reply(400)
        try:
            size = int(self.headers["Content-Length"])
        except ValueError:
            return self.reply(400)
        if not 0 < size <= MAX_BYTES:
            return self.reply(413)
        try:
            packet = json.loads(self.rfile.read(size))
        except (ValueError, RecursionError):
            return self.reply(400, error(None, -32700, "Parse error"))
        answer = rpc(packet, self.server.dispatch)
        if answer is None:
            return self.reply(202)
        self.reply(200, answer)


def _save(path, content):
    f = tempfile.NamedTemporaryFile(dir=path.parent, delete=False)
    try:
        with f:
            f.write(content.encode("utf-8"))
        os.replace(f.name, path)
    finally:
        if os.path.exists(f.name):
            os.unlink(f.name)


class LocalBridge(QObject):
    changed = pyqtSignal()
    _request = pyqtSignal(object, object, object, object, object)

    def __init__(self, dispatch, *, directory=DIRECTORY, port=PORT, parent=None):
        super().__init__(parent)
        self._request.connect(self._deliver)
        self._dispatch = dispatch
        self._directory = directory
        self.port = port
        self._lock = QLockFile(str(directory / "mcp.lock"))
        self._lock.setStaleLockTime(0)
        self._servers = []
        self._generation = None
        self.token = ""
        self.lan = None
        self.allow_control = False

    def saved_options(self):
        """Only network and authentication preferences survive application exit."""
        try:
            data = json.loads((self._directory / "mcp-settings.json").read_text("utf-8"))
            lan = ipaddress.ip_interface(data["lan"]) if data["lan"] is not None else None
            port = data.get("port", self.port)
            if ((lan is None or valid_lan(lan)) and isinstance(data["require_token"], bool)
                    and type(port) is int and 0 <= port <= 65535):
                return lan, data["require_token"], port
        except (KeyError, OSError, TypeError, ValueError, RecursionError):
            pass
        return None, True, self.port

    def is_listening(self):
        return self._generation is not None

    @property
    def urls(self):
        return ["http://" + server.authority + "/mcp" for server in self._servers]

    def _deliver(self, generation, deadline, name, args, future):
        if not future.set_running_or_notify_cancel():
            return
        try:
            if generation is not self._generation or time.monotonic() > deadline:
                raise ToolError("MCP 已关闭或请求已过期")
            result = self._dispatch(name, args)
            if name != "fleet_status":
                logger.info("MCP %s", name)
            future.set_result(result)
        except ToolError as exc:
            future.set_exception(exc)
        except Exception:
            logger.exception("MCP tool failed: %s", name)
            future.set_exception(ToolError("操作失败，请查看应用日志。"))

    def start(self, *, lan=None, port=None, require_token=True, token="", allow_control=False):
        if self.is_listening():
            raise ToolError("MCP 已开启")
        if lan is not None and not valid_lan(lan):
            raise ToolError("请选择局域网网卡和有效的子网掩码")
        port = self.port if port is None else port
        if type(port) is not int or not 0 <= port <= 65535:
            raise ToolError("MCP 端口无效")
        self._directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        if not self._lock.tryLock(0):
            raise ToolError("另一实例已开启 MCP")
        generation = object()

        def dispatch(name, args):
            future = Future()
            self._request.emit(generation, time.monotonic() + .75, name, args, future)
            try:
                return future.result(timeout=1.5)
            except TimeoutError:
                future.cancel()
                raise ToolError("应用忙，请核对状态。") from None

        try:
            token_path = self._directory / "mcp-token"
            save_token = require_token and (bool(token) or not token_path.exists())
            if require_token:
                if save_token:
                    self.token = token or secrets.token_urlsafe(32)
                else:
                    self.token = token_path.read_text("ascii", errors="replace").strip()
                if not valid_token(self.token):
                    raise ToolError("MCP 令牌无效，请重新生成")
            interfaces = [ipaddress.ip_interface("127.0.0.1/32")]
            if lan is not None:
                interfaces.append(lan)
            for interface in interfaces:
                server = _Server(interface, port, self.token, dispatch)
                try:
                    threading.Thread(target=server.serve_forever, args=(.05,), daemon=True).start()
                except RuntimeError:
                    server.server_close()
                    raise
                self._servers.append(server)
            if save_token:
                _save(token_path, self.token)
            _save(self._directory / "mcp-settings.json", json.dumps(
                {"lan": str(lan) if lan else None, "require_token": require_token, "port": port}))
            _save(self._directory / "mcp-local.json", json.dumps(
                {"port": self._servers[0].server_port, "token": self.token}))
            self.lan = lan
            self.port = port
            self.allow_control = allow_control
            self._generation = generation
            self.changed.emit()
        except Exception:
            self.stop()
            raise

    def stop(self):
        self._generation = None
        self.allow_control = False
        self.lan = None
        for server in self._servers:
            server.shutdown()
            server.server_close()
        self._servers.clear()
        self.token = ""
        if self._lock.isLocked():
            try:
                (self._directory / "mcp-local.json").unlink(missing_ok=True)
            finally:
                self._lock.unlock()
                self.changed.emit()
