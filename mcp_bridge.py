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
from PyQt6.QtNetwork import QNetworkInterface

from fleet_mcp import DIRECTORY, MAX_BYTES, PORT, TOOLS, VERSIONS, ToolError, error, rpc

logger = logging.getLogger("unitree.mcp")
_OPERATIONS = {"initialize", "HTTP", *(tool["name"] for tool in TOOLS)}


def _saved_lan(value):
    """Read the original private-interface setting as an opt-in to LAN access."""
    if isinstance(value, bool) or value is None:
        return bool(value)
    if isinstance(value, str):
        network = ipaddress.IPv4Interface(value).network
        if network.prefixlen < 32 and any(network.subnet_of(ipaddress.ip_network(block))
                                          for block in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")):
            return True
    raise ValueError("Invalid MCP LAN preference")


def _client_addresses():
    """Concrete client URLs are for display only. Binding never needs a NIC list."""
    for address in QNetworkInterface.allAddresses():
        try:
            ip = ipaddress.IPv4Address(address.toString())
        except ValueError:
            continue
        if not (ip.is_loopback or ip.is_unspecified or ip.is_multicast or ip.is_reserved):
            yield str(ip)


def valid_token(token):
    return 32 <= len(token) <= 256 and re.fullmatch(r"[A-Za-z0-9._~+/-]+=*", token) is not None


class _Server(ThreadingHTTPServer):
    # Allow immediate reconfiguration despite TIME_WAIT on Unix. Windows
    # SO_REUSEADDR would also permit concurrent listeners on the same port.
    allow_reuse_address = os.name != "nt"
    on_initialize = None
    on_rejection = None

    def __init__(self, host, port, token, dispatch):
        self.token = token
        self.dispatch = dispatch
        self.capacity = threading.BoundedSemaphore(16)
        self._last_rejections = {}
        self._notice_lock = threading.Lock()
        super().__init__((host, port), _Handler)

    def report_rejection(self, name, reason):
        """Only fixed labels can reach Qt. Throttle before queueing a notice."""
        if self.on_rejection is None:
            return
        if not isinstance(name, str) or name not in _OPERATIONS:
            name = "tools/call"
        with self._notice_lock:
            now = time.monotonic()
            previous = self._last_rejections.get((name, reason))
            if previous is not None and now - previous < 5:
                return
            self._last_rejections[name, reason] = now
        self.on_rejection(name, reason)

    def verify_request(self, request, address):
        request.settimeout(3)
        return True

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
        # A wildcard listener accepts connections to many IPs. Validate Host
        # against this connection's destination, never the wildcard itself.
        host, port = self.connection.getsockname()
        authorities = (f"{host}:{port}", host) if port == 80 else (f"{host}:{port}",)
        hosts = self.headers.get_all("Host", [])
        if "Origin" in self.headers or len(hosts) != 1 or hosts[0] not in authorities:
            self.server.report_rejection("HTTP", "403 · 请求来源或目标地址不符合要求")
            return self.reply(403)
        token = self.server.token
        if token and (len(self.headers.get_all("Authorization", [])) != 1
                      or not secrets.compare_digest(self.headers["Authorization"].encode(),
                                                    b"Bearer " + token.encode())):
            self.server.report_rejection("HTTP", "401 · 访问令牌缺失或不正确")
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
        answer = rpc(packet, self.server.dispatch, on_initialize=self.server.on_initialize)
        if answer is None:
            return self.reply(202)
        if answer.get("error", {}).get("code") == -32602:
            name = packet.get("method")
            if name == "tools/call" and isinstance(packet.get("params"), dict):
                name = packet["params"].get("name")
            self.server.report_rejection(name, "未知工具或参数格式错误")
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
    rejected = pyqtSignal(str, str)
    _request = pyqtSignal(object, object, object, object, object)

    def __init__(self, dispatch, *, directory=DIRECTORY, port=PORT, parent=None, on_initialize=None):
        super().__init__(parent)
        self._request.connect(self._deliver)
        self._dispatch = dispatch
        self._on_initialize = on_initialize
        self._directory = directory
        self.port = port
        self._lock = QLockFile(str(directory / "mcp.lock"))
        self._lock.setStaleLockTime(0)
        self._server = None
        self._generation = None
        self.token = ""
        self.lan = False
        self.allow_control = False
        self.allow_unverified_avoidance = False

    def saved_options(self):
        """Only network and authentication preferences survive application exit."""
        try:
            data = json.loads((self._directory / "mcp-settings.json").read_text("utf-8"))
            lan = _saved_lan(data["lan"])
            port = data.get("port", self.port)
            if isinstance(data["require_token"], bool) and type(port) is int and 0 <= port <= 65535:
                return lan, data["require_token"], port
        except (KeyError, OSError, TypeError, ValueError, RecursionError):
            pass
        return False, True, self.port

    def is_listening(self):
        return self._generation is not None

    @property
    def bind_address(self):
        return self._server.server_address if self._server else None

    @property
    def urls(self):
        if not self._server:
            return []
        hosts = ["127.0.0.1"]
        if self.lan:
            hosts.extend(dict.fromkeys(_client_addresses()))
        return [f"http://{host}:{self._server.server_port}/mcp" for host in hosts]

    def _deliver(self, generation, deadline, name, args, future):
        if not future.set_running_or_notify_cancel():
            return
        try:
            if generation is not self._generation or time.monotonic() > deadline:
                raise ToolError("MCP 已关闭或请求已过期")
            result = self._on_initialize() if name is None else self._dispatch(name, args)
            future.set_result(result)
        except ToolError as exc:
            future.set_exception(exc)
        except Exception as exc:
            # A library exception may include credentials or a request payload.
            logger.error("MCP request failed: %s (%s)", name or "initialize", type(exc).__name__)
            future.set_exception(ToolError("操作失败，请查看应用日志。"))

    def start(self, *, lan=False, port=None, require_token=True, token="", allow_control=False,
              allow_unverified_avoidance=False):
        if self.is_listening():
            raise ToolError("MCP 已开启")
        if not isinstance(lan, bool):
            raise ToolError("MCP 局域网设置无效")
        if type(allow_control) is not bool or type(allow_unverified_avoidance) is not bool:
            raise ToolError("MCP 控制权限设置无效")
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
                if future.cancel():
                    server.report_rejection(name or "initialize", "等待超时，请求未执行")
                else:
                    server.report_rejection("HTTP", "响应超时，执行结果待核对，请勿重复发送")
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
            server = _Server("0.0.0.0" if lan else "127.0.0.1", port, self.token, dispatch)
            def report(name, reason):
                if generation is self._generation:
                    self.rejected.emit(name, reason)

            server.on_rejection = report
            if self._on_initialize is not None:
                # Use the same Qt deadline and listener generation as tools.
                # None is reserved for initialize and cannot be a tool name.
                server.on_initialize = lambda _params: dispatch(None, None)
            try:
                threading.Thread(target=server.serve_forever, args=(.05,), daemon=True).start()
            except RuntimeError:
                server.server_close()
                raise
            self._server = server
            if save_token:
                _save(token_path, self.token)
            _save(self._directory / "mcp-settings.json", json.dumps(
                {"lan": lan, "require_token": require_token, "port": port}))
            _save(self._directory / "mcp-local.json", json.dumps(
                {"port": server.server_port, "token": self.token, "listener": secrets.token_hex(12)}))
            self.lan = lan
            self.port = port
            self.allow_control = allow_control
            # Publish live permissions only after successful startup. Neither
            # permission belongs in preferences or local client discovery.
            self.allow_unverified_avoidance = allow_control and allow_unverified_avoidance
            self._generation = generation
            self.changed.emit()
        except Exception:
            self.stop()
            raise

    def stop(self):
        self._generation = None
        self.allow_unverified_avoidance = False
        self.allow_control = False
        self.lan = False
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        self.token = ""
        if self._lock.isLocked():
            try:
                (self._directory / "mcp-local.json").unlink(missing_ok=True)
            finally:
                self._lock.unlock()
                self.changed.emit()
