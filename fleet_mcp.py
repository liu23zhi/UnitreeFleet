"""Unitree Fleet MCP tools and stdio adapter. No Qt, SDK or robot connections here."""
import http.client
import json
import math
import os
import sys
from pathlib import Path

from mcp_dance_schema import DANCE_TOOLS, FILENAME, MAX_TRACKS

DIRECTORY = Path(os.environ.get("UNITREE_MCP_DIR", Path.home() / ".unitree_multicontrol"))
PORT = 18765
SERVER_VERSION = "1.5.0"
VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")
MAX_BYTES = 65536
OFFLINE = "请先启动 MultiRobotApp.py 并在主窗口开启 MCP。"


class ToolError(Exception):
    """A reason safe to show to clients, without transport errors or credentials."""


def tool(name, description, *, optional=(), **fields):
    return {"name": name, "description": description,
            "inputSchema": {"type": "object", "additionalProperties": False,
                            "properties": fields, "required": [k for k in fields if k not in optional]},
            "annotations": {"readOnlyHint": name in ("fleet_status", "dance_status", "list_presets"),
                            "openWorldHint": True}}


def number(limit):
    return {"type": "number", "minimum": -limit, "maximum": limit}


TEXT = {"type": "string", "minLength": 1, "maxLength": 128}
PAIR = {"reference_id": TEXT, "follower_id": TEXT}
ROBOT_IDS = {"type": "array", "items": TEXT, "minItems": 1, "maxItems": 128,
             "uniqueItems": True}
TOOLS = [
    tool("fleet_status", "查看连接、版本、电量、避障、保持与逐机位移。allow_unverified_avoidance 表示本次服务的双机移动授权，实际避障见 robots[].avoidance。last_motion 保留制动和双路足力观测，机器人有 last_manual_stick 时可对照手动输入。机身晃动也会改变里程计。"),
    tool("list_presets", "列出已保存的配置名及设备顺序、名称和类型，不返回连接凭据。"),
    tool("save_preset", "按给定顺序将设备列表中指定的机器人保存为配置，直接覆盖同名配置。不会连接或移动。", name_in_app=TEXT, robot_ids=ROBOT_IDS),
    tool("update_preset", "离线修改已有配置的名称或各位置的设备名，直接覆盖。robot_names 须按 list_presets 的顺序提供全部名称，保留原连接信息。",
         optional=("new_name", "robot_names"), name_in_app=TEXT, new_name=TEXT,
         robot_names={"type": "array", "items": TEXT, "minItems": 1, "maxItems": 128}),
    tool("connect_preset", "按已保存的配置名连接，复用已有设备，随后查询 fleet_status。", name_in_app=TEXT),
    tool("select_pair", "在主界面选中已连接的两台 Go2。不能抢占已有控制任务。", **PAIR),
    tool("refresh_avoidance", "读取选中两台 Go2 的避障开关，不改变设置。", **PAIR),
    tool("calibrate_pair", "静止采集双机新点云，连续两次互验一致才更新。已确认同向横排时传 follower_side 复核跟随机所在侧，左正右负。通过 fleet_status 查询。",
         optional=("follower_side", "capture_ms"), **PAIR,
         follower_side={"type": "string", "enum": ["left", "right"]},
         capture_ms={"type": "integer", "minimum": 4500, "maximum": 12000,
                     "description": "每台每轮静止采集时长，毫秒。不传时最多 9000，新增点充足时提前结束。"}),
    tool("start_hold", "在已校准的选中双机上启动相对位置保持，等待 fleet_status 显示就绪。默认要求两机避障均已确认开启，只有本机 MCP 设置能授予本次服务例外。", **PAIR),
    tool("straighten_pair", "实机运动：保持当前站位，仅把跟随机朝向对齐基准机。仅限已就绪的 MCP 保持，要求转向净空充足且偏航差不超过 10°。", **PAIR),
    tool("adjust_formation", "实机运动：相对基准机微调跟随机目标，前、左为正，米/度。仅限 MCP 保持中，每次最多 20 cm、10°。同向横排下限 40 cm，近距禁止换侧。", **PAIR,
         forward_m=number(10), left_m=number(10), yaw_deg=number(180)),
    tool("drive_hold", "实机运动：保持队形短时平移，前、左为正，合速度最多 0.12 m/s，到时停车。", **PAIR,
         forward_mps=number(.12), left_mps=number(.12),
         duration_ms={"type": "integer", "minimum": 100, "maximum": 800}),
    tool("drive_distance", "实机运动：保持队形直行 4–10 厘米，前正后负。领先机减速，两机共同制动，不自动补走。核对 travel 和 last_motion，里程计通过仍需现场确认落脚。", **PAIR,
         forward_m=number(.10)),
    *DANCE_TOOLS,
    tool("dance_play", "实机运动：按当前完整设备顺序播放已检查的编排。robot_ids 必须与 fleet_status 的 robots 顺序一致。用 dance_status 查询，用 stop 停止。",
         filename=FILENAME, robot_ids={**ROBOT_IDS, "maxItems": MAX_TRACKS}),
    tool("dance_status", "查看 MCP 播放状态、文件名、目标设备和时间线进度。"),
    tool("stop", "立即撤销 MCP 发起的编排、采集、保持、排布与移动。保留连接，返回值不代表已物理停稳。"),
]
_SCHEMAS = {item["name"]: item["inputSchema"] for item in TOOLS}


def _matches(field, value):
    """Check the subset of JSON Schema used by our tools, including nested tracks."""
    kind = field["type"]
    if kind == "object":
        fields = field["properties"]
        return (isinstance(value, dict) and fields.keys() >= value.keys()
                and value.keys() >= set(field["required"])
                and all(_matches(fields[k], v) for k, v in value.items()))
    if kind == "array":
        return (isinstance(value, list)
                and field["minItems"] <= len(value) <= field["maxItems"]
                and all(_matches(field["items"], item) for item in value)
                and (not field.get("uniqueItems") or len(set(value)) == len(value)))
    if kind == "string":
        return (isinstance(value, str) and value.strip() != "" and value.isprintable()
                and field.get("minLength", 0) <= len(value) <= field.get("maxLength", 128)
                and ("enum" not in field or value in field["enum"]))
    if kind not in ("integer", "number") or type(value) not in (int, float):
        return False
    return (field["minimum"] <= value <= field["maximum"]
            and (type(value) is int or (kind == "number" and math.isfinite(value))))


def validate(name, args):
    return isinstance(name, str) and name in _SCHEMAS and _matches(_SCHEMAS[name], args)


def error(rid, code, message):
    return {"jsonrpc": "2.0", "id": rid, "error": {"code": code, "message": message}}


def rpc(packet, dispatch, *, on_initialize=None):
    """Stateless MCP: no server-initiated requests, resources, streams or sessions."""
    if not isinstance(packet, dict) or packet.get("jsonrpc") != "2.0":
        return error(None, -32600, "Invalid request")
    rid = packet.get("id")
    method, params = packet.get("method"), packet.get("params", {})
    if not isinstance(method, str):
        return error(None, -32600, "Invalid request")
    if "id" not in packet:
        return None  # A notification can never invoke a tool.
    if type(rid) not in (str, int):
        return error(None, -32600, "Invalid request id")
    if not isinstance(params, dict):
        return error(rid, -32602, "Invalid params")
    if method == "initialize":
        version = params.get("protocolVersion")
        info = params.get("clientInfo")
        if (not isinstance(version, str) or not version.strip()
                or not isinstance(params.get("capabilities"), dict)
                or not isinstance(info, dict)
                or not all(isinstance(info.get(k), str) and info[k].strip() for k in ("name", "version"))):
            return error(rid, -32602, "Invalid initialize params")
        # Advertising our newest version to an incompatible client does not
        # transfer control. Only a supported handshake can enter remote mode.
        if on_initialize is not None and version in VERSIONS:
            try:
                on_initialize(params)
            except ToolError as exc:
                return error(rid, -32000, str(exc))
        result = {"protocolVersion": version if version in VERSIONS else VERSIONS[0],
                  "capabilities": {"tools": {"listChanged": False}},
                  "serverInfo": {"name": "unitree-fleet", "version": SERVER_VERSION},
                  "instructions": "编舞先用 dance_catalog、dance_preview，再用 dance_save 保存。"
                                  "实机播放前用 dance_read 和 fleet_status 核对动作及设备顺序。"
                                  "实机操作未响应时先查询状态，不要自动重试。"}
    elif method == "ping":
        result = {}
    elif method == "tools/list":
        result = {"tools": TOOLS}
    elif method == "tools/call":
        name, args = params.get("name"), params.get("arguments", {})
        if not validate(name, args):
            return error(rid, -32602, "Unknown tool or invalid arguments")
        try:
            value = dispatch(name, args)
            text = json.dumps(value, ensure_ascii=False, allow_nan=False)
            failed = False
        except ToolError as exc:
            failed, text = True, str(exc)
        result = {"content": [{"type": "text", "text": text}], "isError": failed}
    else:
        return error(rid, -32601, "Method not found")
    return {"jsonrpc": "2.0", "id": rid, "result": result}


_initialized_listener = None


def _local_request(method, params):
    """Rediscover on each call so the app may restart without restarting Codex."""
    global _initialized_listener
    try:
        config = json.loads((DIRECTORY / "mcp-local.json").read_text("utf-8"))
    except FileNotFoundError:
        if method == "initialize":
            return  # stdio can start before the desktop app.
        raise ToolError(OFFLINE) from None
    except (OSError, ValueError):
        raise ToolError(OFFLINE) from None
    # The stdio client may have initialized before the desktop was running.
    # Negotiate each new listener first, even if it reused the previous port.
    try:
        if method == "tools/call" and config.get("listener") != _initialized_listener:
            _post_local(config, "initialize", {
                "protocolVersion": VERSIONS[0], "capabilities": {},
                "clientInfo": {"name": "unitree-fleet-stdio", "version": SERVER_VERSION}})
            _initialized_listener = config.get("listener")
        result = _post_local(config, method, params)
    except ConnectionRefusedError:
        if method == "initialize":
            return  # Stale discovery file after an unclean shutdown.
        raise ToolError(OFFLINE) from None
    except (OSError, http.client.HTTPException, KeyError, ValueError):
        raise ToolError("应用未响应。请检查 MCP 和设备状态，勿盲目重发运动指令。") from None
    if method == "initialize":
        _initialized_listener = config.get("listener")
    return result


def _post_local(config, method, params):
    conn = http.client.HTTPConnection("127.0.0.1", config["port"], timeout=3)
    headers = {"Content-Type": "application/json", "Accept": "application/json, text/event-stream"}
    if config["token"]:
        headers["Authorization"] = "Bearer " + config["token"]
    body = {"jsonrpc": "2.0", "id": 1, "method": method, "params": params}
    try:
        conn.request("POST", "/mcp", json.dumps(body, ensure_ascii=False).encode("utf-8"), headers)
        response = conn.getresponse()
        if response.status != 200:
            raise ToolError(OFFLINE)
        packet = json.loads(response.read())
        if "error" in packet:
            raise ToolError(packet["error"]["message"])
        reply = packet["result"]
        if method == "initialize":
            return
        text = reply["content"][0]["text"]
        if reply["isError"]:
            raise ToolError(text)
        return json.loads(text)
    finally:
        conn.close()


def local_call(name, args):
    return _local_request("tools/call", {"name": name, "arguments": args})


def local_initialize(params):
    _local_request("initialize", params)


if __name__ == "__main__":
    for line in sys.stdin.buffer:
        try:
            answer = rpc(json.loads(line), local_call, on_initialize=local_initialize)
        except (ValueError, RecursionError):
            answer = error(None, -32700, "Parse error")
        except Exception:
            answer = error(None, -32603, "Internal error")
        if answer is not None:
            print(json.dumps(answer, ensure_ascii=True), flush=True)
