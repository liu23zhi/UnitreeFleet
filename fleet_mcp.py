"""Unitree Fleet MCP tools and stdio adapter. No Qt, SDK or robot connections here."""
import http.client
import json
import os
from pathlib import Path
import sys


DIRECTORY = Path(os.environ.get("UNITREE_MCP_DIR", Path.home() / ".unitree_multicontrol"))
PORT = 18765
VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")
MAX_BYTES = 65536
OFFLINE = "请先启动 MultiRobotApp.py 并在主窗口开启 MCP。"


class ToolError(Exception):
    """A reason safe to show to clients, without transport errors or credentials."""


def tool(name, description, **fields):
    return {"name": name, "description": description,
            "inputSchema": {"type": "object", "additionalProperties": False,
                            "properties": fields, "required": list(fields)},
            "annotations": {"readOnlyHint": name == "fleet_status",
                            "openWorldHint": True}}


def number(limit):
    return {"type": "number", "minimum": -limit, "maximum": limit}


TEXT = {"type": "string", "minLength": 1, "maxLength": 128}
PAIR = {"reference_id": TEXT, "follower_id": TEXT}
TOOLS = [
    tool("fleet_status", "查看设备 ID、连接、电量、避障、当前选择、保持、实际相对位置和最近任务结果。"),
    tool("connect_preset", "按已保存的 Go2 配置名连接，复用已有设备，随后查询 fleet_status。", name_in_app=TEXT),
    tool("select_pair", "在主界面选中已连接的两台 Go2。不能抢占已有控制任务。", **PAIR),
    tool("refresh_avoidance", "读取选中两台 Go2 的避障开关，不改变设置。", **PAIR),
    tool("calibrate_pair", "静止采集双机新点云，连续两次互验一致才更新校准。通过 fleet_status 查询结果。", **PAIR),
    tool("start_hold", "在已校准的选中双机上启动相对位置保持，等待 fleet_status 显示就绪。", **PAIR),
    tool("adjust_formation", "实机运动：相对基准机微调跟随机目标，前、左为正，米/度。仅限 MCP 保持中，每次最多 20 cm、10°。", **PAIR,
         forward_m=number(10), left_m=number(10), yaw_deg=number(180)),
    tool("drive_hold", "实机运动：保持队形短时平移，前、左为正，合速度最多 0.12 m/s，到时停车。", **PAIR,
         forward_mps=number(.12), left_mps=number(.12),
         duration_ms={"type": "integer", "minimum": 100, "maximum": 800}),
    tool("stop", "立即撤销 MCP 发起的采集、保持、排布与移动。保留连接；返回值不代表已物理停稳。"),
]


def validate(name, args):
    spec = next((item for item in TOOLS if item["name"] == name), None)
    if not spec or not isinstance(args, dict):
        return False
    fields = spec["inputSchema"]["properties"]
    if args.keys() != fields.keys():
        return False
    for key, field in fields.items():
        v = args[key]
        if field["type"] == "string":
            if not isinstance(v, str) or not v.strip() or len(v) > field["maxLength"]:
                return False
        elif (type(v) not in (int, float) or not field["minimum"] <= v <= field["maximum"]
              or (field["type"] == "integer" and type(v) is not int)):
            return False
    return True


def error(rid, code, message):
    return {"jsonrpc": "2.0", "id": rid, "error": {"code": code, "message": message}}


def rpc(packet, dispatch):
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
        result = {"protocolVersion": version if version in VERSIONS else VERSIONS[0],
                  "capabilities": {"tools": {"listChanged": False}},
                  "serverInfo": {"name": "unitree-fleet", "version": "1.0.0"}}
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


def local_call(name, args):
    """Rediscover on each call so the app may restart without restarting Codex."""
    try:
        config = json.loads((DIRECTORY / "mcp-local.json").read_text("utf-8"))
    except (OSError, ValueError):
        raise ToolError(OFFLINE) from None
    conn = http.client.HTTPConnection("127.0.0.1", config["port"], timeout=3)
    headers = {"Content-Type": "application/json", "Accept": "application/json, text/event-stream"}
    if config["token"]:
        headers["Authorization"] = "Bearer " + config["token"]
    body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": name, "arguments": args}}
    try:
        conn.request("POST", "/mcp", json.dumps(body), headers)
        response = conn.getresponse()
        if response.status != 200:
            raise ToolError(OFFLINE)
        reply = json.loads(response.read())["result"]
        text = reply["content"][0]["text"]
        if reply["isError"]:
            raise ToolError(text)
        return json.loads(text)
    except (OSError, http.client.HTTPException, KeyError, ValueError):
        raise ToolError("应用未响应。请检查 MCP 和设备状态，勿盲目重发运动指令。") from None
    finally:
        conn.close()


if __name__ == "__main__":
    for line in sys.stdin.buffer:
        try:
            answer = rpc(json.loads(line), local_call)
        except (ValueError, RecursionError):
            answer = error(None, -32700, "Parse error")
        except Exception:
            answer = error(None, -32603, "Internal error")
        if answer is not None:
            print(json.dumps(answer, ensure_ascii=True), flush=True)
