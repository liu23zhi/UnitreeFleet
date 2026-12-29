"""MCP dance tools shared by the stdio client and the Qt app. No SDK imports."""

MAX_TRACKS = 8
MAX_STEPS = 128
MAX_DURATION_MS = 600_000
MAX_WAIT_MS = 120_000
MAX_MOVE_MS = 2_000
MAX_REPEAT = 8
DIRECTIONS = {
    "forward": (0, 1, 0), "backward": (0, -1, 0),
    "left": (-1, 0, 0), "right": (1, 0, 0),
    "turn_left": (0, 0, -1), "turn_right": (0, 0, 1),
}
SPEED = {"type": "number", "minimum": .1, "maximum": .3,
         "description": "摇杆速度比例，非米/秒"}
FILENAME = {"type": "string", "minLength": 6, "maxLength": 69,
            "description": "choreo_auto 中的文件名，包含 .json，不含目录"}


def _object(properties, *optional):
    return {"type": "object", "additionalProperties": False, "properties": properties,
            "required": [key for key in properties if key not in optional]}


def _integer(low, high):
    return {"type": "integer", "minimum": low, "maximum": high}


def _tool(name, description, schema):
    return {"name": name, "description": description, "inputSchema": schema,
            "annotations": {"readOnlyHint": name != "dance_save", "openWorldHint": False,
                            "destructiveHint": name == "dance_save"}}


STEP = _object({
    "action": {"type": "string", "minLength": 1, "maxLength": 32,
               "description": "见 dance_catalog。固定动作只填 action，wait 和移动须指定 duration_ms 或 beats，移动还须指定 speed"},
    "duration_ms": _integer(100, MAX_WAIT_MS),
    "beats": {"type": "number", "minimum": .5, "maximum": 64},
    "speed": SPEED,
}, "duration_ms", "beats", "speed")
TRACK = _object({
    "robot_type": {"type": "string", "enum": ["go2", "g1"]},
    "steps": {"type": "array", "minItems": 1, "maxItems": MAX_STEPS, "items": STEP},
    "repeat": {**_integer(1, MAX_REPEAT), "description": "整轨播放次数，默认 1"},
}, "repeat")
PROGRAM = _object({
    "name": {"type": "string", "minLength": 1, "maxLength": 64,
             "description": "编排名，也用作文件名，无需 .json 后缀"},
    "bpm": {**_integer(30, 240), "description": "使用 beats 时必填"},
    "tracks": {"type": "array", "minItems": 1, "maxItems": MAX_TRACKS, "items": TRACK,
               "description": "按设备顺序同时开始，轨内顺序执行"},
}, "bpm")
DANCE_TOOLS = [
    _tool("dance_catalog", "列出可编程的 Go2 舞蹈、G1 手臂动作、移动方向、时长及限制。", _object({})),
    _tool("dance_preview", "离线检查多轨舞蹈，展开重复和节拍，返回时间线及原生编排 JSON。不会写文件或运动。", PROGRAM),
    _tool("dance_save", "生成编排库 JSON，直接覆盖同名的兼容编排。不会自动播放。", PROGRAM),
    _tool("dance_list", "列出编排库 JSON 文件名，使用 dance_read 检查兼容性。", _object({})),
    _tool("dance_read", "读取兼容编排的原生 JSON 与可再次预览、保存的 program。", _object({"filename": FILENAME})),
]
