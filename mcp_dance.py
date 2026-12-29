"""Compile bounded dance programs into the editor's native multi-track format."""
import json
import os
import re
import stat
import tempfile
from pathlib import Path

from backend import G1_ARM_ACTIONS, GO2_ACTIONS, SPORT_CMD
from choreography import (
    CHOREO_AUTO_DIR,
    ChoreoScript,
    ChoreoStep,
    ChoreoTrack,
    _move_label,
    get_fixed_duration_ms,
    renumber_tracks,
)
from fleet_mcp import ToolError, validate
from mcp_dance_schema import (
    DIRECTIONS,
    MAX_DURATION_MS,
    MAX_MOVE_MS,
    MAX_REPEAT,
    MAX_STEPS,
    MAX_TRACKS,
    MAX_WAIT_MS,
    SPEED,
)

_GO2_LABELS = dict(pair for group in GO2_ACTIONS.values() for pair in group)
_GO2_ACTIONS = ("Dance1", "Dance2", "WiggleHips", "MoonWalk", "CrossStep", "OnesidedStep",
                "Hello", "Stretch", "FingerHeart", "Scrape", "Content", "Pose")
_FIXED = {
    "go2": {key: ("sport", SPORT_CMD[key], _GO2_LABELS[SPORT_CMD[key]]) for key in _GO2_ACTIONS},
    "g1": {label: ("arm", code, label) for code, label in G1_ARM_ACTIONS},
}
_MAX_BYTES = 128 * 1024
_INVALID = "仅支持包含白名单动作、等待和限速移动的原生编排文件。"


def _catalog():
    return {
        "fixed": {robot: [{"action": key, "label": label,
                           "duration_ms": get_fixed_duration_ms(kind, code)}
                          for key, (kind, code, label) in actions.items()]
                  for robot, actions in _FIXED.items()},
        "wait": {"action": "wait", "duration_ms": [100, MAX_WAIT_MS]},
        "move": {"actions": list(DIRECTIONS), "duration_ms": [100, MAX_MOVE_MS],
                 "speed": [SPEED["minimum"], SPEED["maximum"]]},
        "timing": "固定动作只指定 action。等待或移动指定 duration_ms 或 beats，移动另填 speed（摇杆比例）。"
                  "beats 为 0.5–64 拍，需在最外层指定 bpm（30–240）。repeat 是整轨播放次数。",
        "limits": {"tracks": MAX_TRACKS, "expanded_steps": MAX_STEPS,
                   "repeat": MAX_REPEAT, "duration_ms": MAX_DURATION_MS},
    }


def _check_name(name):
    # Single portable stem, including on Windows (no ADS, device names or trailing spaces).
    if (not isinstance(name, str) or name != name.strip()
            or not re.fullmatch(r"[\w #()（）-]{1,64}", name)
            or re.fullmatch(r"con|prn|aux|nul|(?:com|lpt)[0-9¹²³]", name, re.I)):
        raise ToolError("编排名限 1–64 个文字、数字、空格、括号、#、_ 或 -，不能含路径或保留名。")


def _compile_step(robot, step, duration):
    action = step["action"]
    if action in _FIXED[robot]:
        if len(step) != 1:
            raise ToolError("固定动作只填 action，不可修改时长或速度。")
        kind, code, label = _FIXED[robot][action]
        return ChoreoStep(kind, code, label, get_fixed_duration_ms(kind, code))
    if action == "wait":
        if "speed" in step:
            raise ToolError("等待不能指定速度。")
        if duration > MAX_WAIT_MS:
            raise ToolError(f"每步等待不超过 {MAX_WAIT_MS} ms。")
        return ChoreoStep("wait", 0, "等待", duration)
    if action not in DIRECTIONS:
        raise ToolError("未支持的动作，请按机型使用 dance_catalog 中的 action。")
    if "speed" not in step or duration > MAX_MOVE_MS:
        raise ToolError(f"移动须指定 speed，且每步不超过 {MAX_MOVE_MS} ms。")
    lx, ly, rx = DIRECTIONS[action]
    label = f"{_move_label(lx, ly, rx)} ({step['speed']:g})"
    return ChoreoStep("move", 0, label, duration,
                      {"lx": lx, "ly": ly, "rx": rx, "speed": step["speed"]})


def _compile(program):
    name = program["name"]
    _check_name(name)
    script = ChoreoScript(name)
    count = 0
    for i, spec in enumerate(program["tracks"], 1):
        track = ChoreoTrack("", spec["robot_type"])
        steps = spec["steps"] * spec.get("repeat", 1)
        count += len(steps)
        if count > MAX_STEPS:
            raise ToolError(f"所有轨道展开后合计最多 {MAX_STEPS} 步。")
        elapsed_beats = 0
        for j, step in enumerate(steps, 1):
            try:
                duration = step.get("duration_ms")
                if "beats" in step:
                    if duration is not None or "bpm" not in program:
                        raise ToolError("使用 beats 时需指定全局 bpm，且不能同时指定 duration_ms。")
                    # Round absolute beat boundaries to prevent accumulated drift.
                    beat_ms = 60_000 / program["bpm"]
                    start = round(elapsed_beats * beat_ms)
                    elapsed_beats += step["beats"]
                    duration = round(elapsed_beats * beat_ms) - start
                if (step["action"] == "wait" or step["action"] in DIRECTIONS) and duration is None:
                    raise ToolError("等待或移动需指定 duration_ms 或 beats。")
                track.steps.append(_compile_step(track.robot_type, step, duration))
            except ToolError as exc:
                raise ToolError(f"轨道 {i} 第 {j} 步：{exc}") from None
        if track.total_duration_ms() > MAX_DURATION_MS:
            raise ToolError(f"轨道 {i} 超过 10 分钟。")
        script.tracks.append(track)
    renumber_tracks(script)
    return script


def _decode_step(robot, step):
    """Reduce a native step to the same restricted vocabulary as online requests."""
    kind, code, duration = step["action_type"], step["api_id"], step["duration_ms"]
    params = step.get("parameters", {})
    if (type(code) is not int or type(duration) is not int or not isinstance(step["label"], str)
            or step.keys() - {"action_type", "api_id", "duration_ms", "label", "parameters"}):
        raise ToolError(_INVALID)
    if kind == "move" and code == 0 and params.keys() == {"lx", "ly", "rx", "speed"}:
        axes = tuple(params[k] for k in ("lx", "ly", "rx"))
        if all(type(v) in (int, float) for v in axes):
            for action, vector in DIRECTIONS.items():
                if axes == vector:
                    return {"action": action, "speed": params["speed"], "duration_ms": duration}
    if params != {}:
        raise ToolError(_INVALID)
    if kind == "wait" and code == 0:
        return {"action": "wait", "duration_ms": duration}
    for action, (expected, api_id, _) in _FIXED[robot].items():
        if kind == expected and code == api_id and duration == get_fixed_duration_ms(kind, code):
            return {"action": action}
    raise ToolError(_INVALID)


def _decode(data):
    # Rebuild instead of dispatching untrusted labels, parameters or optional features.
    if data.keys() - {"name", "relative_position", "tracks"} or not isinstance(data["tracks"], list):
        raise ToolError(_INVALID)
    # The desktop editor fills one zero marker per track even when hold is off.
    # Never silently overwrite a custom layout or enable a formation controller.
    relative = data.get("relative_position", {})
    markers = relative.get("ground_markers", [])
    reference = relative.get("reference_track", 0)
    origin = {"x_m": 0., "y_m": 0., "z_m": 0., "yaw_rad": 0.}
    if (relative.keys() - {"enabled", "ground_markers", "reference_track"}
            or relative.get("enabled", False) is not False
            or type(reference) is not int or not 0 <= reference < len(data["tracks"])
            or markers not in ([], [origin] * len(data["tracks"]))):
        raise ToolError(_INVALID)
    program = {"name": data["name"], "tracks": []}
    for track in data["tracks"]:
        if (track.keys() != {"robot_type", "role_name", "steps"}
                or not isinstance(track["role_name"], str) or not isinstance(track["steps"], list)):
            raise ToolError(_INVALID)
        robot = track["robot_type"]
        program["tracks"].append({"robot_type": robot,
                                  "steps": [_decode_step(robot, step) for step in track["steps"]]})
    if not validate("dance_preview", program):
        raise ToolError(_INVALID)
    return program


class DanceLibrary:
    def __init__(self, directory=CHOREO_AUTO_DIR):
        self.directory = Path(directory)

    def _check_directory(self):
        if self.directory.is_symlink() or getattr(self.directory, "is_junction", lambda: False)():
            raise ToolError("编排目录不能是链接。")

    def _path(self, filename):
        if not isinstance(filename, str) or not filename.endswith(".json"):
            raise ToolError("请指定编排文件名，包含 .json 后缀。")
        _check_name(filename[:-5])
        self._check_directory()
        return self.directory / filename

    def _read(self, filename):
        path = self._path(filename)
        try:
            info = path.lstat()
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
                raise ToolError(_INVALID)
            with path.open("rb") as f:
                if os.name == "posix" and not os.path.samestat(info, os.fstat(f.fileno())):
                    raise ToolError("编排文件已更改，请重新读取。")
                content = f.read(_MAX_BYTES + 1)
            if len(content) > _MAX_BYTES:
                raise ToolError("编排文件过大。")
            data = json.loads(content)
            source = data.pop("mcp_program", None) if isinstance(data, dict) else None
            program = _decode(data)
            script = _compile(program)
            # Native steps are authoritative. Keep editable beats and repeats
            # only if they still compile to this exact timeline after edits.
            if source is not None and validate("dance_preview", source):
                try:
                    if _compile(source).to_dict() == script.to_dict():
                        program = source
                except ToolError:
                    pass
            return script, program
        except (ValueError, KeyError, TypeError, AttributeError, RecursionError):
            raise ToolError(_INVALID) from None
        except OSError:
            raise ToolError("无法读取编排文件。") from None

    def load(self, filename):
        return self._read(filename)[0]

    def _save(self, script, program):
        filename = script.name + ".json"
        path = self._path(filename)
        overwritten = path.exists() or path.is_symlink()
        if overwritten:
            self.load(filename)
        tmp = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.directory, delete=False)
        try:
            with tmp:
                data = script.to_dict()
                if "bpm" in program or any("repeat" in track for track in program["tracks"]):
                    data["mcp_program"] = program
                json.dump(data, tmp, ensure_ascii=False, indent=2, allow_nan=False)
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
        return {"filename": filename, "overwritten": overwritten, "duration_ms": script.total_duration_ms()}

    def dispatch(self, name, args):
        if not validate(name, args):
            raise ToolError("舞蹈工具参数无效。")
        if name == "dance_catalog":
            return _catalog()
        try:
            if name == "dance_list":
                self._check_directory()
                files = []
                for path in self.directory.glob("*.json"):
                    try:
                        _check_name(path.stem)
                    except ToolError:
                        continue
                    if path.suffix == ".json" and not path.is_symlink() and path.is_file():
                        files.append(path.name)
                return {"files": sorted(files)}
            if name == "dance_read":
                script, program = self._read(args["filename"])
                return {"script": script.to_dict(), "program": program, "duration_ms": script.total_duration_ms()}
            if name in ("dance_preview", "dance_save"):
                script = _compile(args)
                if name == "dance_save":
                    return self._save(script, args)
                return {"script": script.to_dict(), "duration_ms": script.total_duration_ms(),
                        "start_ms": [[start for start, _ in t.preview_steps()] for t in script.tracks]}
        except OSError:
            raise ToolError("无法访问编排库，请检查目录和权限。") from None
        raise ToolError("未知舞蹈工具。")
