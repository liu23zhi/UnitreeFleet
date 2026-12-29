"""Human-readable MCP events shared by the desktop log and the rotating log file."""
import logging
from functools import wraps
from time import monotonic, strftime

from backend import STATUS_CONNECTED
from fleet_mcp import TOOLS

logger = logging.getLogger("unitree.mcp")
_TOOLS = {t["name"] for t in TOOLS}
_POLL_SECONDS = 30
_DANCE_STATES = {"idle": "空闲", "playing": "播放中", "completed": "时间线完成",
                 "stopped": "已停止播放", "interrupted": "播放中断"}
_TASKS = {"calibrate_pair": "双机校准", "start_hold": "相对位置保持", "drive_distance": "双机定距平移",
          "adjust_formation": "队形微调", "straighten_pair": "原地摆正", "drive_hold": "限时平移"}
_HOLD_STATES = {"off": "未开启", "local": "本地控制", "starting": "启动中", "ready": "就绪",
                "reacquiring": "等待位姿恢复", "adjusting": "调整中", "driving": "平移中",
                "blocked": "暂不可用"}


def _best_effort(report):
    """Logging must not turn a submitted motion into a retryable client error."""
    @wraps(report)
    def safe_report(*args, **kwargs):
        try:
            report(*args, **kwargs)
        except Exception as exc:
            logger.error("MCP 日志记录异常 (%s)", type(exc).__name__)
    return safe_report


class MCPActivity:
    def __init__(self, manager, bridge):
        self.manager = manager
        self.bridge = bridge
        self._polls = {}
        self._listening = False

    def _text(self, value, limit=64):
        text = " ".join(str(value).split())
        if self.bridge.token:
            text = text.replace(self.bridge.token, "***")
        return text if len(text) <= limit else text[:limit - 1] + "…"

    @_best_effort
    def write(self, message, *, warning=False):
        line = "[MCP] " + self._text(message, 240)
        logger.log(logging.WARNING if warning else logging.INFO, "%s", line)
        self.manager.log_message.emit(f"[{strftime('%H:%M:%S')}] {line}")

    def listener(self):
        if self._listening == self.bridge.is_listening():
            return
        self._listening = self.bridge.is_listening()
        self._polls.clear()
        if not self._listening:
            self.write("服务已关闭")
            return
        host, port = self.bridge.bind_address
        auth = "需要令牌" if self.bridge.token else "未启用令牌"
        control = "允许实机控制" if self.bridge.allow_control else "未授权实机控制"
        allowed = self.bridge.allow_unverified_avoidance
        avoidance = ("本次允许避障关闭或未知时双机移动，请确认路线畅通，全程现场看护并准备紧急停止"
                     if allowed else "未授权避障关闭或未知时双机移动")
        self.write(f"正在监听 {host}:{port} · {auth} · {control} · {avoidance}", warning=allowed)

    def _device(self, rid):
        robot = self.manager.get_robot(rid)
        return self._text(robot.name, 24) if robot else "未知设备"

    def _devices(self, ids):
        names = "、".join(self._device(rid) for rid in ids[:4])
        return names if len(ids) <= 4 else f"{names}等 {len(ids)} 台"

    def _poll(self, name, summary):
        # Elapsed time, sensor jitter and changing pose ages are not state changes.
        now = monotonic()
        previous = self._polls.get(name)
        if previous and previous[0] == summary and now - previous[1] < _POLL_SECONDS:
            return
        self._polls[name] = (summary, now)
        self.write(f"{name} · {summary}")

    def failed(self, name, reason):
        label = name if isinstance(name, str) and (name in _TOOLS or name in ("initialize", "HTTP")) else "tools/call"
        if name == "calibrate_pair" and len(str(reason)) > 195:
            # Keep the actual rejection reason after the four capture summaries.
            reason = "… " + self._text(reason, 4096)[-195:]
        self.write(f"❌ {label} 失败 · {reason}", warning=True)

    @_best_effort
    def result(self, name, args, result):
        """Summarize known fields only. Never serialize tool arguments or responses."""
        if name == "fleet_status":
            robots = result["robots"]
            connected = sum(r["status"] == STATUS_CONNECTED for r in robots)
            hold = _HOLD_STATES.get(result["hold"], "未知")
            self._poll(name, f"机群状态 · 已连接 {connected}/{len(robots)} 台 · 队形保持{hold}")
            return
        if name == "dance_status":
            state = _DANCE_STATES[result["state"]]
            self._poll(name, f"编排状态 · {state}" + (f" · {result['filename']}" if result.get("filename") else ""))
            return
        if name in _TASKS or name in ("select_pair", "refresh_avoidance"):
            pair = f"基准 {self._device(args['reference_id'])} / 跟随 {self._device(args['follower_id'])}"
            if name == "select_pair":
                detail = f"已选中双机 · {pair}"
            elif name == "refresh_avoidance":
                detail = f"已请求刷新避障 · {pair}"
            else:
                detail = f"{_TASKS[name]}已提交 · {pair}"
                if name == "drive_hold":
                    detail += (f" · 前 {args['forward_mps']:g}、左 {args['left_mps']:g} m/s"
                               f" · {args['duration_ms']} ms")
                elif name == "drive_distance":
                    detail += f" · 前向目标 {args['forward_m'] * 100:g} cm"
                elif name == "adjust_formation":
                    detail += (f" · 目标前 {args['forward_m'] * 100:g}、左 {args['left_m'] * 100:g} cm"
                               f" · 偏航 {args['yaw_deg']:g}°")
                elif name == "calibrate_pair":
                    if args.get("follower_side"):
                        detail += " · 复核左侧" if args["follower_side"] == "left" else " · 复核右侧"
                    if "capture_ms" in args:
                        detail += f" · 每台每轮 {args['capture_ms']} ms"
        elif name == "list_presets":
            detail = f"已查询 {len(result['presets'])} 个配置"
        elif name in ("save_preset", "update_preset", "connect_preset"):
            preset = self._text(args["name_in_app"])
            if name == "connect_preset":
                detail = f"已请求连接「{preset}」 · {self._devices(result['robot_ids'])}"
            elif name == "save_preset":
                action = "已覆盖" if result["overwritten"] else "已保存"
                detail = f"{action}配置「{preset}」 · {self._devices(args['robot_ids'])}"
            else:
                detail = f"已更新配置「{self._text(result['name_in_app'])}」 · {result['count']} 台"
        elif name == "dance_catalog":
            detail = "已查询编排动作目录"
        elif name == "dance_list":
            detail = f"已查询 {len(result['files'])} 个编排文件"
        elif name == "dance_play":
            self._polls.pop("dance_status", None)
            detail = f"▶ 开始播放 {result['filename']} · {self._devices(args['robot_ids'])} · {result['duration_ms']} ms"
        elif name in ("dance_save", "dance_preview", "dance_read"):
            if name == "dance_save":
                action = "已覆盖" if result["overwritten"] else "已保存"
                filename, tracks = result["filename"], args["tracks"]
            else:
                action = "预览通过" if name == "dance_preview" else "已读取"
                filename, tracks = args.get("filename") or args["name"], result["script"]["tracks"]
            detail = f"{action} {filename} · {len(tracks)} 轨 · {result['duration_ms']} ms"
        elif name == "stop":
            detail = "已请求停止远程任务，请现场确认停稳"
        else:
            detail = "已处理"
        self.write(f"{name} · {detail}")

    @_best_effort
    def task(self, name, status, reason, report=None):
        if status == "failed":
            self.failed(name, reason)
        elif status in ("ok", "cancelled", "ended"):
            outcome = {"ok": "完成", "cancelled": "已取消", "ended": "已结束"}[status]
            if name == "drive_hold" and status == "ok":
                outcome = reason or "输入已结束"
            if name in ("adjust_formation", "straighten_pair") and status == "ok":
                outcome = reason or "位姿复核通过"
            if name == "drive_distance" and status == "ok":
                outcome = f"里程计复核通过 · {reason}"
            if name == "start_hold" and status == "ok":
                outcome = "启动完成"
            if name == "calibrate_pair" and report:
                slot = report["slot"]
                outcome += (f" · 前 {slot['forward_m'] * 100:.1f} cm，左 {slot['left_m'] * 100:.1f} cm，"
                            f"偏航 {slot['yaw_deg']:.1f}° · 两轮差 {report['position_delta_m'] * 100:.1f} cm / "
                            f"{report['yaw_delta_deg']:.1f}°")
                if report.get("samples"):
                    outcome += " · 各段离地格 " + "/".join(
                        str(sample.get("raised_cells", "?")) for sample in report["samples"])
            self.write(f"{name} · {_TASKS.get(name, name)}{outcome}")
        if report and "motion_id" in report:
            self._motion_summary(report)

    def _motion_summary(self, report):
        def axes(values):
            if not values or values["forward_m"] is None:
                return "无读数"
            return (f"{values['forward_m']*100:+.2f}/{values['left_m']*100:+.2f} cm"
                    f"/{values['yaw_deg']:+.2f}°")

        def evidence(sample):
            if sample.get("force_evidence") == "cycle_observed":
                return f"循环 {sum(sample['unload_reload_cycles'])} 次"
            return {"unsupported": "无有效承重", "insufficient_coverage": "覆盖不足",
                    "loaded_no_cycle": "有载未见循环"}.get(sample.get("force_evidence"), "无数据")

        for rid, data in report["robots"].items():
            load = f"足力（运动状态 / 底层）{evidence(data['sport'])} / {evidence(data['low_state'])}"
            stable = "反馈稳定" if report["stationary_feedback"] else "停后稳定性未确认"
            self.write(f"#{report['motion_id']} · {self._device(rid)} · 提交 {data['packets']} 包"
                       f" · 前/左/偏航各轴峰值 {axes(data['peak'])}"
                       f" · 撤销时 {axes(data['at_release'])} · 末帧 {axes(data)}"
                       f" · {stable} · {load}")

    @_best_effort
    def step(self, index, rid, label, duration_ms):
        self.write(f"dance_play · 轨道 #{index + 1} · {self._device(rid)} · {label} · {duration_ms} ms")

    @_best_effort
    def playback_ended(self, dance):
        state = dance["state"]
        self.write(f"dance_play · {_DANCE_STATES[state]} · {dance['filename']} · {dance['elapsed_ms']} ms",
                   warning=state == "interrupted")
