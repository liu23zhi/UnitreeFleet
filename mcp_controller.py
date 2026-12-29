"""One GUI-thread owner for MCP permissions, fleet jobs and native playback."""
from functools import partial

from PyQt6.QtWidgets import QApplication

from backend import STATUS_CONNECTED
from choreography import ChoreoPlayerDialog, check_script_compat
from fleet_mcp import ToolError, validate
from mcp_bridge import LocalBridge
from mcp_dance import DanceLibrary
from mcp_dance_schema import DANCE_TOOLS
from mcp_fleet import FleetControl

_AUTHORING = {item["name"] for item in DANCE_TOOLS}


class MCPController:
    def __init__(self, window):
        self.window = window
        self.fleet = FleetControl(window)
        window._control_panel.manual_control_requested.connect(self.fleet.take_over)
        self.library = DanceLibrary()
        self.player = None
        self._dance = {"state": "idle"}
        self.bridge = LocalBridge(self.dispatch, parent=window)

    def shutdown(self):
        try:
            self.stop()
        finally:
            self.bridge.stop()

    def stop(self):
        if self.player is not None:
            self.player.reject()  # native stop path, including lease and move cleanup
        return self.fleet.stop()

    def dispatch(self, name, args):
        if not self.bridge.is_listening() or not validate(name, args):
            raise ToolError("MCP 未开启或工具参数无效")
        if name == "stop":
            return self.stop()
        if name in _AUTHORING:
            return self.library.dispatch(name, args)
        if name == "dance_status":
            return self._dance_status()
        if name == "fleet_status":
            return dict(self.fleet.dispatch(name, args), dance=self._dance_status(),
                        allow_control=self.bridge.allow_control)
        if name == "list_presets":
            return {"presets": [
                {"name_in_app": cfg["name"], "robots": [
                    {"name": r.get("name"), "robot_type": r.get("robot_type")}
                    for r in cfg.get("robots", [])]}
                for cfg in self.window._config.get_saved_configs()]}
        if not self.bridge.allow_control:
            raise ToolError("请在本机 MCP 设置中允许本次实机控制和写入设备配置")
        if name in {"save_preset", "update_preset"}:
            if QApplication.activeModalWidget() is not None:
                raise ToolError("请先关闭本机对话框，避免覆盖正在编辑的配置")
            if name == "update_preset":
                return self._update_preset(**args)
            return self._save_preset(args["name_in_app"].strip(), args["robot_ids"])
        if self.player is not None:
            raise ToolError("MCP 编排播放中，请先停止或等待完成")
        if name == "dance_play":
            return self._play(args["filename"], args["robot_ids"])
        return self.fleet.dispatch(name, args)

    def _save_preset(self, name, ids):
        config = self.window._config
        robots = [self.window._manager.get_robot(rid) for rid in ids]
        if any(not r or not (r.ip or r.sn) for r in robots):
            raise ToolError("设备不存在或缺少连接地址，未保存配置")
        overwritten = any(c["name"] == name for c in config.get_saved_configs())
        if not config.save_config(name, [r.preset_entry() for r in robots]):
            raise ToolError("无法保存设备配置，请检查本机配置目录")
        return {"name_in_app": name, "robot_ids": ids, "overwritten": overwritten}

    def _update_preset(self, name_in_app, new_name=None, robot_names=None):
        if new_name is None and robot_names is None:
            raise ToolError("请提供 new_name 或 robot_names")
        config = self.window._config
        preset = next((p for p in config.get_saved_configs() if p["name"] == name_in_app), None)
        if not preset:
            raise ToolError("找不到此配置，请先调用 list_presets")
        robots = preset["robots"]
        if robot_names is not None:
            if len(robot_names) != len(robots):
                raise ToolError("设备数量不匹配，未修改配置")
            robots = [dict(r, name=label.strip()) for r, label in zip(robots, robot_names)]
        name = (new_name or name_in_app).strip()
        if not config.save_config(name, robots, previous_name=name_in_app):
            raise ToolError("无法更新配置，请检查名称冲突和文件权限")
        return {"name_in_app": name, "overwritten": True, "count": len(robots)}

    def _play(self, filename, ids):
        self.fleet.ensure_idle()
        script = self.library.load(filename)
        robots = self.window._list_panel.get_ordered_robot_infos()
        if ids != [r.id for r in robots]:
            raise ToolError("目标 ID 或设备顺序已变化，请重新核对 fleet_status")
        if any(r.status != STATUS_CONNECTED or r.conn is None for r in robots):
            raise ToolError("播放前请确认所有设备均已连接")
        for addresses in ([r.ip for r in robots if r.ip], [r.sn for r in robots if r.sn],
                          [id(r.conn) for r in robots]):
            if len(set(addresses)) != len(addresses):
                raise ToolError("设备列表中存在重复 IP、SN 或连接，请先核对设备")
        compatible, reason = check_script_compat(script, robots)
        if not compatible:
            raise ToolError(reason)

        player = ChoreoPlayerDialog(script, self.window._manager, robots, parent=self.window)
        player.setWindowTitle("MCP · " + player.windowTitle())
        try:
            if not player.play_once():
                raise ToolError("无法取得编排控制权，请核对设备状态")
        except Exception:
            player.reject()
            player.deleteLater()
            raise
        self.player = player
        self._dance = dict(state="playing", filename=filename, robot_ids=list(ids),
                           duration_ms=script.total_duration_ms())
        player.playback_ended.connect(partial(self._ended, player))
        player.show()
        return self._dance_status()

    def _dance_status(self):
        status = dict(self._dance)
        if self.player is not None:
            status["elapsed_ms"] = min(status["duration_ms"], self.player._elapsed_ms())
        return status

    def _ended(self, player, state):
        if player is not self.player:
            return
        self._dance = dict(self._dance_status(), state=state)
        self.player = None
        player.hide()
        player.deleteLater()
