"""
backend.py — RobotManager + ConfigManager
所有的 asyncio 连接/指令逻辑都在这里，完全在后台线程运行，
通过 Qt 信号把结果安全地推回 UI 线程。
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import logging
import logging.handlers
import math
import os
import socket
import sys
import tempfile
import threading
import time
import uuid
import wave
from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass, field, replace
from io import BytesIO
from functools import partial
from types import coroutine
from itertools import count
from typing import Dict, Iterable, List, Optional

from PyQt6.QtCore import QObject, pyqtSignal
from PyQt6.QtGui import QImage

# ──────────────────────────────────────────────────────────
# 路径：让 PyInstaller 打包后也能找到库
# ──────────────────────────────────────────────────────────
_LIB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "unitree_webrtc_connect-master")
if _LIB_DIR not in sys.path:
    sys.path.insert(0, _LIB_DIR)

from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod
from unitree_webrtc_connect import constants as sdk_constants
from unitree_webrtc_connect.constants import RTC_TOPIC, SPORT_CMD, VUI_COLOR, AUDIO_API, DATA_CHANNEL_TYPE
from unitree_webrtc_connect.util import get_nested_field

from i18n import tr as _t
from go2_avoidance import AvoidanceSession, AvoidanceState
from go2_joystick_observation import JoystickObservation
from formation_layout import (
    CLOSE_SPEED_MPS, CLOSE_YAW_RATE, COLUMN_ORBIT_SPEED_MPS, DEFAULT_SPACING_M, MIN_CENTER_CLEARANCE_M,
    ColumnTransition,
    FormationSlot, compact_approach, compact_commands, compact_path_ok, layout_clearance_ok, row_side,
    outward_axis, outward_velocity, pace_manual_pair, plan_column_transition, relative_slot,
    segment_distance, slot_pose, ROW_YAW_LIMIT_DEG,
)
from lidar_frames import LidarSourceClock
from log_archive import LOG_DIR
from motion_authority import MotionAuthority, MotionStatus
from precision_motion import (
    PRECISION_MAX_ANGLE_DEG, PRECISION_MAX_DISTANCE_M, PRECISION_MAX_SPEED_MPS,
    PRECISION_MIN_SPEED_MPS, PrecisionMotion, read_pose,
    precision_progress_threshold as _precision_progress_threshold,
)

_PRECISION_TELEMETRY_TIMEOUT = 0.75
_IDLE_HOLD_REACQUIRE_S = 3.0
_LIVE_CLOUD_TIMEOUT = 3.0
_LIDAR_POSE_MAX_AGE_S = 0.5
_GO2_LIDAR_FORWARD_OFFSET_M = 0.28945
# A front-back queue normally trails by roughly 0.10-0.18 m while accelerating
# and turning.  Throttling from 0.10 m made the whole formation pulse between
# slow and full speed during manual driving.  Reserve pacing for real distortion.
_FORMATION_SLOWDOWN_ERROR_M = 0.18
_FORMATION_PAUSE_ERROR_M = 0.45
_FORMATION_CRUISE_SPEED_MPS = 0.60
_FORMATION_MAX_SPEED_MPS = 0.75
_FORMATION_ALIGN_POSITION_TOLERANCE_M = 0.05
_FORMATION_ALIGN_YAW_TOLERANCE_RAD = math.radians(3.0)
_FORMATION_ALIGN_SPEED_MPS = 0.18
_FORMATION_ALIGN_MIN_SPEED_MPS = 0.12
_FORMATION_ALIGN_YAW_RATE_RAD_S = 0.25
_FORMATION_ALIGN_STALL_S = 5.0
_FORMATION_SETTLE_S = .15
_FORMATION_SETTLE_DRIFT_M = .01
_FORMATION_SETTLE_DRIFT_RAD = math.radians(1.)
_FORMATION_LOG_INTERVAL_S = 1.0
# Continuous Go2 locomotion is driven over the same virtual-controller topic
# as the manual joystick.  The one-shot SPORT_CMD.Move stream can keep
# returning locally while the robot stops producing locomotion part-way.
_FORMATION_JOYSTICK_YAW_RATE_RAD_S = 0.45
_FORMATION_JOYSTICK_INTERVAL_S = 0.05
# Ordinary orbit planning retains its original radius. A compact pair uses
# a same-side corridor, checked against both projected body footprints.
_FORMATION_MAX_POSE_SKEW_S = 0.25
_MCP_POSE_MAX_AGE_S = 0.30
_MCP_MAX_SPEED_MPS = 0.12
_MCP_MAX_YAW_RATE = math.radians(8.)
_MCP_MAX_ADJUSTMENT_M = 0.20
_MCP_MAX_ADJUSTMENT_YAW = math.radians(10.)
_MCP_ALIGN_BRAKE_M = .015
_MCP_ALIGN_POSITION_TOLERANCE_M = .02
_MCP_ALIGN_BRAKE_RAD = math.radians(1.)
_MCP_ALIGN_YAW_TOLERANCE_RAD = math.radians(1.5)
_MCP_ALIGN_STALL_S = 1.5
_FORMATION_ORBIT_CLEARANCE_MARGIN_M = 0.04
_FORMATION_ORBIT_STEP_RAD = math.radians(10.0)
_FORMATION_EMERGENCY_CLEARANCE_M = 0.60
_FORMATION_WAYPOINT_TOLERANCE_M = 0.01
_COLUMN_WAYPOINT_TOLERANCE_M = .03
_COLUMN_TRACK_TOLERANCE_M = .07
_LOCAL_CONFIRMATION_S = 30.
_FORMATION_YAW_FIRST_DISTANCE_M = 0.15
_FORMATION_YAW_FIRST_ANGLE_RAD = math.radians(10.0)
# Idle point-cloud refresh for the manual formation hold.  Only small,
# physically plausible corrections are accepted, and only while every robot is
# stationary and the LiDAR stream is free for passive preview.
_AUTO_CORRECTION_IDLE_S = 15.0
_AUTO_CORRECTION_INTERVAL_S = 10.0
_AUTO_CORRECTION_CAPTURE_S = 4.5
_AUTO_CORRECTION_MIN_FRAMES = 10
_AUTO_CORRECTION_MIN_POINTS = 1000
_AUTO_CORRECTION_MAX_SHIFT_M = 0.35
_AUTO_CORRECTION_MAX_YAW_RAD = math.radians(12.0)
_AUTO_CORRECTION_MIN_SHIFT_M = 0.03
_AUTO_CORRECTION_MIN_YAW_RAD = math.radians(1.5)
_AUTO_CORRECTION_MIN_SEPARATION_M = 0.32
_precision_request_ids = count(1)

_SPORT_SUPERSEDED = object()


@coroutine
def _guarded_sport_request(make_request, dispatch):
    """Drive the SDK coroutine only while authorized; never lock across an await.

    publish_request_new sends to its channel in its initial synchronous step
    and then awaits its reply. Guarding just coroutine *creation* races with
    stop/takeover. Forward each coroutine step, including any later send, via
    the authority's synchronous dispatch. Compatible with Python 3.10+.
    """
    iterator = None

    def start():
        nonlocal iterator
        iterator = make_request().__await__()
        return next(iterator)

    resume = start
    try:
        while True:
            suspended = []
            try:
                if not dispatch(lambda: suspended.append(resume())):
                    return _SPORT_SUPERSEDED
            except StopIteration as finished:
                return finished.value
            try:
                value = yield suspended[0]
            except (GeneratorExit, asyncio.CancelledError):
                raise
            except Exception as exc:
                resume = partial(iterator.throw, exc)
            else:
                resume = partial(iterator.send, value)
    finally:
        if iterator is not None:
            iterator.close()


def _sport_ack_code(reply):
    # The response is an SDK service envelope, not proof of physical posture.
    if not isinstance(reply, dict):
        return None
    envelope = reply.get("data", reply)
    if not isinstance(envelope, dict):
        return None
    header = envelope.get("header")
    status = header.get("status") if isinstance(header, dict) else None
    code = status.get("code") if isinstance(status, dict) else None
    return code if type(code) is int else None


# 新版库的结构化异常（旧版没有，导入失败说明库还是旧的）
try:
    from unitree_webrtc_connect import (
        AesKeyRequiredError, AesKeyRejectedError,
        LocalSignalingPortError, RobotBusyError,
        NoSdpAnswerError, DataChannelTimeoutError,
    )
    _NEW_LIB_ERRORS = True
except ImportError:
    # 旧库降级：用占位类避免 isinstance 报错；除 Exception 之外永远不会被命中
    class _Placeholder(Exception):
        pass
    AesKeyRequiredError = AesKeyRejectedError = _Placeholder
    LocalSignalingPortError = RobotBusyError = _Placeholder
    NoSdpAnswerError = DataChannelTimeoutError = _Placeholder
    _NEW_LIB_ERRORS = False

# ──────────────────────────────────────────────────────────
# 日志系统：同时输出到控制台 + 滚动日志文件
# ──────────────────────────────────────────────────────────
LOG_DIR.mkdir(parents=True, exist_ok=True)
_LOG_FILE = str(LOG_DIR / "app.log")

# 根 logger
_root_logger = logging.getLogger()
_root_logger.setLevel(logging.DEBUG)

# ---- 屏蔽第三方库的高频噪音 ----
for _noisy in ("aiortc", "aioice", "asyncio", "urllib3",
               "urllib3.connectionpool", "websockets"):
    logging.getLogger(_noisy).setLevel(logging.WARNING)

# ---- 过滤器：屏蔽高频重复消息（心跳/摇杆/lowstate）----
class _NoiseFilter(logging.Filter):
    _SKIP = (
        "> message sent:",           # 摇杆/心跳每100ms发一次
        "Received message on data channel:",  # lowstate 完整 JSON
        "电量=",                      # 每次 lowstate 都打
        "Receiving audio frame",     # 通话时每 20ms 一条，上游库固定 INFO
        "Heartbeat response received",  # 每 2s 一条
        "Network status message received",
    )
    # 编排播放期间临时开启 verbose，把摇杆/数据通道收发都打出来用于排查
    _VERBOSE = False

    @classmethod
    def set_verbose(cls, on: bool):
        cls._VERBOSE = bool(on)

    def filter(self, record: logging.LogRecord) -> bool:
        # The bundled WebRTC client logs full handshake payloads at DEBUG.
        # Keep those out of app.log, including during verbose playback.
        msg = record.getMessage()
        if msg.startswith(("Received SDP:", "con_notify response:", "con_ing_")):
            return False
        if _NoiseFilter._VERBOSE:
            return True
        return not any(s in msg for s in self._SKIP)


def set_playback_verbose_logging(on: bool):
    """编排播放时临时把摇杆/数据通道收发等高频日志放出来，便于诊断。"""
    _NoiseFilter.set_verbose(on)
    logger.info("[playback verbose] %s", "ON" if on else "OFF")

# ---- 文件 handler（带滚动：单个文件最大 5MB，最多保留 5 个）----
_fh = logging.handlers.RotatingFileHandler(
    _LOG_FILE, maxBytes=5 * 1024 * 1024, backupCount=5,
    encoding="utf-8")
_fh.setLevel(logging.DEBUG)
_fh.setFormatter(logging.Formatter(
    "%(asctime)s  %(levelname)-8s  [%(name)s]  %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S"))
_fh.addFilter(_NoiseFilter())
_root_logger.addHandler(_fh)

# ---- 控制台 handler（WARNING 及以上）----
_ch = logging.StreamHandler(sys.stdout)
_ch.setLevel(logging.WARNING)
_ch.setFormatter(logging.Formatter("%(asctime)s  %(levelname)-8s  %(name)s — %(message)s"))
_root_logger.addHandler(_ch)

logger = logging.getLogger("unitree.backend")
logger.info("=" * 60)
logger.info("Unitree 多机器人控制台 启动  log→%s", _LOG_FILE)
logger.info("=" * 60)


# ──────────────────────────────────────────────────────────
# 常量
# ──────────────────────────────────────────────────────────
ROBOT_TYPE_GO2 = "go2"
ROBOT_TYPE_G1  = "g1"

STATUS_CONNECTING    = "connecting"
STATUS_CONNECTED     = "connected"
STATUS_DISCONNECTED  = "disconnected"
STATUS_RECONNECTING  = "reconnecting"
STATUS_ERROR         = "error"

_AUDIO_REQUEST_TIMEOUT = 10.0
_AUDIO_STATE_TIMEOUT = 10.0
_audio_list_request_ids = count(1)

GO2_SN_PREFIXES = ("B42D",)
G1_SN_PREFIXES  = ("B42F", "G100", "G1")

# G1 手臂动作
G1_ARM_ACTIONS = [
    (27, "握手"),
    (18, "击掌"),
    (19, "拥抱"),
    (26, "高挥手"),
    (17, "鼓掌"),
    (25, "脸旁挥手"),
    (12, "左飞吻"),
    (20, "手心爱心"),
    (21, "右爱心"),
    (15, "双手举起"),
    (24, "X光造型"),
    (23, "右手举起"),
    (22, "拒绝"),
    (99, "收手/取消"),
]

# G1 运动模式
# 2026-07-27 拿真机抓包实测确认（同一个 api_id=7101, parameter={"data": code}）：
# 阻尼(1) 是蹲起(706) 的前置条件——必须先进阻尼才能蹲起；蹲起/蹲下是同一个按钮、
# 同一个 code(706)，机器人自己的状态机根据当前是阻尼还是走跑决定蹲起还是蹲下，
# 蹲起后会自动（不用再发指令）转成走跑(801)。fsm_id 状态含义对照见下面
# G1_FSM_LABELS。
# 锁定站立(4)=Unitree G1 loco 的 StandUp，抓包实测发 {"data":4}：让人形以锁定姿态
# 站直、待命，是阻尼/趴地后重新站起来的必经状态。走路(500)/走路腰控(501) 实测没什么
# 用，已从按钮里去掉；移动直接用点击/摇杆。
G1_MOVE_MODES = [
    (1, "阻尼"),
    (4, "锁定站立"),
    (706, "蹲起/蹲下"),
    (801, "跑步"),
]

# rt/lf/sportmodestate 的 fsm_id 字段翻译成人话，抓包实测对照表见上面注释。
G1_FSM_LABELS = {
    0: "零力矩",
    1: "阻尼",
    4: "锁定站立",
    500: "走路",
    501: "走路(腰控)",
    706: "起蹲切换中…",
    801: "跑步",
}

def g1_fsm_label(fsm_id) -> str:
    if fsm_id is None:
        return "未知"
    return G1_FSM_LABELS.get(fsm_id, f"未知({fsm_id})")

# Go2 动作分组
GO2_ACTIONS: Dict[str, List[tuple]] = {
    "基本姿态": [
        (SPORT_CMD["RecoveryStand"], "归正"),
        (SPORT_CMD["StandUp"],       "正常站立"),
        (SPORT_CMD["StandDown"],     "趴下"),
        (SPORT_CMD["Sit"],           "坐下"),
        (SPORT_CMD["BalanceStand"],  "平衡站"),
        (SPORT_CMD["StopMove"],      "停止移动"),
        (SPORT_CMD["Damp"],          "阻尼模式"),
    ],
    "舞蹈动作": [
        (SPORT_CMD["Dance1"],        "舞蹈1"),
        (SPORT_CMD["Dance2"],        "舞蹈2"),
        (SPORT_CMD["WiggleHips"],    "扭臀"),
        (SPORT_CMD["MoonWalk"],      "太空步"),
        (SPORT_CMD["CrossStep"],     "交叉步"),
        (SPORT_CMD["OnesidedStep"],  "单侧步"),
        (SPORT_CMD["Bound"],         "跳跃奔跑"),
    ],
    "高难特技": [
        (SPORT_CMD["FrontFlip"],    "前空翻"),
        (SPORT_CMD["BackFlip"],     "后空翻"),
        (SPORT_CMD["LeftFlip"],     "左空翻"),
        (SPORT_CMD["RightFlip"],    "右空翻"),
        (SPORT_CMD["FrontJump"],    "向前跳"),
        (SPORT_CMD["FrontPounce"],  "前扑"),
        (SPORT_CMD["Handstand"],    "倒立"),
    ],
    "互动动作": [
        (SPORT_CMD["Hello"],        "打招呼"),
        (SPORT_CMD["Stretch"],      "伸展"),
        (SPORT_CMD["FingerHeart"],  "比心"),
        (SPORT_CMD["Wallow"],       "打滚"),
        (SPORT_CMD["Scrape"],       "挠头"),
        (SPORT_CMD["Content"],      "满足"),
        (SPORT_CMD["Pose"],         "造型"),
        (SPORT_CMD["RiseSit"],      "坐立"),
    ],
}

VUI_COLORS = [
    (VUI_COLOR.WHITE,  "白"),
    (VUI_COLOR.RED,    "红"),
    (VUI_COLOR.YELLOW, "黄"),
    (VUI_COLOR.BLUE,   "蓝"),
    (VUI_COLOR.GREEN,  "绿"),
    (VUI_COLOR.CYAN,   "青"),
    (VUI_COLOR.PURPLE, "紫"),
]


# ──────────────────────────────────────────────────────────
# ConfigManager — 保存 / 读取用户配置
# ──────────────────────────────────────────────────────────
class ConfigManager:
    """
    持久化配置到 ~/.unitree_multicontrol/config.json。
    包含两类数据：
      saved_entries  — 自动扫描用的 SN 列表（原有）
      saved_robots   — 用户手动/扫描添加的完整机器人配置，供快速重连
    """

    DEFAULT_PATH = os.path.join(os.path.expanduser("~"),
                                ".unitree_multicontrol", "config.json")

    def __init__(self, path: Optional[str] = None):
        self._path = path or self.DEFAULT_PATH
        os.makedirs(os.path.dirname(os.path.abspath(self._path)), exist_ok=True)
        self._save_lock = threading.RLock()
        self._data: dict = self._load()
        logger.info("ConfigManager 初始化，配置文件：%s", self._path)

    def _load(self) -> dict:
        if os.path.exists(self._path):
            try:
                with open(self._path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                    logger.info("加载配置成功，saved_robots=%d",
                                len(data.get("saved_robots", [])))
                    return data
            except Exception as e:
                logger.warning("配置文件损坏，重置：%s", e)
        return {"saved_entries": [], "saved_robots": []}

    def _save(self) -> bool:
        # The connection worker can also save a robot while the UI edits presets.
        with self._save_lock:
            tmp = None
            try:
                with tempfile.NamedTemporaryFile(
                        mode="w", encoding="utf-8", delete=False,
                        dir=os.path.dirname(os.path.abspath(self._path))) as f:
                    tmp = f.name
                    json.dump(self._data, f, ensure_ascii=False, indent=2)
                os.replace(tmp, self._path)
                return True
            except (OSError, TypeError, ValueError) as exc:
                logger.error("保存配置失败: %s", exc)
                if tmp:
                    try:
                        os.unlink(tmp)
                    except OSError:
                        pass
                return False

    # ---- SN 扫描列表（供 AutoAddDialog）----
    def get_saved_entries(self) -> List[dict]:
        return list(self._data.get("saved_entries", []))

    def save_entry(self, sn: str, name: str = "", token: str = "",
                   robot_type: str = ROBOT_TYPE_GO2):
        entries = self._data.setdefault("saved_entries", [])
        for e in entries:
            if e.get("sn") == sn:
                e.update(name=name, token=token, robot_type=robot_type)
                self._save()
                return
        entries.append(dict(sn=sn, name=name, token=token, robot_type=robot_type))
        self._save()

    def replace_saved_entries(self, sns: List[str]):
        """用文本框当前内容完整替换 saved_entries，多余的会被删除。"""
        def _detect(sn: str) -> str:
            if any(sn.upper().startswith(p) for p in G1_SN_PREFIXES):
                return ROBOT_TYPE_G1
            return ROBOT_TYPE_GO2

        new_entries = []
        for sn in sns:
            # 保留旧条目中已有的额外字段（name/token），仅补全缺失
            old = next((e for e in self._data.get("saved_entries", [])
                        if e.get("sn") == sn), {})
            new_entries.append(dict(
                sn=sn,
                robot_type=old.get("robot_type", _detect(sn)),
                name=old.get("name", ""),
                token=old.get("token", ""),
            ))
        self._data["saved_entries"] = new_entries
        logger.info("覆盖保存 SN 列表：%s", sns)
        self._save()

    def remove_saved_entry_by_sn(self, sn: str):
        entries = self._data.get("saved_entries", [])
        before = len(entries)
        self._data["saved_entries"] = [e for e in entries if e.get("sn") != sn]
        if len(self._data["saved_entries"]) < before:
            logger.info("删除已保存 SN 条目：%s", sn)
            self._save()

    # ---- 完整机器人配置（供快速重连）----
    def get_saved_robots(self) -> List[dict]:
        """
        返回已保存的完整机器人配置列表。
        每项格式：{cfg_id, name, robot_type, ip, sn, token, aes_128_key}
        老配置缺 aes_128_key 字段默认空串（即按老固件处理）。
        """
        return list(self._data.get("saved_robots", []))

    def save_robot(self, name: str, robot_type: str,
                   ip: Optional[str], sn: Optional[str], token: str = "",
                   aes_128_key: str = "") -> str:
        """
        保存一条机器人配置，若 ip+name 或 sn 已存在则更新。
        返回 cfg_id（内部唯一 ID，与 RobotManager 的 robot_id 无关）。

        注意：aes_128_key 传空串时**不会覆盖**已保存的旧值，避免扫描添加等
        路径误删用户之前手动获取的密钥。要清空请用 update_saved_robot_aes_key。
        """
        robots = self._data.setdefault("saved_robots", [])
        # 同 SN 视为同一台
        for r in robots:
            if sn and r.get("sn") == sn:
                update = dict(name=name, robot_type=robot_type,
                              ip=ip, token=token)
                if aes_128_key:
                    update["aes_128_key"] = aes_128_key
                r.update(update)
                self._save()
                logger.info("更新已保存机器人：%s (SN=%s)", name, sn)
                return r["cfg_id"]
            if not sn and ip and r.get("ip") == ip and r.get("name") == name:
                update = dict(robot_type=robot_type, token=token)
                if aes_128_key:
                    update["aes_128_key"] = aes_128_key
                r.update(update)
                self._save()
                logger.info("更新已保存机器人：%s (IP=%s)", name, ip)
                return r["cfg_id"]

        cfg_id = uuid.uuid4().hex[:8]
        robots.append(dict(cfg_id=cfg_id, name=name, robot_type=robot_type,
                           ip=ip, sn=sn, token=token,
                           aes_128_key=aes_128_key))
        self._save()
        logger.info("新保存机器人：%s (cfg_id=%s, IP=%s, SN=%s)",
                    name, cfg_id, ip, sn)
        return cfg_id

    def update_saved_robot_aes_key(self, cfg_id: str, aes_128_key: str):
        """单独更新某台机器人的 AES-128 密钥（用于「编辑 AES 密钥」入口）。"""
        robots = self._data.get("saved_robots", [])
        for r in robots:
            if r.get("cfg_id") == cfg_id:
                r["aes_128_key"] = aes_128_key
                self._save()
                logger.info("更新机器人 AES 密钥 cfg_id=%s", cfg_id)
                return True
        return False

    # ── 宇树云端登录记忆（只存邮箱，密码绝不持久化）──
    def get_unitree_email(self) -> str:
        return self._data.get("unitree_email", "")

    def set_unitree_email(self, email: str):
        self._data["unitree_email"] = email
        self._save()

    # ── UI 语言（zh / en）──
    def get_language(self) -> str:
        return self._data.get("language", "zh")

    def set_language(self, lang: str):
        if lang not in ("zh", "en"):
            lang = "zh"
        self._data["language"] = lang
        self._save()

    # ── 命名配置：一次性保存当前列表的所有机器人（含 IP / AES 密钥），
    # 之后用「配置连接」一键把整个配置加回来。结构：
    #     saved_configs: [
    #         {"name": "客厅3只", "created_at": 1716...,
    #          "robots": [{name, robot_type, ip, sn, token, aes_128_key}, ...]},
    #         ...
    #     ]
    def get_saved_configs(self) -> List[dict]:
        return list(self._data.get("saved_configs", []))

    def save_config(self, name: str, robots: List[dict], *, previous_name=None) -> bool:
        """同名直接覆盖。编辑时可改名，保留原位置，不合并两个不同配置。"""
        name = name.strip()
        if not name or not robots:
            return False
        with self._save_lock:
            old = self._data.get("saved_configs", [])
            configs = list(old)
            names = [c.get("name") for c in configs]
            target = previous_name if previous_name is not None else name
            if previous_name is not None and (target not in names or
                                               (name != target and name in names)):
                return False
            now = int(time.time())
            if target in names:
                index = names.index(target)
                entry = dict(configs[index], updated_at=now)
            else:
                index = len(configs)
                entry = dict(created_at=now)
            entry.update(name=name, robots=[dict(r) for r in robots])
            configs[index:index + 1] = [entry]
            self._data["saved_configs"] = configs
            if not self._save():
                self._data["saved_configs"] = old
                return False
            return True

    def delete_saved_config(self, name: str) -> bool:
        configs = self._data.get("saved_configs", [])
        before = len(configs)
        self._data["saved_configs"] = [c for c in configs if c.get("name") != name]
        if len(self._data["saved_configs"]) < before:
            self._save()
            logger.info("删除配置：%s", name)
            return True
        return False

    def remove_saved_robot(self, cfg_id: str):
        robots = self._data.get("saved_robots", [])
        before = len(robots)
        self._data["saved_robots"] = [r for r in robots if r.get("cfg_id") != cfg_id]
        if len(self._data["saved_robots"]) < before:
            logger.info("删除已保存机器人 cfg_id=%s", cfg_id)
        self._save()

    def remove_robot_by_sn(self, sn: str):
        """删除 saved_robots 中对应 SN 的记录（保留 saved_entries）"""
        robots = self._data.get("saved_robots", [])
        before = len(robots)
        self._data["saved_robots"] = [r for r in robots if r.get("sn") != sn]
        if len(self._data["saved_robots"]) < before:
            logger.info("删除已保存机器人 SN=%s", sn)
        self._save()

    def clear_saved_robots(self):
        self._data["saved_robots"] = []
        self._save()
        logger.info("已清空所有保存的机器人配置")

    @property
    def config_path(self) -> str:
        return self._path


# ──────────────────────────────────────────────────────────
# RobotInfo — 单台机器人的数据模型
# ──────────────────────────────────────────────────────────
class RobotInfo:
    def __init__(self, robot_id: str, name: str, robot_type: str,
                 ip: Optional[str] = None, sn: Optional[str] = None,
                 token: str = "", aes_128_key: str = ""):
        self.id         = robot_id
        self.name       = name
        self.robot_type = robot_type
        self.ip         = ip
        self.sn         = sn
        self.token      = token
        # 新固件 (data2=3) 的 per-device AES-128 key（32 位十六进制字符串）
        self.aes_128_key = aes_128_key
        self.status     = STATUS_DISCONNECTED
        self.battery: Optional[int] = None
        self._battery_session = None
        self._manual_stick = None
        self._last_manual_stick = None
        self.error_msg  = ""
        self.conn: Optional[UnitreeWebRTCConnection] = None
        self._avoidance_session: AvoidanceSession | None = None
        self._avoidance_conn = None
        self._avoidance_epoch = 0
        # 对应的 ConfigManager cfg_id（可选，已保存的机器人才有）
        self.cfg_id: Optional[str] = None
        # Go2 姿态标记：趴下/坐下/站立等姿态指令后置 True，
        # 下次摇杆移动前自动发 RecoveryStand 恢复行走模式
        self.needs_recovery: bool = False

    def preset_entry(self) -> dict:
        """本地保存专用，包含凭据，不能直接用作 MCP 响应。"""
        return dict(name=self.name, robot_type=self.robot_type, ip=self.ip or "",
                    sn=self.sn or "", token=self.token or "", aes_128_key=self.aes_128_key or "")

    @property
    def is_go2(self) -> bool:
        return self.robot_type == ROBOT_TYPE_GO2

    @property
    def is_g1(self) -> bool:
        return self.robot_type == ROBOT_TYPE_G1

    @property
    def display_name(self) -> str:
        prefix = "🐕" if self.is_go2 else "🤖"
        return f"{prefix} {self.name}"


@dataclass(frozen=True)
class LocalAdjustmentRequest:
    """One desktop decision for one live, stationary pair and one target."""
    robot_ids: tuple[str, str]
    reference_id: str
    current: FormationSlot
    target: FormationSlot
    straighten: bool
    avoidance: tuple[AvoidanceState, AvoidanceState]
    column_plan: ColumnTransition | None = None
    compact: bool = True
    decision: Future = field(default_factory=Future, repr=False)

    @property
    def distance_m(self):
        return math.dist(slot_pose(self.current)[:2], slot_pose(self.target)[:2])

    @property
    def turn_deg(self):
        return abs(math.remainder(self.current.yaw_deg - self.target.yaw_deg, 360.))

    def eligible(self):
        if not all(s.verified_on or s.local_confirmation_possible for s in self.avoidance):
            return False
        if self.column_plan is not None:
            return (not self.straighten and self.column_plan.path[-1] == self.target
                    and plan_column_transition(self.current, self.target) is not None)
        if self.compact:
            return (self.turn_deg <= ROW_YAW_LIMIT_DEG
                    and compact_path_ok((0., 0., 0.), slot_pose(self.current), slot_pose(self.target)))
        return all(math.hypot(s.forward_m, s.left_m) >= DEFAULT_SPACING_M for s in (self.current, self.target))


# ──────────────────────────────────────────────────────────
# RobotManager — 核心后台管理器
# ──────────────────────────────────────────────────────────
class RobotManager(QObject):
    """
    在后台 asyncio 线程中管理所有机器人的 WebRTC 连接。
    通过 Qt 信号向 UI 报告状态变化，完全线程安全。
    """

    # ── Qt 信号 ──
    robot_added           = pyqtSignal(str)           # robot_id
    robot_removed         = pyqtSignal(str)           # robot_id
    robot_updated         = pyqtSignal(str)           # robot_id
    robot_status_changed  = pyqtSignal(str, str, str) # id, status, error_msg
    robot_battery_updated = pyqtSignal(str, int)      # id, battery_%
    scan_progress         = pyqtSignal(str)           # 进度文字
    scan_finished         = pyqtSignal(dict)          # sn -> ip
    command_result        = pyqtSignal(str, bool, str) # id, ok, msg
    log_message           = pyqtSignal(str)           # UI 日志（带时间戳）
    audio_list_result     = pyqtSignal(str, list, str, int)  # robot_id, items, error, request_id
    audio_upload_progress = pyqtSignal(str, int, int)  # robot_id, current, total
    audio_upload_cancelled = pyqtSignal(str)          # robot_id
    audio_upload_done     = pyqtSignal(str, bool, str) # robot_id, ok, msg
    audio_delete_done     = pyqtSignal(str, str, bool, str)  # robot_id, audio_uuid, ok, error
    lidar_capture_status  = pyqtSignal(str, object, bool, str)  # robot_id, map, running, message
    lidar_capture_frame   = pyqtSignal(str, object, int, int)  # robot_id, map, frame points, accumulated points
    live_preview_frame    = pyqtSignal(str, object)  # robot_id, QImage
    live_preview_cloud    = pyqtSignal(str, object)  # robot_id, Nx3 ndarray
    live_preview_status   = pyqtSignal(str, str, str)  # robot_id, channel, status
    mapping_preview_cloud = pyqtSignal(str, object, object)  # robot_id, Nx3 ndarray, LidarFrameMetadata
    mapping_preview_status = pyqtSignal(str, str)  # robot_id, status
    choreography_interrupted = pyqtSignal(object, str)  # exact playback lease, local reason
    relative_position_status = pyqtSignal(str, str)  # hold_id, message
    relative_position_failed = pyqtSignal(str, str)  # hold_id, error
    relative_position_preempted = pyqtSignal(str, str)  # hold_id, manual-action message
    local_adjustment_requested = pyqtSignal(object)  # LocalAdjustmentRequest
    ground_alignment_changed = pyqtSignal()
    avoidance_changed = pyqtSignal(str)  # re-read this device's connection-bound state

    # 执行后会脱离行走模式的 sport 指令 api_id 集合。
    # 发送这些指令后，需要在下次摇杆移动前先发 RecoveryStand 恢复行走。
    _POSTURE_BREAK_CMDS = {
        SPORT_CMD["StandDown"],      # 趴下
        SPORT_CMD["StandUp"],        # 站立（非行走姿态）
        SPORT_CMD["Sit"],            # 坐下
        SPORT_CMD["BalanceStand"],   # 平衡站
        SPORT_CMD["Damp"],           # 阻尼模式
        SPORT_CMD["RiseSit"],        # 坐立
        # 动作与舞蹈类（执行后会导致无法行走，需要自动恢复）
        SPORT_CMD["Dance1"],
        SPORT_CMD["Dance2"],
        SPORT_CMD["Hello"],
        SPORT_CMD["Stretch"],
        SPORT_CMD["Wallow"],
        SPORT_CMD["Pose"],
        SPORT_CMD["Scrape"],
        SPORT_CMD["FrontFlip"],
        SPORT_CMD["LeftFlip"],
        SPORT_CMD["RightFlip"],
        SPORT_CMD["BackFlip"],
        SPORT_CMD["FrontJump"],
        SPORT_CMD["FrontPounce"],
        SPORT_CMD["WiggleHips"],
        SPORT_CMD["FingerHeart"],
        SPORT_CMD["Bound"],
        SPORT_CMD["MoonWalk"],
        SPORT_CMD["OnesidedStep"],
        SPORT_CMD["CrossStep"],
        SPORT_CMD["Handstand"],
        SPORT_CMD["StandOut"],
    }
    # Coalesce competing *posture* selections. Keep explicit performance
    # actions and brakes (Damp/StopMove) deliverable under their motion lease.
    _ORDERED_MANUAL_POSTURES = frozenset(SPORT_CMD[name] for name in (
        "StandUp", "StandDown", "BalanceStand", "RecoveryStand", "Sit", "RiseSit"))

    def __init__(self, parent: Optional[QObject] = None,
                 config: Optional["ConfigManager"] = None):
        super().__init__(parent)
        self._robots: Dict[str, RobotInfo] = {}
        self._config = config
        self._lock   = threading.Lock()
        # 按 IP/SN 键追踪正在清理中的旧连接，避免删除后立即重新连接时端口冲突
        self._pending_cleanup: Dict[str, object] = {}
        # 看门狗代际编号：每次新建看门狗时递增，旧看门狗检测到不匹配后自动退出
        self._watchdog_gen: Dict[str, int] = {}
        self._connection_gen: Dict[str, int] = {}
        self._avoidance_tasks: set[asyncio.Task] = set()
        self._audio_playback_tasks: Dict[str, asyncio.Task] = {}
        self._motion = MotionAuthority()
        self._pending_stop_tasks = set()
        self._playback_lock = threading.RLock()
        self._playback_lease = None
        self._precision_connections = {}
        self._precision_intents = {}
        self._hold_intents = {}
        # Event-loop only: later joystick ticks must observe the same standing dwell.
        self._joystick_ready_at = {}
        self._hold_connections = {}
        self._precision_move_tasks: Dict[str, asyncio.Task] = {}
        # A hold occupies its robots while the initial telemetry handshake is pending.
        # Keeping the preparation task separate lets stop/disconnect cancel that wait.
        self._relative_position_hold_start_tasks: Dict[str, asyncio.Task] = {}
        self._relative_position_hold_tasks: Dict[str, asyncio.Task] = {}
        self._relative_position_hold_robots: Dict[str, tuple[str, ...]] = {}
        self._relative_position_hold_paused: Dict[str, set[str]] = {}
        self._manual_hold_state = None
        self._auto_fit_workers = set()
        self._managed_topic_subscriptions: Dict[tuple[int, str], dict] = {}
        # 仅在后台事件循环访问；None 表示取消中，仍占用该机器人的上传位置。
        self._audio_uploads: Dict[str, Optional[asyncio.Task]] = {}
        # 每台机器人的独立 LiDAR 采集会话。会话只在后台 asyncio 线程读写。
        self._lidar_sessions: Dict[str, dict] = {}
        self._lidar_starting: Dict[str, asyncio.Task] = {}
        self._lidar_stopping: Dict[str, asyncio.Task] = {}
        self._lidar_capture_requests: Dict[str, asyncio.Task] = {}
        self._lidar_clocks: Dict[str, tuple[object, LidarSourceClock]] = {}
        self._live_preview: Dict[str, dict] = {}
        self._mapping_preview: Dict[str, dict] = {}
        self._live_preview_lock = asyncio.Lock()
        # Latest accepted multi-device ground alignment from the mapping dialog.
        # Kept as a snapshot so choreography can use it without sharing mutable
        # point-cloud objects across the Qt and asyncio threads.
        self._ground_alignment = None
        self._ground_alignment_connections = {}
        # 录制钩子：(event, robot_ids, **kw) 可选回调
        self._rec_hook = None

        self._loop   = asyncio.new_event_loop()
        self._submission_lock = threading.Lock()
        self._accept_submissions = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True,
                                        name="UnitreeAsyncLoop")
        self._thread.start()

    # ── 事件循环线程 ──
    def _run_loop(self):
        if sys.platform == "win32":
            asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_forever()
        finally:
            # 优雅地清理所有的异步生成器和悬空任务，确保底层连接完全释放
            tasks = asyncio.all_tasks(self._loop)
            for t in tasks:
                t.cancel()
            if tasks:
                self._loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
            self._loop.run_until_complete(self._loop.shutdown_asyncgens())
            if hasattr(self._loop, "shutdown_default_executor"):
                self._loop.run_until_complete(self._loop.shutdown_default_executor())
            self._loop.close()

    def _submit(self, coro):
        # A Qt timer/signal can still fire during destruction. Close an
        # unsubmitted coroutine; do not let RuntimeError escape the event handler.
        with self._submission_lock:
            if self._accept_submissions and not self._loop.is_closed():
                try:
                    return asyncio.run_coroutine_threadsafe(coro, self._loop)
                except RuntimeError:
                    if not self._loop.is_closed():
                        coro.close()
                        raise
            coro.close()
            cancelled = Future()
            cancelled.cancel()
            return cancelled

    def shutdown(self):
        with self._submission_lock:
            if not self._accept_submissions:
                return
            self._accept_submissions = False
            for rid in tuple(self._robots):
                # A second transition would invalidate the stop just queued by
                # the player on window close, before it reaches the event loop.
                if self.motion_status(rid).owner != "stopping":
                    self._motion.transition(rid, self._motion_conn(rid), "stopping", _t("控制器正在关闭"))
            if self._loop.is_closed():
                return
            logger.info("RobotManager 关闭，断开所有连接…")
            coro = self._disconnect_all()
            try:
                future = asyncio.run_coroutine_threadsafe(coro, self._loop)
            except RuntimeError:
                coro.close()
                if self._loop.is_closed():
                    return
                raise
        if threading.current_thread() is self._thread:
            future.add_done_callback(lambda _f: self._loop.stop())
            return
        try:
            future.result(timeout=3.0)   # 最多等 3 秒让断开完成
        except Exception:
            pass
        if not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._loop.stop)

    async def _disconnect_all(self):
        # Stops submitted before shutdown run ahead of this coroutine on the
        # same loop. Allow the mode reset to finish within the 3s shutdown budget.
        if self._pending_stop_tasks:
            _, pending = await asyncio.wait(self._pending_stop_tasks, timeout=2.5)
            for task in pending:
                task.cancel()
            if pending:
                logger.warning("关闭前停止流程超时，请现场确认设备状态")
        for robot in tuple(self._robots.values()):
            self._drop_connection_monitors(robot)
        for task in tuple(self._avoidance_tasks):
            task.cancel()
        await asyncio.gather(*(self._cancel_lidar_capture_request(rid)
                               for rid in tuple(self._lidar_capture_requests)))
        await self._set_mapping_preview_async(())
        await asyncio.gather(*(self._stop_live_preview_async(rid)
                               for rid in tuple(self._live_preview)),
                             return_exceptions=True)
        await asyncio.gather(*(
            self._stop_relative_position_hold_async(hold_id)
            for hold_id in set(self._relative_position_hold_tasks)
            | set(self._relative_position_hold_start_tasks)
        ), return_exceptions=True)
        await asyncio.gather(*(self._stop_lidar_capture_async(rid)
                               for rid in (set(self._lidar_sessions)
                                           | set(self._lidar_starting)
                                           | set(self._lidar_stopping))),
                             return_exceptions=True)
        await asyncio.gather(*(self._cancel_precision_move_async(rid)
                               for rid in tuple(self._precision_move_tasks)))
        tasks = [r.conn.disconnect()
                 for r in self._robots.values() if r.conn]
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)

    # ── 日志辅助 ──
    def _log(self, msg: str, level: str = "info"):
        ts = time.strftime("%H:%M:%S")
        ui_msg = f"[{ts}] {msg}"
        getattr(logger, level)(msg)
        self.log_message.emit(ui_msg)

    def log_user_action(self, action: str, detail: str = ""):
        """从 UI 线程记录用户操作（点击按钮等）。"""
        full = f"[用户操作] {action}" + (f" | {detail}" if detail else "")
        logger.info(full)
        ts = time.strftime("%H:%M:%S")
        self.log_message.emit(f"[{ts}] {full}")

    # ── 公开 API（Qt 线程调用）──

    @property
    def robots(self) -> Dict[str, RobotInfo]:
        return self._robots

    def get_robot(self, robot_id: str) -> Optional[RobotInfo]:
        return self._robots.get(robot_id)

    def avoidance_state(self, robot_id: str) -> AvoidanceState:
        """Last SDK read-back for this connection only; never infer it from intent."""
        robot = self._robots.get(robot_id)
        if robot is None:
            return AvoidanceState()
        if not robot.is_go2:
            return AvoidanceState(status="unsupported", detail="Go2 only")
        if robot.status != STATUS_CONNECTED or robot.conn is None:
            return AvoidanceState()
        session = robot._avoidance_session
        if session is None or robot._avoidance_conn is not robot.conn:
            return AvoidanceState(status="error", detail="No read-back for this connection")
        return session.state

    def set_avoidance(self, robot_id: str, enabled: bool) -> Future:
        """Set and verify one Go2's switch; queued work cannot follow a reconnect."""
        if type(enabled) is not bool:
            raise TypeError("avoidance enable must be a boolean")
        return self._avoidance_request(robot_id, enabled)

    def refresh_avoidance(self, robot_id: str) -> Future:
        """Read the current switch without issuing a physical write."""
        return self._avoidance_request(robot_id, None)

    def _avoidance_request(self, robot_id, enabled):
        robot = self._robots.get(robot_id)
        session = robot._avoidance_session if robot else None
        if (robot is None or not robot.is_go2 or robot.status != STATUS_CONNECTED
                or robot.conn is None or robot._avoidance_conn is not robot.conn
                or session is None):
            future = Future()
            future.set_result(self.avoidance_state(robot_id))
            return future
        return self._submit(session.refresh() if enabled is None else session.configure(enabled))

    async def _set_formation_avoidance(self, robot_ids, enabled, *, changed_only=False):
        """Temporarily switch selected Go2 avoidance for a formation episode."""
        matched = set()
        for rid in tuple(dict.fromkeys(robot_ids)):
            robot = self._robots.get(rid)
            session = getattr(robot, "_avoidance_session", None)
            if (robot is None or not robot.is_go2 or robot.status != STATUS_CONNECTED
                    or robot.conn is None
                    or getattr(robot, "_avoidance_conn", None) is not robot.conn
                    or session is None):
                logger.info(
                    "主界面队形避障切换跳过 robot=%s requested=%s reason=no_readback_session",
                    rid, enabled)
                continue
            state = session.state
            if not enabled and state.actual is not True:
                logger.info(
                    "主界面队形避障切换跳过 robot=%s requested=%s reason=not_verified_on actual=%s status=%s",
                    rid, enabled, state.actual, state.status)
                continue
            if state.actual == enabled:
                if not changed_only:
                    matched.add(rid)
                continue
            try:
                state = await session.configure(enabled)
            except Exception:
                logger.exception(
                    "主界面队形避障切换异常 robot=%s requested=%s", rid, enabled)
                continue
            logger.info(
                "主界面队形避障切换 robot=%s requested=%s actual=%s status=%s",
                rid, enabled, state.actual, state.status)
            if state.actual == enabled:
                matched.add(rid)
            else:
                logger.warning(
                    "主界面队形避障切换未生效 robot=%s requested=%s actual=%s status=%s detail=%s",
                    rid, enabled, state.actual, state.status, state.detail)
        return matched

    def _drop_connection_monitors(self, robot: RobotInfo):
        with self._lock:
            robot._battery_session = None
            robot.battery = None
            robot._manual_stick = None
            robot._last_manual_stick = None
        self._drop_avoidance_session(robot)

    def _drop_avoidance_session(self, robot: RobotInfo):
        session = robot._avoidance_session
        if session is not None:
            robot._avoidance_session = None
            robot._avoidance_conn = None
            session.close()
            self.avoidance_changed.emit(robot.id)

    def _start_avoidance_session(self, robot: RobotInfo):
        """Run only after connecting/reconnecting; do not delay monitoring or watchdog."""
        self._drop_avoidance_session(robot)
        if (self._robots.get(robot.id) is not robot or not robot.is_go2
                or robot.conn is None or robot.status != STATUS_CONNECTED):
            return
        conn = robot.conn
        robot._avoidance_epoch += 1
        pub = getattr(getattr(conn, "datachannel", None), "pub_sub", None)
        api = getattr(sdk_constants, "OBSTACLES_AVOID_API", {})

        def changed(state):
            if (self._robots.get(robot.id) is robot and robot.conn is conn
                    and robot._avoidance_session is session and robot.status == STATUS_CONNECTED):
                self.avoidance_changed.emit(robot.id)
                logger.info("Go2 avoidance [%s]: requested=%s actual=%s status=%s %s",
                            robot.id, state.requested, state.actual, state.status, state.detail)

        session = AvoidanceSession(getattr(pub, "publish_request_new", None),
                                   topic=RTC_TOPIC.get("OBSTACLES_AVOID"),
                                   set_id=api.get("SWITCH_SET"), get_id=api.get("SWITCH_GET"),
                                   changed=changed, connection_epoch=robot._avoidance_epoch)
        robot._avoidance_session, robot._avoidance_conn = session, conn
        task = asyncio.create_task(session.configure(True))
        self._avoidance_tasks.add(task)
        task.add_done_callback(self._avoidance_tasks.discard)

    @property
    def ground_alignment(self):
        """Return the latest accepted point-cloud alignment snapshot."""
        with self._lock:
            alignment = self._ground_alignment
            if alignment is None:
                return None
            reference_id, transforms, frames = alignment
            return (reference_id, dict(transforms), dict(frames))

    def set_ground_alignment(self, reference_id: str, transforms: dict,
                             frames: Optional[dict] = None, *, connections=None):
        """Store the accepted transforms and the connections that produced them."""
        with self._lock:
            current = {
                rid: robot.conn for rid in transforms
                if (robot := self._robots.get(rid)) is not None
            }
            if connections is not None and any(
                    current.get(rid) is not conn for rid, conn in connections.items()):
                return False
            self._ground_alignment = (
                str(reference_id), dict(transforms), dict(frames or {}))
            self._ground_alignment_connections = current
        self.ground_alignment_changed.emit()
        return True

    def clear_ground_alignment(self):
        with self._lock:
            self._ground_alignment = None
            self._ground_alignment_connections = {}
        self.ground_alignment_changed.emit()

    def _manual_hold_calibration(self, robot_ids):
        with self._lock:
            alignment = self._ground_alignment
            if (alignment is None or len(robot_ids) < 2 or
                    any(rid not in alignment[1] or alignment[2].get(rid) not in {"odom", "map", "world"}
                        or (robot := self._robots.get(rid)) is None
                        or not robot.is_go2 or robot.status != STATUS_CONNECTED or not robot.conn
                        or self._ground_alignment_connections.get(rid) is not robot.conn
                        for rid in robot_ids)):
                return None
            return alignment

    def can_hold_manual_relative_position(self, robot_ids):
        return self._manual_hold_calibration(tuple(dict.fromkeys(robot_ids))) is not None

    @staticmethod
    def _hold_feedback_fresh(state, now):
        times = [state["pose_times"][rid] for rid in state["robot_ids"]]
        age_limit = _PRECISION_TELEMETRY_TIMEOUT
        if state.get("mcp_control"):
            age_limit = min(_MCP_POSE_MAX_AGE_S, age_limit)
        return (all(0 <= now - t <= age_limit for t in times)
                and max(times) - min(times) <= _FORMATION_MAX_POSE_SKEW_S)

    def _check_hold_context(self, state, *, compact=False):
        """Check ownership, usable pose feedback and posture, even for a stationary review."""
        if state.get("stop_failed"):
            raise RuntimeError(_t("停车指令未完整提交，请现场确认设备状态。"))
        ids = state["robot_ids"]
        if (state is not self._manual_hold_state
                or self._manual_hold_calibration(ids) is not state["calibration"]
                or not self.motion_context_current(state["motion_tickets"])
                or self._motion.intent(("hold", "manual")) != state["intent"]
                or any(pub.channel.readyState != "open" for pub in state["pubs"].values())):
            raise RuntimeError(_t("控制任务已取消或连接已变化"))
        if state.get("pose_gap") or not self._hold_feedback_fresh(state, self._loop.time()):
            raise RuntimeError(_t("队形位姿过期或不同步，已停止整组移动。"))
        if state.get("mcp_control") or compact:
            if compact and any(self._loop.time() - t > _MCP_POSE_MAX_AGE_S
                               for t in state["pose_times"].values()):
                raise RuntimeError(_t("队形位姿过期或不同步，已停止整组移动。"))
            if any(self._robots[rid].needs_recovery for rid in ids):
                raise RuntimeError(_t("请在本机确认设备已恢复站立后重新启动保持。"))

    def mcp_avoidance_ready(self, ids, state=None):
        """An explicit local exception is scoped to its original MCP hold."""
        if len(ids) != 2 or len(set(ids)) != 2:
            return False
        if state is not None:
            if (state is not self._manual_hold_state or not state.get("mcp_control")
                    or set(ids) != set(state["robot_ids"])):
                return False
            authorized = state.get("mcp_avoidance_grant")
            if callable(authorized) and authorized() is True:
                return True
        return all((s := self.avoidance_state(rid)).status == "verified" and s.actual is True
                   for rid in ids)

    def _check_hold_motion(self, state, *, compact=False):
        """Check the live motion policy without changing either robot's settings."""
        self._check_hold_context(state, compact=compact)
        if state.get("mcp_control"):
            if state.get("paused"):
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            if not self.mcp_avoidance_ready(state["robot_ids"], state):
                raise RuntimeError(_t("MCP 移动要求所有设备的避障均已确认开启。"))
        elif compact:
            for rid in state["robot_ids"]:
                avoidance = self.avoidance_state(rid)
                if avoidance.status == "verified" and avoidance.actual is True:
                    continue
                if avoidance.actual is False:
                    raise RuntimeError(_t("「{name}」的避障已关闭，请在本机重新发起并确认本次调整。",
                                          name=self._robots[rid].name))
                raise RuntimeError(_t("避障未确认开启，请在本机重新发起并确认本次调整。"))

    def manual_relative_slots(self, robot_ids, reference_id=None):
        """Current slots in the active manual hold's reference body frame."""
        from relative_position import estimate_ground_pose

        ids = tuple(dict.fromkeys(robot_ids))
        state = self._manual_hold_state
        if (state is None or state.get("pose_gap") or state.get("stop_failed")
                or tuple(state["robot_ids"]) != ids
                or not self._hold_feedback_fresh(state, self._loop.time())
                or not self.motion_context_current(state["motion_tickets"])
                or self._motion.intent(("hold", "manual")) != state["intent"]):
            return None
        leader = state["reference_id"]
        if reference_id not in (None, leader):
            return None
        calibration = state["calibration"]
        if calibration is None or self._manual_hold_calibration(ids) is not calibration:
            return None
        poses = {}
        for rid in ids:
            odometry = state["latest_poses"].get(rid)
            if odometry is None:
                return None
            try:
                poses[rid] = estimate_ground_pose(
                    calibration[1][rid], (0, 0, 0), odometry)
            except (KeyError, TypeError, ValueError, IndexError):
                return None
        reference = poses[leader]
        slots = {rid: relative_slot(reference, poses[rid]) for rid in ids}
        slots[leader] = FormationSlot(0.0, 0.0, 0.0)
        return slots

    def add_robot(self, name: str, robot_type: str,
                  ip: Optional[str] = None,
                  sn: Optional[str] = None,
                  token: str = "",
                  cfg_id: Optional[str] = None,
                  aes_128_key: str = "") -> str:
        """添加机器人并开始连接，返回 robot_id。"""
        robot_id = uuid.uuid4().hex[:8]
        robot = RobotInfo(robot_id, name, robot_type, ip=ip, sn=sn,
                          token=token, aes_128_key=aes_128_key)
        robot.status = STATUS_CONNECTING
        robot.cfg_id = cfg_id
        with self._lock:
            self._robots[robot_id] = robot
            self._connection_gen[robot_id] = 1
        logger.info("添加机器人：name=%s type=%s ip=%s sn=%s robot_id=%s",
                    name, robot_type, ip, sn, robot_id)
        self.robot_added.emit(robot_id)
        self._submit(self._connect_robot(robot_id))
        return robot_id

    def update_robot(self, robot_id: str, *, name: str, ip: Optional[str],
                     sn: Optional[str] = None, token: Optional[str] = None,
                     aes_128_key: Optional[str] = None) -> Future:
        """Update editable robot fields and reconnect when its address changes."""
        return self._submit(self._update_robot_async(
            robot_id, name.strip(), ip.strip() if ip else None,
            sn.strip() if sn else None, token, aes_128_key))

    async def _update_robot_async(self, robot_id: str, name: str,
                                  ip: Optional[str], sn: Optional[str],
                                  token: Optional[str], aes_128_key: Optional[str]):
        robot = self._robots.get(robot_id)
        if not robot:
            raise RuntimeError("机器人不存在")
        if not name:
            raise ValueError("机器人名称不能为空")
        if not ip and not sn:
            raise ValueError("没有提供 IP 或 SN")
        old_ip = robot.ip
        old_sn = robot.sn
        old_conn = robot.conn
        robot.name = name
        address_changed = ip != old_ip or sn != old_sn
        robot.sn = sn
        if token is not None:
            robot.token = token
        if aes_128_key is not None:
            robot.aes_128_key = aes_128_key
        if address_changed:
            self._drop_connection_monitors(robot)
            robot.ip = ip
            self._connection_gen[robot_id] = self._connection_gen.get(robot_id, 0) + 1
            self._watchdog_gen[robot_id] = self._watchdog_gen.get(robot_id, 0) + 1
            robot.status = STATUS_CONNECTING
            robot.error_msg = ""
        self.robot_updated.emit(robot_id)
        if not address_changed:
            self.robot_status_changed.emit(robot_id, robot.status, robot.error_msg)
            return

        if old_conn is not None:
            cleanup_key = old_ip or old_sn or robot_id
            self._pending_cleanup[cleanup_key] = old_conn
            await self._cleanup_conn_async(robot_id, cleanup_key, old_conn)
        robot = self._robots.get(robot_id)
        if not robot:
            return
        robot.conn = None
        self.robot_status_changed.emit(robot_id, STATUS_CONNECTING, "")
        await self._connect_robot(robot_id)

    def remove_robot(self, robot_id: str):
        with self._lock:
            robot = self._robots.pop(robot_id, None)
        if robot:
            logger.info("删除机器人：%s (robot_id=%s)", robot.name, robot_id)
            self._drop_connection_monitors(robot)
            # 使旧看门狗失效
            self._watchdog_gen.pop(robot_id, None)
            self._connection_gen.pop(robot_id, None)
            if robot.conn:
                # 按 IP/SN 登记"清理中"，让后续同 IP 连接等待清理完成
                cleanup_key = robot.ip or robot.sn or robot_id
                self._pending_cleanup[cleanup_key] = robot.conn
                self._submit(self._cleanup_conn_async(robot_id, cleanup_key, robot.conn))
            elif (robot_id in self._lidar_sessions or robot_id in self._lidar_starting
                  or robot_id in self._lidar_stopping or robot_id in self._live_preview):
                self._submit(self._stop_robot_sensor_sessions_async(robot_id))
        self.robot_removed.emit(robot_id)

    async def _cleanup_conn_async(self, robot_id: str, cleanup_key: str, conn):
        """等待旧连接完全断开后，从 pending_cleanup 中移除。"""
        try:
            await self._stop_robot_sensor_sessions_async(robot_id)
            await self._stop_relative_position_holds_for_robot(robot_id, connection=conn)
            await self._cancel_precision_move_async(robot_id, connection=conn)
            await conn.disconnect()
            logger.info("旧连接已释放 [key=%s]", cleanup_key)
        except Exception as e:
            logger.debug("旧连接清理异常 [%s]: %s", cleanup_key, e)
        finally:
            self._pending_cleanup.pop(cleanup_key, None)
            if self._lidar_clocks.get(robot_id, (None,))[0] is conn:
                self._lidar_clocks.pop(robot_id, None)
            dwell = self._joystick_ready_at.get(robot_id)
            if dwell and dwell[1] is conn:
                self._joystick_ready_at.pop(robot_id, None)

    async def _stop_robot_sensor_sessions_async(self, robot_id: str):
        async with self._live_preview_lock:
            await self._cancel_lidar_capture_request(robot_id)
            await self._stop_mapping_preview_locked_async(robot_id)
            await self._stop_live_preview_locked_async(robot_id)
            await self._stop_lidar_capture_async(robot_id)

    def reconnect_robot(self, robot_id: str):
        robot = self._robots.get(robot_id)
        if robot:
            logger.info("手动重连：%s", robot.name)
            connection_gen = self._connection_gen.get(robot_id, 0) + 1
            self._connection_gen[robot_id] = connection_gen
            robot.status = STATUS_RECONNECTING
            self._drop_connection_monitors(robot)
            self.robot_status_changed.emit(robot_id, STATUS_RECONNECTING, "")
            self._submit(self._attempt_reconnect(robot_id, max_attempts=5, connection_gen=connection_gen))

    def set_recording_hook(self, hook):
        """注册录制钩子。hook(event, robot_ids, **kw) 将在每次发送指令时被调用。"""
        self._rec_hook = hook

    def clear_recording_hook(self):
        self._rec_hook = None

    def motion_status(self, robot_id: str) -> MotionStatus:
        """Local controller state only; never proof that the physical robot has stopped."""
        return self._motion.status_for(robot_id, self._motion_conn(robot_id))

    def last_manual_stick(self, robot_id):
        """Last finished local gesture on this connection. Never a command profile."""
        with self._lock:
            robot = self._robots.get(robot_id)
            if not robot or robot.status != STATUS_CONNECTED or not robot._last_manual_stick:
                return None
            connection, stamp, report = robot._last_manual_stick
            if connection is not robot.conn:
                return None
            return dict(report, age_s=round(time.monotonic() - stamp, 3))

    def _motion_conn(self, rid):
        robot = self._robots.get(rid)
        return robot.conn if robot is not None and robot.status == STATUS_CONNECTED else None

    def capture_motion_context(self, robot_ids):
        """Capture at scheduling time; delayed work must NEVER mint a fresh context on delivery."""
        return {rid: self._motion.capture(rid, self._motion_conn(rid)) for rid in robot_ids}

    def begin_choreography_control(self, robot_ids):
        """Claim the player's complete motion group before preflight/timers are scheduled."""
        ids = tuple(dict.fromkeys(robot_ids))
        with self._playback_lock:
            if (self._playback_lease is not None or not self._accept_submissions or
                    any(self.motion_status(rid).owner != "idle" for rid in ids)):
                raise RuntimeError(_t("其他控制任务正在执行，请先停止"))
            tickets = self.capture_motion_context(ids)
            lease = self._motion.claim(tickets, self._motion_conn, "choreography", allowed_owners={"idle"})
            if not lease:
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            self._playback_lease = lease
            return lease

    def _command_context(self, ids, context=None):
        # An ordinary tick cannot mint a new ticket for a robot reserved by a
        # player; a player must keep passing the SAME start-time lease.
        with self._playback_lock:
            group = self._playback_lease
            if context is not None:
                if group and set(ids).intersection(group) and group is not context:
                    return {}
                return {rid: context[rid] for rid in ids if rid in context}
            return self.capture_motion_context(rid for rid in ids if not group or rid not in group)

    def _dispatch_set(self, ticket):
        # A previously queued command for B must not slip out while A in the
        # same playback has been revoked but the player's Qt timer hasn't run.
        group = self._playback_lease
        owner = group.get(ticket.robot_id) if group else None
        if owner and owner.generation == ticket.generation and owner.connection is ticket.connection:
            return (*group.values(), ticket)
        return (ticket,)

    def _group_dispatch_set(self, tickets):
        first = next(iter(tickets.values()))
        guard = self._dispatch_set(first)
        return guard if len(guard) > 1 else tickets.values()

    def _ticket_current(self, ticket, *, stopping=False):
        return all(self._motion.matches(t, self._motion_conn(t.robot_id), allow_stopping=stopping)
                   for t in self._dispatch_set(ticket))

    def _inside_playback(self, tickets):
        with self._playback_lock:
            group = self._playback_lease
            return bool(tickets and group) and all(group.get(rid) is t for rid, t in tickets.items())

    def end_choreography_control(self, lease):
        """Release only this session (even when a late Qt completion arrives)."""
        with self._playback_lock:
            if lease is None or self._playback_lease is not lease:
                return
            # The player's final queued G1 joystick sample becomes obsolete
            # when we release this lease. Guarantee a terminal neutral sample on
            # the same connection; this is NOT the confirmed G1 damping action.
            # Go2 stop tickets have already replaced their playback tickets.
            # Check each G1 independently, just as in the takeover cleanup below.
            g1 = [rid for rid, ticket in lease.items()
                  if self._motion.matches(ticket, self._motion_conn(rid)) and self._robots[rid].is_g1]
            if g1:
                self._submit_motion_stop(g1, self._neutral_g1_async, _t("编排控制已结束"), go2=False)
            for ticket in lease.values():
                self._finish_motion_ticket(ticket, _t("编排控制已结束"))
            self._playback_lease = None

    async def _neutral_g1_async(self, ids, *, stop_context):
        # Normal takeover releases the G1 joystick; it must never engage Damp.
        await self._send_joystick_async(ids, 0., 0., 0., 0., tickets=stop_context, stopping=True)

    def revoke_choreography_control(self, lease, reason):
        with self._playback_lock:
            if lease is None or self._playback_lease is not lease:
                return
            # Stop each still-owned member, even if another member's transport has gone.
            valid = [rid for rid, t in lease.items() if self._motion.matches(t, self._motion_conn(rid))]
            if any(self._robots[rid].is_go2 for rid in valid):
                self._submit_motion_stop(valid, self._stop_choreography_async, reason)
            if any(self._robots[rid].is_g1 for rid in valid):
                self._submit_motion_stop(valid, self._neutral_g1_async, reason, go2=False)
            # Keep the group fence visible until old tokens can no longer
            # dispatch (including a disconnected/skipped role).
            for ticket in lease.values():
                self._finish_motion_ticket(ticket, reason)
            self._playback_lease = None
        self.choreography_interrupted.emit(lease, reason)

    def begin_manual_gesture(self, robot_ids):
        ids = tuple(dict.fromkeys(robot_ids))
        with self._playback_lock:
            lease = self._playback_lease
            if lease and set(lease).intersection(ids):
                self.revoke_choreography_control(lease, _t("手动接管，已请求停止编排"))
                return {}   # This press only stops. A later press must obtain permission again.
            if any(self.motion_status(rid).owner == "stopping" for rid in ids):
                return {}
            return self.capture_motion_context(ids)

    def motion_context_current(self, tickets):
        return bool(tickets) and all(self._ticket_current(t) for t in tickets.values())

    def _motion_targets(self, tickets, *, stopping=False):
        return [rid for rid, t in tickets.items() if self._ticket_current(t, stopping=stopping)]

    def _finish_motion_ticket(self, ticket, reason):
        # Reset local state when the captured transport disappeared; identity by
        # generation still prevents an old task from releasing a newer owner.
        self._motion.finish(ticket, ticket.connection, reason)

    def _may_cleanup_motion(self, ticket):
        conn = self._motion_conn(ticket.robot_id)
        return ticket.connection is conn and (
            self._motion.matches(ticket, conn) or self.motion_status(ticket.robot_id).owner == "stopping")

    def _start_in_context(self, key, ids, operation, *, context=None):
        tickets = self._command_context(ids, context)
        version = self._motion.intent(key)

        async def enter():
            if (set(tickets) != set(ids) or self._motion.intent(key) != version
                    or not self.motion_context_current(tickets)):
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            return await operation(tickets, version)
        return self._submit(enter())

    def _submit_motion_stop(self, ids, operation, reason, *, go2=True):
        # Invalidate queued drives on the GUI thread, not when the backend eventually
        # gets CPU. No other drive can enter during the asynchronous stop sequence.
        tickets = {}
        for rid in dict.fromkeys(ids):
            robot = self._robots.get(rid)
            if robot and robot.status == STATUS_CONNECTED and robot.conn and (
                    robot.is_go2 if go2 else robot.is_g1):
                tickets[rid] = self._motion.transition(rid, robot.conn, "stopping", reason)

        async def stop():
            task = asyncio.current_task()
            self._pending_stop_tasks.add(task)
            try:
                valid = self._motion_targets(tickets, stopping=True)
                if valid:
                    await operation(valid, stop_context=tickets)
            finally:
                self._pending_stop_tasks.discard(task)
                for rid, ticket in tickets.items():
                    self._finish_motion_ticket(ticket, reason + " · " + _t("停止流程已结束，未验证物理停稳"))
        return self._submit(stop())

    def send_sport_cmd(self, robot_ids: List[str], api_id: int,
                       parameter: Optional[dict] = None):
        """向指定 Go2 机器人发送运动指令（每个 robot 独立 options 对象）。"""
        if self._rec_hook:
            self._rec_hook("sport", list(robot_ids), api_id=api_id)
        ids = list(dict.fromkeys(robot_ids))
        tickets = self._command_context(ids)
        # Capture order at the operator event, never at arrival on the async loop.
        # An explicit dance/action also supersedes an earlier automatic recovery.
        orders = {rid: self._motion.intent(("manual_sport", rid), revoke=True) for rid in tickets}
        self._submit(self._send_sport_cmd_async(
            ids, api_id, dict(parameter) if parameter else None, tickets=tickets, orders=orders))

    def send_sport_cmd_fire_and_forget(self, robot_ids: List[str], api_id: int,
                                       parameter: Optional[dict] = None, *, context=None):
        """
        发射后不管版 sport 指令，不等待机器人回复。
        专为编排播放设计：避免 publish_request_new 阻塞 18 秒等待舞蹈响应。
        """
        ids = list(robot_ids)
        self._submit(self._send_sport_cmd_ff_async(
            ids, api_id, dict(parameter) if parameter else None, tickets=self._command_context(ids, context)))

    def send_joystick(self, robot_ids: List[str],
                      lx: float, ly: float, rx: float, ry: float = 0.0, *, context=None):
        if self._rec_hook:
            self._rec_hook("joystick", list(robot_ids), lx=lx, ly=ly, rx=rx, ry=ry)
        ids = list(dict.fromkeys(robot_ids))
        origin = self._command_context(ids, context)
        tickets = {rid: t for rid in ids
                   if (t := self._motion.sample(rid, self._motion_conn(rid), origin)) is not None}
        self._submit(self._send_joystick_async(ids, lx, ly, rx, ry, tickets=tickets))

    def start_precision_move(self, robot_id: str, distance_m: float, angle_deg: float,
                             lateral_m: float = 0, speed_mps: Optional[float] = None, *, context=None) -> Future:
        """Rotate relative to the starting heading, then move the requested distance."""
        return self._start_in_context(("precision", robot_id), [robot_id],
            lambda tickets, version: self._run_precision_move(robot_id, distance_m, angle_deg, lateral_m,
                                                              speed_mps, expected=tickets, intent=version), context=context)

    def cancel_precision_move(self, robot_id: str) -> Future:
        cutoff = self._motion.intent(("precision", robot_id), revoke=True) - 1
        return self._submit(self._cancel_precision_move_async(robot_id, through=cutoff))

    def start_relative_position_hold(self, robot_ids: List[str], ground_markers: dict,
                                     reference_id: str, hold_id: str = "choreography", *, context=None) -> Future:
        """Hold Go2 robots at coarse ground-marked offsets while the reference moves."""
        ids, markers = tuple(robot_ids), dict(ground_markers)
        return self._start_in_context(("hold", hold_id), ids,
            lambda tickets, version: self._prepare_relative_position_hold(ids, markers, reference_id, hold_id,
                                                                          expected=tickets, intent=version), context=context)

    def cancel_relative_position_hold(self, hold_id: str = "choreography") -> Future:
        cutoff = self._motion.intent(("hold", hold_id), revoke=True) - 1
        return self._submit(self._stop_relative_position_hold_async(hold_id, through=cutoff))

    def start_manual_relative_position_hold(self, robot_ids, reference_id=None, *, formation=None,
                                            mcp_control=False, mcp_avoidance_grant=None):
        ids = tuple(dict.fromkeys(robot_ids))
        if formation is not None:
            formation = self._bind_formation(ids, formation)
        return self._start_in_context(("hold", "manual"), ids,
            lambda tickets, version: self._start_manual_relative_position_hold_async(
                list(ids), reference_id, expected=tickets, intent=version,
                formation=formation, mcp_control=mcp_control, mcp_avoidance_grant=mcp_avoidance_grant))

    def start_manual_formation(self, robot_ids, *, layout=None, straighten=False,
                               reference_id=None, disable_avoidance=False, column_start=None,
                               prompt_local=None):
        """Start or redirect the manual hold to a computer-defined formation.

        ``layout`` maps every selected robot to ``(forward_m, left_m, yaw_deg)``
        relative to the reference robot.  ``straighten`` keeps current relative
        positions and aligns every follower to the reference heading.
        ``disable_avoidance`` temporarily turns off verified-on Go2 avoidance
        for followers during this formation episode and restores it afterwards.
        ``column_start`` is the close-row pose previewed in the desktop editor.
        It cannot start a new hold or authorize an MCP maneuver.
        The desktop explicitly requests either an operator prompt (True)
        or verified avoidance (False). Neither grants permission by itself.
        With no desktop caller, preserve the existing automatic checks.
        """
        from formation_layout import normalize_slots

        ids = tuple(dict.fromkeys(robot_ids))
        if len(ids) < 2:
            raise ValueError(_t("自动摆正至少需要两台 Go2"))
        if (layout is None) == (not straighten):
            raise ValueError(_t("请选择队形排布或仅摆正方向"))
        calibration = self._manual_hold_calibration(ids)
        if calibration is None:
            raise RuntimeError(_t("请先校准当前选中的所有 Go2"))
        state = self._manual_hold_state
        active_hold = state is not None and tuple(state["robot_ids"]) == ids
        if column_start is not None and (not active_hold or len(ids) != 2 or straighten
                                         or disable_avoidance or state.get("mcp_control")
                                         or not isinstance(column_start, FormationSlot)):
            raise ValueError(_t("请在本机核对双机站位并重新预览换列路线。"))
        logger.info(
            "主界面队形请求 devices=%s reference=%s mode=%s layout=%r active_hold=%s",
            ids, reference_id, "straighten" if straighten else "layout", layout, active_hold)
        if active_hold:
            fixed_reference = state["reference_id"]
            if reference_id not in (None, fixed_reference):
                raise RuntimeError(_t("自动摆正沿用当前基准设备"))
            reference_id = fixed_reference
        elif ("manual" in self._relative_position_hold_start_tasks
              or "manual" in self._relative_position_hold_tasks):
            raise RuntimeError(_t("相对位置保持正在启动，请稍后再试"))
        if reference_id is not None and reference_id not in ids:
            raise ValueError(_t("基准设备不在选中的设备中"))
        reference_id = reference_id or (
            calibration[0] if calibration[0] in ids else ids[0])
        spec = {"mode": "straighten" if straighten else "layout", "disable_avoidance": bool(disable_avoidance)}
        if not straighten:
            slots = normalize_slots(ids, reference_id, layout)
            spec["slots"] = {rid: (slot.forward_m, slot.left_m, slot.yaw_deg) for rid, slot in slots.items()}
        if column_start is not None:
            spec["column_start"] = column_start
        if prompt_local:
            spec["prompt_local"] = True
        elif len(ids) == 2 and not disable_avoidance:
            # Never silently downgrade a verified desktop move to an
            # unconfirmed one after submission, even outside the close row.
            spec["require_avoidance"] = prompt_local is False or all(
                self.avoidance_state(rid).verified_on for rid in ids)
        if active_hold:
            logger.info("主界面队形请求沿用活动保持 reference=%s spec=%r", reference_id, spec)
            return self._submit(self._apply_manual_formation_async(state, self._bind_formation(ids, spec)))
        logger.info(
            "主界面队形请求无活动保持，启动新保持 reference=%s spec=%r",
            reference_id, spec)
        return self.start_manual_relative_position_hold(
            ids, reference_id, formation=spec)

    def _bind_formation(self, ids, spec):
        # Capture both specific and all-device cancellation before scheduling,
        # including while a new hold is waiting for its first pose samples.
        keys = (("formation", tuple(ids)), ("formation", None))
        return dict(spec, _versions=tuple((k, self._motion.intent(k)) for k in keys))

    def _formation_cancelled(self, spec):
        return any(self._motion.intent(k) != v for k, v in spec["_versions"])

    def cancel_manual_formation(self, robot_ids=None) -> Future:
        ids = None if robot_ids is None else tuple(dict.fromkeys(robot_ids))
        self._motion.intent(("formation", ids), revoke=True)
        return self._submit(self._cancel_manual_formation_async(ids))

    async def _cancel_manual_formation_async(self, robot_ids):
        state = self._manual_hold_state
        if state is None or (robot_ids is not None
                             and tuple(state["robot_ids"]) != robot_ids):
            logger.info(
                "主界面队形取消忽略 hold=%s requested_devices=%r current_devices=%r",
                None if state is None else state["hold_id"], robot_ids,
                None if state is None else state["robot_ids"])
            return
        if state.get("formation_spec") is None or not self._formation_cancelled(state["formation_spec"]):
            logger.info("主界面队形取消失败 hold=%s reason=no_active_formation",
                        state["hold_id"])
            return
        logger.info(
            "主界面队形取消 hold=%s revision=%r formation=%r",
            state["hold_id"], state.get("formation_revision"),
            state.get("formation_spec"))
        state["formation_spec"] = None
        state["formation_revision"] = state.get("formation_revision", 0) + 1
        state["formation_result"] = "cancelled"
        state["formation_rebase_pending"] = True
        self._stop_manual_hold_group(state)
        self.relative_position_status.emit(
            state["hold_id"], _t("已取消队形调整，将按当前站位保持。"))

    async def _apply_manual_formation_async(self, state, spec):
        if self._manual_hold_state is not state:
            logger.warning(
                "主界面队形应用失败 reason=hold_changed hold=%s spec=%r",
                state.get("hold_id"), spec)
            raise RuntimeError(_t("相对位置保持已停止"))
        self._check_hold_motion(state)
        if "_versions" not in spec:
            spec = self._bind_formation(state["robot_ids"], spec)
        if self._formation_cancelled(spec):
            raise RuntimeError(_t("控制任务已取消或连接已变化"))
        if state.get("mcp_control") and spec.get("disable_avoidance"):
            raise RuntimeError(_t("MCP 不能代为关闭设备避障。"))
        if spec.get("column_start") is not None or spec.get("prompt_local"):
            if (state.get("formation_spec") is not None or state.get("moving")
                    or state.get("input") or state.get("paused")):
                raise RuntimeError(_t("请先停止当前移动或队形调整。"))
            if spec.get("prompt_local") and not state.get("mcp_control"):
                self._check_hold_context(state, compact=True)
            else:
                self._check_hold_motion(state, compact=True)
        revision = state.get("formation_revision", 0) + 1
        state["formation_spec"] = spec
        state["formation_revision"] = revision
        state["formation_result"] = None
        state.pop("formation_error", None)
        state["input"] = None
        logger.info(
            "主界面队形已写入 hold=%s revision=%d mode=%s spec=%r",
            state["hold_id"], revision, spec.get("mode"), spec)
        self.relative_position_status.emit(
            state["hold_id"], _t("已收到队形排布，准备自动调整。"))
        return state["hold_id"]

    async def _start_manual_relative_position_hold_async(self, robot_ids, reference_id, *, expected=None, intent=None,
                                                         formation=None, mcp_control=False, mcp_avoidance_grant=None):
        calibration = self._manual_hold_calibration(robot_ids)
        if calibration is None:
            raise RuntimeError(_t("请先校准当前选中的所有 Go2"))
        calibrated_reference, transforms, _frames = calibration
        if reference_id is None:
            reference_id = calibrated_reference if calibrated_reference in robot_ids else robot_ids[0]
        return await self._prepare_relative_position_hold(
            robot_ids, transforms, reference_id, "manual", calibration=calibration,
            expected=expected, intent=intent, formation=formation, mcp_control=mcp_control,
            mcp_avoidance_grant=mcp_avoidance_grant)

    def update_manual_relative_position_input(self, robot_ids, lx, ly, rx, *, context=None):
        if self._rec_hook:
            self._rec_hook("joystick", list(robot_ids), lx=lx, ly=ly, rx=rx, ry=0.0)
        return self._submit(self._update_manual_hold_input(
            tuple(robot_ids), (lx, ly, rx), time.monotonic(), self._manual_hold_state, context))

    async def _update_manual_hold_input(self, robot_ids, axes, received, expected, context,
                                        *, distance_origin=None):
        if context is not None and (set(context) != set(robot_ids) or not self.motion_context_current(context)):
            return
        state = self._manual_hold_state
        if (state is None or state is not expected or tuple(state["robot_ids"]) != robot_ids
                or (state.get("last_input_at") is not None and received <= state["last_input_at"])):
            return
        state["last_input_at"] = received
        if "motion_tickets" in state and not self.motion_context_current(state["motion_tickets"]):
            return
        if state.get("stop_failed"):
            return False
        state.pop("distance_input", None)
        if any(axes) and all(math.isfinite(value) and abs(value) <= 1.0 for value in axes):
            state["input"] = (received, *axes)
            if distance_origin is not None and state.get("mcp_control"):
                state["distance_input"] = (state["input"], distance_origin)
        else:
            state["input"] = None
            return self._stop_manual_hold_group(state)

    def set_relative_position_hold_paused(self, hold_id: str, robot_id: str,
                                          paused: bool):
        session = self._hold_connections.get(hold_id)
        return self._submit(self._set_relative_position_hold_paused_async(
            hold_id, robot_id, paused, session))

    async def _set_relative_position_hold_paused_async(self, hold_id: str,
                                                       robot_id: str, paused: bool, session):
        if session is None or self._hold_connections.get(hold_id) is not session:
            return
        if (hold_id not in self._relative_position_hold_start_tasks
                and hold_id not in self._relative_position_hold_tasks):
            return
        paused_ids = self._relative_position_hold_paused.setdefault(hold_id, set())
        if paused:
            paused_ids.add(robot_id)
        else:
            paused_ids.discard(robot_id)

    def _add_shared_topic_callback(self, pub, topic: str, callback):
        key = (id(pub), topic)
        record = self._managed_topic_subscriptions.get(key)
        if record is not None:
            record["callbacks"].append(callback)
            return

        was_subscribed = topic in pub.subscriptions
        previous_callback = pub.subscriptions.get(topic)
        record = {
            "pub": pub,
            "callbacks": [callback],
            "previous_callback": previous_callback,
            "was_subscribed": was_subscribed,
            "dispatch": None,
        }

        def dispatch(message):
            if previous_callback is not None:
                try:
                    previous_callback(message)
                except Exception:
                    logger.exception("位姿订阅回调失败 [%s]", topic)
            for subscriber in tuple(record["callbacks"]):
                try:
                    subscriber(message)
                except Exception:
                    logger.exception("位姿订阅回调失败 [%s]", topic)

        record["dispatch"] = dispatch
        self._managed_topic_subscriptions[key] = record
        if was_subscribed:
            pub.subscriptions[topic] = dispatch
        else:
            pub.subscribe(topic, dispatch)

    def _remove_shared_topic_callback(self, pub, topic: str, callback):
        key = (id(pub), topic)
        record = self._managed_topic_subscriptions.get(key)
        if record is None:
            return
        try:
            record["callbacks"].remove(callback)
        except ValueError:
            return
        if record["callbacks"]:
            return

        if pub.subscriptions.get(topic) is record["dispatch"]:
            if record["was_subscribed"]:
                pub.subscriptions[topic] = record["previous_callback"]
            else:
                pub.subscriptions.pop(topic, None)
                if pub.channel.readyState == "open":
                    try:
                        pub.unsubscribe(topic)
                    except Exception:
                        logger.debug("取消位姿订阅失败 [%s]", topic, exc_info=True)
        self._managed_topic_subscriptions.pop(key, None)

    async def _stop_relative_position_holds_for_robot(self, robot_id: str, *, connection=None):
        stops = []
        for hold_id, group in self._relative_position_hold_robots.items():
            if robot_id in group and (connection is None or
                    self._hold_connections.get(hold_id, {}).get(robot_id) is connection):
                expected = (self._relative_position_hold_start_tasks.get(hold_id),
                            self._relative_position_hold_tasks.get(hold_id))
                stops.append(self._stop_relative_position_hold_async(hold_id, expected=expected))
        await asyncio.gather(*stops, return_exceptions=True)

    async def _stop_relative_position_hold_async(self, hold_id: str, *, expected=None, through=None):
        if through is not None and self._hold_intents.get(hold_id, math.inf) > through:
            return
        current_task = asyncio.current_task()
        if expected is None:
            expected = (self._relative_position_hold_start_tasks.get(hold_id),
                        self._relative_position_hold_tasks.get(hold_id))
        tasks = [
            task for task in expected
            if task and task is not current_task and not task.done()
        ]
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)

    async def _prepare_relative_position_hold(self, robot_ids: List[str], ground_markers: dict,
                                              reference_id: str, hold_id: str, *, calibration=None,
                                              expected=None, intent=None, formation=None, mcp_control=False,
                                              mcp_avoidance_grant=None):
        if (hold_id in self._relative_position_hold_start_tasks
                or hold_id in self._relative_position_hold_tasks):
            raise RuntimeError(_t("相对位置保持已在执行"))
        unique_ids = list(dict.fromkeys(robot_ids))
        if len(unique_ids) < 2 or reference_id not in unique_ids:
            raise ValueError(_t("相对位置保持至少需要两台设备和一个参考设备"))
        robots = []
        for robot_id in unique_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2:
                raise RuntimeError(_t("相对位置保持仅支持 Go2"))
            if robot.status != STATUS_CONNECTED or not robot.conn:
                raise RuntimeError(_t("相对位置保持需要所有设备已连接"))
            if robot_id not in ground_markers:
                raise ValueError(_t("缺少设备的地面标记"))
            robots.append(robot)

        logger.info(
            "主界面相对位置保持准备 hold=%s devices=%s reference=%s formation_mode=%s",
            hold_id, unique_ids, reference_id,
            None if formation is None else formation.get("mode"))
        from relative_position import ground_marker_values
        from lidar_mapping import parse_pose_message
        markers = {robot_id: ground_marker_values(ground_markers[robot_id])
                   for robot_id in unique_ids}
        # Prefer the robot's U-SLAM odometry because it is derived from the
        # LiDAR map.  The sport-mode state remains a compatible fallback for
        # firmware that does not publish either U-SLAM topic.
        pose_topics = (
            RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"],
            RTC_TOPIC["LIDAR_MAPPING_ODOM"],
            RTC_TOPIC["ROBOTODOM"],
            RTC_TOPIC["LF_SPORT_MOD_STATE"],
        )
        if calibration is not None:
            pose_topics = (RTC_TOPIC["ROBOTODOM"], *pose_topics[:2])
        queues = {robot_id: asyncio.Queue(maxsize=1) for robot_id in unique_ids}
        callbacks = {robot_id: {} for robot_id in unique_ids}
        initial_poses = {}
        latest_poses = {robot_id: None for robot_id in unique_ids}
        pose_times = {robot_id: 0.0 for robot_id in unique_ids}
        latest_by_topic = {robot_id: {} for robot_id in unique_ids}
        selected_topics = {}
        mcp_observer = {}
        pubs = {}
        loop = asyncio.get_running_loop()
        current_task = asyncio.current_task()

        # Reserve the hold before the first await.  This closes the race where a
        # second start or a disconnect arrives while waiting for telemetry.
        if intent is None:
            intent = self._motion.intent(("hold", hold_id))
        self._hold_intents[hold_id] = intent
        motion_tickets = {}
        inherited = calibration is None and self._inside_playback(expected)
        self._hold_connections[hold_id] = {r.id: r.conn for r in robots}
        self._relative_position_hold_start_tasks[hold_id] = current_task
        self._relative_position_hold_robots[hold_id] = tuple(unique_ids)
        self._relative_position_hold_paused[hold_id] = set()

        def make_callback(robot_id, topic):
            clock = LidarSourceClock()

            def update_pose(pose, now):
                # Receiving and processing can be separated by a busy event loop.
                # Never renew a stale sample when the callback queue catches up.
                previous = latest_by_topic[robot_id].get(topic)
                if previous is not None and now <= previous[0]:
                    return
                latest_by_topic[robot_id][topic] = (now, pose)
                # Before selecting a source, retain the newest sample from
                # every topic.  Afterward, lock each robot to one coordinate
                # source so a fallback cannot jump between odometry frames.
                if (robot_id in selected_topics
                        and selected_topics[robot_id] != topic):
                    return
                latest_poses[robot_id] = pose
                pose_times[robot_id] = now
                queue = queues[robot_id]
                if queue.full():
                    queue.get_nowait()
                queue.put_nowait(pose)
                # A brief excursion and return can both arrive between two
                # controller ticks. Preserve accepted frames for this hold only.
                active = self._manual_hold_state
                if (active is not None and active.get("latest_poses") is latest_poses
                        and (frames := active.get("review_frames")) is not None):
                    frames.append(dict(latest_poses))
                if (watch := mcp_observer.get("current")) is not None:
                    watch.record_pose(robot_id, pose, now)

            def on_pose(message):
                received = loop.time()
                try:
                    if topic == RTC_TOPIC["LF_SPORT_MOD_STATE"]:
                        pose = read_pose(message)
                    else:
                        parsed = parse_pose_message(message)
                        if parsed is None:
                            return
                        if calibration is not None:
                            payload = message.get("data", message)
                            header = payload.get("header", {})
                            frame = payload.get("frame_id") or (header or {}).get("frame_id")
                            # The native LiDAR pose and cloud streams share odom.
                            if not frame and topic == RTC_TOPIC["ROBOTODOM"]:
                                frame = "odom"
                            if str(frame or "").strip().lower() != calibration[2][robot_id]:
                                return
                            stamp = payload.get("stamp", (header or {}).get("stamp"))
                            if stamp is not None:
                                timing = clock.observe(
                                    frame_id=frame, source_frame_id=frame, stamp=stamp, pose=parsed,
                                    received=received, connection=self._hold_connections[hold_id][robot_id])
                                if timing is None:
                                    return
                                if timing.captured_monotonic is not None:
                                    received = timing.captured_monotonic
                        pose = (parsed[0], parsed[1], parsed[3])
                        if calibration is not None and topic == RTC_TOPIC["ROBOTODOM"]:
                            x, y, yaw = pose
                            # Convert the tracked LiDAR origin to the body origin.
                            pose = (x - _GO2_LIDAR_FORWARD_OFFSET_M * math.cos(yaw),
                                    y - _GO2_LIDAR_FORWARD_OFFSET_M * math.sin(yaw), yaw)
                except (AttributeError, KeyError, TypeError, ValueError, IndexError, OverflowError):
                    return
                loop.call_soon_threadsafe(update_pose, pose, received)
            return on_pose

        def on_step_sample(rid, source, message):
            # Separate channel, never a fallback for the calibrated pose.
            # Capture the observer at receipt so queued frames cannot bleed
            # into the following action.
            watch = mcp_observer.get("current")
            if watch is not None and isinstance(message, dict):
                # Keep the existing battery subscriber intact. Do not queue
                # full low-state messages (they also include all motors).
                data = message.get("data")
                if not isinstance(data, dict):
                    return
                keys = ("mode", "gait_type", "velocity", "foot_force", "stamp", "header")
                sample = {k: data[k] for k in keys if k in data}
                compact = dict(data=sample, topic=source, stamp=message.get("stamp"),
                               header=message.get("header"))
                bank = watch.low_state if source == RTC_TOPIC["LOW_STATE"] else watch.steps
                loop.call_soon_threadsafe(bank[rid].observe, compact, loop.time())

        try:
            for hold_id_existing, robot_ids_existing in self._relative_position_hold_robots.items():
                if hold_id_existing == hold_id:
                    continue
                if set(unique_ids) & set(robot_ids_existing):
                    raise RuntimeError(_t("设备已参与其他相对位置保持"))
            for robot in robots:
                if robot.id in self._precision_move_tasks:
                    raise RuntimeError(_t("设备正在执行精细移动"))
            claimed = expected if inherited else self._motion.claim(
                expected if expected is not None else self.capture_motion_context(unique_ids),
                self._motion_conn, "formation" if calibration is not None else "choreography",
                _t("正在等候位姿"))
            if not claimed or not self.motion_context_current(claimed):
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            motion_tickets = claimed
            for robot in robots:
                pub = robot.conn.datachannel.pub_sub
                pubs[robot.id] = pub
                if pub.channel.readyState != "open":
                    raise RuntimeError(_t("无法订阅相对位置位姿"))
                for topic in pose_topics:
                    callback = make_callback(robot.id, topic)
                    callbacks[robot.id][topic] = callback
                    self._add_shared_topic_callback(pub, topic, callback)
                if mcp_control and calibration is not None:
                    for topic in (RTC_TOPIC["LF_SPORT_MOD_STATE"], RTC_TOPIC["LOW_STATE"]):
                        callback = partial(on_step_sample, robot.id, topic)
                        try:
                            self._add_shared_topic_callback(pub, topic, callback)
                        except Exception:
                            self._remove_shared_topic_callback(pub, topic, callback)
                            logger.info("未取得 Go2 步态订阅 %s，保留雷达位姿观测", topic)
                        else:
                            callbacks[robot.id][topic] = callback

            pose_tasks = {
                robot_id: asyncio.create_task(queues[robot_id].get())
                for robot_id in unique_ids
            }
            try:
                _done, pending = await asyncio.wait(
                    pose_tasks.values(), timeout=2.5,
                    return_when=asyncio.ALL_COMPLETED,
                )
                if pending:
                    raise RuntimeError(_t("相对位置保持缺少位姿反馈"))
                first_poses = [pose_tasks[robot_id].result() for robot_id in unique_ids]
            except BaseException:
                for task in pose_tasks.values():
                    if not task.done():
                        task.cancel()
                await asyncio.gather(*pose_tasks.values(), return_exceptions=True)
                raise
            # Allow each robot's preferred pose stream to arrive before
            # fixing the odometry source for this session.
            await asyncio.sleep(0.15)
            now = loop.time()
            if (self._motion.intent(("hold", hold_id)) != intent or
                    not self.motion_context_current(motion_tickets)):
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            if calibration is not None and self._manual_hold_calibration(unique_ids) is not calibration:
                raise RuntimeError(_t("请先校准当前选中的所有 Go2"))
            for robot_id, fallback_pose in zip(unique_ids, first_poses):
                candidates = {
                    topic: sample
                    for topic, sample in latest_by_topic[robot_id].items()
                    if now - sample[0] <= _PRECISION_TELEMETRY_TIMEOUT
                }
                if calibration is not None and not candidates:
                    raise RuntimeError(_t("相对位置保持缺少位姿反馈"))
                selected = min(
                    candidates,
                    key=pose_topics.index,
                    default=RTC_TOPIC["LF_SPORT_MOD_STATE"],
                )
                selected_topics[robot_id] = selected
                if selected in candidates:
                    stamp, selected_pose = candidates[selected]
                    latest_poses[robot_id] = selected_pose
                    pose_times[robot_id] = stamp
                else:
                    latest_poses[robot_id] = fallback_pose
                initial_poses[robot_id] = latest_poses[robot_id]
            state = {
                "robot_ids": unique_ids,
                "robots": robots,
                "markers": markers,
                "reference_id": reference_id,
                "initial_poses": initial_poses,
                "latest_poses": latest_poses,
                "pose_times": pose_times,
                "callbacks": callbacks,
                "topics": pose_topics,
                "selected_topics": selected_topics,
                "pubs": pubs,
                "paused": self._relative_position_hold_paused[hold_id],
                "calibration": calibration,
                "motion_tickets": motion_tickets,
                "inherited_playback": inherited,
                "intent": intent,
                "hold_id": hold_id,
                "formation_spec": formation,
                "mcp_control": mcp_control,
                "mcp_avoidance_grant": mcp_avoidance_grant if mcp_control else None,
                "mcp_observer": mcp_observer,
                "formation_revision": 0,
                "formation_result": None,
                "formation_avoidance_disabled": set(),
            }
            if calibration is not None:
                state.update(input=None, moving=False, stop_failed=False,
                             drive_packets=dict.fromkeys(unique_ids, 0),
                             formation_packets=dict.fromkeys(unique_ids, 0))
                self._manual_hold_state = state
            task = asyncio.create_task(self._run_relative_position_hold(hold_id, state))
            self._relative_position_hold_tasks[hold_id] = task
            for rid, ticket in motion_tickets.items():
                self._motion.note(ticket, self._motion_conn(rid),
                                  "formation" if calibration is not None else "choreography", "")
            self._relative_position_hold_start_tasks.pop(hold_id, None)
            localized_ids = [
                robot_id for robot_id, topic in selected_topics.items()
                if topic != RTC_TOPIC["LF_SPORT_MOD_STATE"]
            ]
            if localized_ids:
                source_message = _t(
                    "已收到位姿，正在使用 {lidar} 台设备的雷达定位数据保持相对位置。",
                    lidar=len(localized_ids),
                )
            else:
                source_message = _t(
                    "未收到可用雷达定位数据，正在使用运动状态里程计保持相对位置。")
            self.relative_position_status.emit(hold_id, source_message)
            return hold_id
        except BaseException:
            for robot in robots:
                pub = pubs.get(robot.id)
                if pub is None:
                    continue
                for topic, callback in callbacks.get(robot.id, {}).items():
                    self._remove_shared_topic_callback(pub, topic, callback)
            if not inherited:
                for ticket in motion_tickets.values():
                    self._finish_motion_ticket(ticket, _t("启动未完成"))
            if self._relative_position_hold_start_tasks.get(hold_id) is current_task:
                self._relative_position_hold_start_tasks.pop(hold_id, None)
                self._relative_position_hold_robots.pop(hold_id, None)
                self._relative_position_hold_paused.pop(hold_id, None)
                self._hold_connections.pop(hold_id, None)
                self._hold_intents.pop(hold_id, None)
            raise

    async def _run_relative_position_hold(self, hold_id: str, state: dict):
        from relative_position import estimate_ground_pose, formation_target_pose, formation_velocity

        correcting = set()
        end_reason = _t("保持任务已结束")
        try:
            if state["calibration"] is not None:
                await self._run_manual_relative_position_hold(state)
                return
            while True:
                await asyncio.sleep(0.08)
                now = asyncio.get_running_loop().time()
                if (self._motion.intent(("hold", hold_id)) != state["intent"] or
                        not self.motion_context_current(state["motion_tickets"])):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))
                if any(now - state["pose_times"][robot_id] > _PRECISION_TELEMETRY_TIMEOUT
                       for robot_id in state["robot_ids"]):
                    raise RuntimeError(_t("相对位置保持缺少位姿反馈"))
                reference_id = state["reference_id"]
                reference_pose = estimate_ground_pose(
                    state["markers"][reference_id],
                    state["initial_poses"][reference_id],
                    state["latest_poses"][reference_id],
                )
                for robot in state["robots"]:
                    if robot.id == reference_id:
                        continue
                    if (self._robots.get(robot.id) is not robot
                            or robot.status != STATUS_CONNECTED
                            or not robot.conn
                            or robot.conn.datachannel.pub_sub.channel.readyState != "open"):
                        raise RuntimeError(_t("相对位置保持设备连接已变化"))
                    current_pose = estimate_ground_pose(
                        state["markers"][robot.id], state["initial_poses"][robot.id],
                        state["latest_poses"][robot.id],
                    )
                    target_pose = formation_target_pose(
                        reference_pose, state["markers"][reference_id],
                        state["markers"][robot.id],
                    )
                    command = formation_velocity(current_pose, target_pose)
                    pub = robot.conn.datachannel.pub_sub
                    if robot.id in state.get("paused", set()):
                        if robot.id in correcting:
                            self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
                            correcting.discard(robot.id)
                        continue
                    if command == (0.0, 0.0, 0.0):
                        if robot.id in correcting:
                            self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
                            correcting.discard(robot.id)
                    else:
                        if not self._motion.dispatch(self._group_dispatch_set(state["motion_tickets"]), self._motion_conn, lambda:
                                self._send_precision_command(pub, SPORT_CMD["Move"],
                                                             dict(zip(("x", "y", "z"), command))),
                                intent=(("hold", hold_id), state["intent"])):
                            raise RuntimeError(_t("控制任务已取消或连接已变化"))
                        correcting.add(robot.id)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            end_reason = str(exc)
            formation = state.get("formation_spec")
            state["hold_error"] = end_reason
            if formation is not None:
                state["formation_spec"] = None
                state["formation_result"] = "failed"
                state["formation_error"] = end_reason
            logger.warning(
                "相对位置保持停止 [%s]: %s devices=%s reference=%s formation=%s "
                "formation_revision=%r formation_result=%r",
                hold_id, exc, state.get("robot_ids"), state.get("reference_id"),
                formation, state.get("formation_revision"), state.get("formation_result"))
            self.relative_position_failed.emit(hold_id, str(exc))
            self.relative_position_status.emit(
                hold_id, _t("相对位置保持已停止：{error}", error=str(exc)))
        finally:
            if self._manual_hold_state is state:
                self._stop_manual_hold_group(state)
            disabled_avoidance = set(state.get("formation_avoidance_disabled") or ())
            if disabled_avoidance:
                try:
                    restored = await self._set_formation_avoidance(tuple(disabled_avoidance), True)
                    logger.info(
                        "主界面保持结束恢复 Go2 避障 hold=%s restored=%r failed=%r",
                        hold_id, sorted(restored),
                        sorted(disabled_avoidance - restored))
                except Exception:
                    logger.exception("主界面保持结束恢复 Go2 避障异常 hold=%s", hold_id)
                state["formation_avoidance_disabled"] = set()
            auto_task = state.get("auto_correction_task")
            if auto_task is not None:
                if not auto_task.done():
                    auto_task.cancel()
                await asyncio.gather(auto_task, return_exceptions=True)
                state["auto_correction_task"] = None
            owned = self._relative_position_hold_tasks.get(hold_id) is asyncio.current_task()
            if self._manual_hold_state is state:
                self._manual_hold_state = None
            if owned:
                self._relative_position_hold_tasks.pop(hold_id, None)
                self._relative_position_hold_robots.pop(hold_id, None)
                self._relative_position_hold_paused.pop(hold_id, None)
                self._hold_connections.pop(hold_id, None)
                self._hold_intents.pop(hold_id, None)
            for robot in state["robots"]:
                pub = state["pubs"].get(robot.id)
                if pub is None:
                    continue
                for topic, callback in state["callbacks"].get(robot.id, {}).items():
                    self._remove_shared_topic_callback(pub, topic, callback)
                if (owned and robot.id in correcting and pub.channel.readyState == "open"
                        and self._may_cleanup_motion(state["motion_tickets"][robot.id])):
                    try:
                        self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
                    except Exception:
                        pass
            if owned:
                if not state["inherited_playback"]:
                    for ticket in state["motion_tickets"].values():
                        self._finish_motion_ticket(ticket, end_reason)
                self.relative_position_status.emit(hold_id, _t("相对位置保持已停止"))

    def _stop_manual_hold_group(self, state):
        if not state["moving"]:
            return not state.get("stop_failed")
        state["moving"] = False
        released_at = time.monotonic()
        submitted = True
        for rid, pub in state["pubs"].items():
            ticket = state["motion_tickets"][rid]
            if pub.channel.readyState != "open" or not self._may_cleanup_motion(ticket):
                submitted = False
                continue
            try:
                receipt = pub.publish_without_callback(
                    RTC_TOPIC["WIRELESS_CONTROLLER"],
                    {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0})
                if receipt is False:
                    submitted = False
            except Exception:
                logger.debug("多机摇杆归零失败", exc_info=True)
                submitted = False
            # Still attempt the independent brake after a failed neutral packet.
            if pub.channel.readyState != "open" or not self._may_cleanup_motion(ticket):
                submitted = False
                continue
            try:
                receipt = self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
                if receipt is False or pub.channel.readyState != "open":
                    submitted = False
            except Exception:
                logger.debug("多机停止指令发送失败", exc_info=True)
                submitted = False
        if not submitted:
            state["stop_failed"] = True
            state["hold_error"] = _t("停车指令未完整提交，请现场确认设备状态。")
        if (watch := state.get("mcp_observer", {}).get("current")) is not None:
            watch.record_release(released_at, submitted)
        return submitted

    def _auto_correction_allowed(self, state):
        """Whether an idle, still-calibrated hold may consume passive LiDAR data."""
        if (self._manual_hold_state is not state or state.get("paused") or state.get("pose_gap")
                or state.get("formation_spec") is not None):
            return False
        control = state.get("input")
        if control is not None and time.monotonic() - control[0] <= 0.35:
            return False
        if len(state["robot_ids"]) == 2:
            # At short range, do not turn a background map correction into
            # a new lateral error on the next joystick sample.
            slots = self.manual_relative_slots(state["robot_ids"])
            if not slots or any(math.hypot(s.forward_m, s.left_m) < DEFAULT_SPACING_M
                                for rid, s in slots.items() if rid != state["reference_id"]):
                return False
        return (
            self.motion_context_current(state["motion_tickets"])
            and self._manual_hold_calibration(state["robot_ids"]) is state["calibration"]
            and all(pub.channel.readyState == "open" for pub in state["pubs"].values())
        )

    def _auto_correction_streams_free(self, ids):
        return not any(
            rid in self._lidar_sessions or rid in self._lidar_starting
            or rid in self._lidar_stopping or rid in self._lidar_capture_requests
            for rid in ids
        )

    def _finish_auto_fit(self, worker):
        self._auto_fit_workers.discard(worker)
        if not worker.cancelled():
            worker.exception()  # Consume errors even when the requesting hold was cancelled.

    @staticmethod
    def _auto_correction_poses_stable(previous, current, ids):
        if previous is None:
            return False
        for rid in ids:
            old, new = previous.get(rid), current.get(rid)
            if old is None or new is None:
                return False
            if math.dist(old[:2], new[:2]) > 0.02:
                return False
            if abs(math.remainder(new[2] - old[2], math.tau)) > math.radians(1.5):
                return False
        return True

    async def _auto_correct_relative_position(self, state):
        """Refresh the hold calibration from passive, stationary LiDAR scans.

        The formation offsets established when the hold started are deliberately
        kept.  Correcting the odom-to-reference transforms makes the hold loop
        pull the robots back toward that original formation instead of silently
        accepting obstacle-avoidance drift.  Ambiguous, weak, implausibly large,
        or body-overlapping corrections are discarded.
        """
        from lidar_mapping import (
            PointCloudMap, compose_planar_pose, estimate_planar_preview, transform_points,
        )

        ids = state["robot_ids"]
        calibration = state["calibration"]
        # Keep the saved map origin fixed even if the operator picks another
        # leader. A subset may not include the original calibration reference.
        leader = calibration[0] if calibration[0] in ids else state["reference_id"]
        leader_to_map = calibration[1][leader]
        frames = calibration[2]
        loop = asyncio.get_running_loop()
        start_poses = dict(state["latest_poses"])
        pending = state.pop("pending_cloud_fit", {})

        def still_valid():
            now = loop.time()
            return (self._auto_correction_allowed(state)
                    and self._auto_correction_poses_stable(start_poses, state["latest_poses"], ids)
                    and all(now - state["pose_times"][rid] <= _PRECISION_TELEMETRY_TIMEOUT
                            for rid in ids))

        clouds = {rid: PointCloudMap.full_resolution() for rid in ids}
        centers = {rid: None for rid in ids}
        counts = {rid: 0 for rid in ids}

        def body_shift(rid, old, new):
            # Both transforms map the same odometry sample into the reference
            # frame. Their translation parameters alone compare odom origins.
            center = [centers[rid]]
            return math.dist(transform_points(center, old)[0, :2],
                             transform_points(center, new)[0, :2])

        def callback_for(rid):
            expected_frame = str(frames.get(rid, "")).strip().lower()

            def on_cloud(points, metadata):
                if not still_valid():
                    return
                frame_id = str(getattr(metadata, "frame_id", "") or "").strip().lower()
                if frame_id != expected_frame or points is None or not len(points):
                    return
                try:
                    clouds[rid].add_frame(points)
                except Exception:
                    logger.debug("自动修正忽略不可用点云帧 [%s]", rid, exc_info=True)
                    return
                center = getattr(metadata, "robot_center", None)
                try:
                    center = tuple(float(value) for value in (center or ()))[:3]
                except (TypeError, ValueError):
                    center = ()
                if len(center) == 3 and all(math.isfinite(value) for value in center):
                    centers[rid] = center
                counts[rid] += 1

            return on_cloud

        try:
            for rid in ids:
                callback = callback_for(rid)
                if not still_valid():
                    return
                await self._attach_lidar_preview(rid, callback)
                try:
                    # A pair of simultaneous voxel streams can starve the
                    # pose callbacks on the same WebRTC transport.
                    deadline = loop.time() + _AUTO_CORRECTION_CAPTURE_S
                    while (counts[rid] < _AUTO_CORRECTION_MIN_FRAMES
                           or centers[rid] is None
                           or clouds[rid].point_count < _AUTO_CORRECTION_MIN_POINTS):
                        if loop.time() >= deadline or not still_valid():
                            return
                        await asyncio.sleep(0.05)
                finally:
                    await self._detach_lidar_preview(rid, callback)
            if not still_valid():
                return
            recent = {rid: clouds[rid].recent_points() for rid in ids}
            updates = {}
            observations = {}
            for rid in ids:
                if rid == leader:
                    continue
                # Joystick input can cancel the capture but cannot stop a
                # running solver thread. Keep it visible to the next layout
                # without delaying manual control, cancellation or braking.
                worker = asyncio.create_task(asyncio.to_thread(
                    estimate_planar_preview,
                    robot_centers=(centers[rid], centers[leader]),
                    recent_points=(recent[rid], recent[leader]),
                ))
                self._auto_fit_workers.add(worker)
                worker.add_done_callback(self._finish_auto_fit)
                preview = await asyncio.shield(worker)
                if not still_valid():
                    return
                if preview.provisional or not preview.poses:
                    logger.info(
                        "主界面相对位置自动修正跳过 reference=%s device=%s provisional=%s candidates=%d",
                        leader, rid, preview.provisional, len(preview.poses))
                    return
                previous = calibration[1].get(rid)
                if previous is None:
                    return
                plausible = []
                for candidate in preview.poses:
                    separation = math.dist(
                        transform_points([centers[rid]], candidate)[0][:2],
                        centers[leader][:2])
                    if separation < _AUTO_CORRECTION_MIN_SEPARATION_M:
                        continue
                    in_map = compose_planar_pose(leader_to_map, candidate)
                    shift = body_shift(rid, previous, in_map)
                    yaw_shift = abs(math.remainder(in_map[3] - previous[3], math.tau))
                    if (shift > _AUTO_CORRECTION_MAX_SHIFT_M
                            or yaw_shift > _AUTO_CORRECTION_MAX_YAW_RAD):
                        continue
                    plausible.append((candidate, in_map))
                if len(plausible) != 1:
                    logger.info(
                        "主界面相对位置自动修正跳过 reference=%s device=%s provisional=%s "
                        "candidates=%d plausible_near_calibration=%d",
                        leader, rid, preview.provisional, len(preview.poses), len(plausible))
                    return
                pose, updates[rid] = plausible[0]
                if preview.reason == "recent_structure":
                    # Compare consecutive measurements in the leader's body
                    # frame, not drifting odometry coordinates.
                    x, y, _ = transform_points([centers[rid]], pose)[0] - centers[leader]
                    yaw = start_poses[leader][2]
                    c, s = math.cos(yaw), math.sin(yaw)
                    observations[rid] = (
                        c*x + s*y, -s*x + c*y,
                        math.remainder(start_poses[rid][2] + pose[3] - yaw, math.tau))
                if len(preview.poses) > 1:
                    logger.info(
                        "主界面相对位置自动修正按当前标定消歧 reference=%s device=%s "
                        "candidates=%d selected=%r",
                        leader, rid, len(preview.poses), pose)
            if not still_valid():
                return
            if observations and any(
                    rid not in pending
                    or math.dist(pending[rid][:2], obs[:2]) > .03
                    or abs(math.remainder(pending[rid][2] - obs[2], math.tau)) > math.radians(1.5)
                    for rid, obs in observations.items()):
                state["pending_cloud_fit"] = observations
                logger.info("主界面新增点云等待独立复核 reference=%s slots=%s", leader, observations)
                return
            changes = {}
            maximum_shift = 0.0
            maximum_yaw = 0.0
            with self._lock:
                if self._ground_alignment is not calibration:
                    return
                for rid, pose in updates.items():
                    old = calibration[1].get(rid)
                    if old is None:
                        return
                    shift = body_shift(rid, old, pose)
                    yaw_shift = abs(math.remainder(pose[3] - old[3], math.tau))
                    if (shift > _AUTO_CORRECTION_MAX_SHIFT_M
                            or yaw_shift > _AUTO_CORRECTION_MAX_YAW_RAD):
                        logger.info(
                            "主界面相对位置自动修正拒绝 reference=%s device=%s "
                            "shift_m=%.3f yaw_deg=%.2f",
                            leader, rid, shift, math.degrees(yaw_shift))
                        return
                    maximum_shift = max(maximum_shift, shift)
                    maximum_yaw = max(maximum_yaw, yaw_shift)
                    if (shift >= _AUTO_CORRECTION_MIN_SHIFT_M
                            or yaw_shift >= _AUTO_CORRECTION_MIN_YAW_RAD):
                        changes[rid] = (
                            float(pose[0]), float(pose[1]), float(pose[2]),
                            math.remainder(float(pose[3]), math.tau))
                if not changes:
                    logger.info("主界面相对位置自动修正无需更新 reference=%s", leader)
                    return
                for rid, pose in changes.items():
                    calibration[1][rid] = pose
            logger.info(
                "主界面相对位置自动修正应用 reference=%s devices=%r",
                leader, sorted(changes))
            self.relative_position_status.emit(
                state["hold_id"],
                _t("已用当前点云自动修正相对位置（最大平移 {shift:.0f} cm、偏航 {yaw:.1f}°）。",
                   shift=maximum_shift * 100, yaw=math.degrees(maximum_yaw)))
        except asyncio.CancelledError:
            raise
        except Exception:
            logger.warning("主界面相对位置自动修正失败", exc_info=True)

    async def _run_manual_relative_position_hold(self, state):
        from relative_position import (
            estimate_ground_pose, formation_drive_velocity, formation_safe_target,
            formation_target_pose, formation_velocity, pair_translation_velocities,
        )

        ids = state["robot_ids"]
        leader = state["reference_id"]
        remote = state.get("mcp_control", False)
        # Only the desktop joystick can drive a held pair without a verified
        # avoidance read-back. Keep the close-range pose and posture checks.
        check_drive = self._check_hold_motion if remote else self._check_hold_context
        settled_yaw = _MCP_ALIGN_YAW_TOLERANCE_RAD if remote else _FORMATION_ALIGN_YAW_TOLERANCE_RAD
        review_timeout = 2.0
        pubs = state["pubs"]
        calibration = state["calibration"]

        def map_poses(odometry):
            return {
                rid: estimate_ground_pose(calibration[1][rid], (0, 0, 0), odometry[rid])
                for rid in ids
            }

        def publish_drive(rid, payload, spec=None):
            # The SDK normally returns None, even when a closed channel drops
            # the packet. Count local submissions only, never device ACKs.
            if spec is not None and self._formation_cancelled(spec):
                return  # cancellation may arrive after the tick but before dispatch
            pub = pubs[rid]
            if pub.channel.readyState != "open":
                raise RuntimeError(_t("相对位置保持设备连接已变化"))
            receipt = pub.publish_without_callback(RTC_TOPIC["WIRELESS_CONTROLLER"], payload)
            if receipt is False or pub.channel.readyState != "open":
                raise RuntimeError(_t("保持移动指令未能提交，已停止整组移动。"))
            if any(payload[k] for k in ("lx", "ly", "rx")):
                state["drive_packets" if spec is None else "formation_packets"][rid] += 1
                if (watch := state.get("mcp_observer", {}).get("current")) is not None:
                    watch.record_stick(rid, payload)

        async def set_formation_avoidance(disabled):
            active = set(state.get("formation_avoidance_disabled") or ())
            if disabled:
                if active:
                    return
                changed = await self._set_formation_avoidance(
                    [rid for rid in ids if rid != leader], False, changed_only=True)
                state["formation_avoidance_disabled"] = set(changed)
                logger.info(
                    "主界面队形临时关闭 Go2 避障 reference=%s disabled=%r",
                    leader, sorted(changed))
            elif active:
                matched = await self._set_formation_avoidance(tuple(active), True)
                remaining = active - matched
                state["formation_avoidance_disabled"] = set()
                logger.info(
                    "主界面队形恢复 Go2 避障 reference=%s restored=%r failed=%r",
                    leader, sorted(matched), sorted(remaining))

        def check_brake(poses, distance, yaw, in_tolerance):
            drift = max(math.dist(poses[r][:2], settling["poses"][r][:2]) for r in ids)
            yaw_drift = max(abs(math.remainder(poses[r][2] - settling["poses"][r][2], math.tau))
                            for r in ids)
            if (not in_tolerance or drift > _FORMATION_SETTLE_DRIFT_M
                    or yaw_drift > _FORMATION_SETTLE_DRIFT_RAD):
                logger.warning(
                    "队形停车复核未通过 mode=%s elapsed_s=%.3f in_tolerance=%s "
                    "distance_error_cm=%.2f yaw_error_deg=%.2f drift_cm=%.2f yaw_drift_deg=%.2f",
                    formation.get("mode"), loop.time() - settling["stopped"], in_tolerance,
                    distance * 100, math.degrees(yaw), drift * 100, math.degrees(yaw_drift))
                raise RuntimeError(_t("停车后队形仍有变化，请核对实际站位。"))
            anchor = settling.get("quiet")
            if anchor and any(
                    math.dist(poses[r][:2], anchor[r][:2]) > .003 or
                    abs(math.remainder(poses[r][2] - anchor[r][2], math.tau)) > math.radians(.35)
                    for r in ids):
                settling.pop("quiet")
                settling.pop("first", None)

        def check_local_context():
            self._check_hold_context(state, compact=True)
            if (remote or len(ids) != 2 or state.get("paused")
                    or state.get("input") is not None or state.get("formation_spec") is not formation
                    or state["formation_revision"] != formation_revision
                    or self._formation_cancelled(formation)):
                raise RuntimeError(_t("控制任务已取消或连接已变化"))
            if local_request is not None:
                for rid, snapshot in zip(ids, local_request.avoidance):
                    live = self.avoidance_state(rid)
                    # With no SDK read-back session, avoidance_state creates
                    # a new "unknown" value. The motion tickets still bind
                    # the transport. A new real read invalidates the request.
                    if live is not snapshot and (snapshot.connection_epoch is not None or live != snapshot):
                        raise RuntimeError(_t("避障状态已变化，本次调整确认已失效。"))

        def local_at_target(current, target):
            # Widening to a regular row must actually cross 80 cm. The 5 cm
            # tolerance cannot consume that boundary, even between ticks.
            if not straighten and math.hypot(*current[:2]) < DEFAULT_SPACING_M <= math.hypot(*target[:2]):
                return False
            if column_plan is not None:
                return False
            geometry_ok = (compact_path_ok((0., 0., 0.), current, target) if compact_layout else
                           math.hypot(*current[:2]) >= DEFAULT_SPACING_M)
            return (geometry_ok and (straighten or math.dist(current[:2], target[:2]) <= settled_distance)
                    and abs(math.remainder(current[2] - target[2], math.tau)) <= settled_yaw)

        def check_layout_motion(*, dispatch=False):
            if review_only or local_request is not None:
                check_local_context()
                if dispatch and (review_only or not local_request.decision.done()
                                 or local_request.decision.result() is not True):
                    raise RuntimeError(_t("站位复核未通过，未发送移动指令。"))
            else:
                self._check_hold_motion(state, compact=compact_layout or column_plan is not None
                                        or formation.get("require_avoidance", False))

        def buffered_poses():
            frames = state["review_frames"]
            if len(frames) == frames.maxlen:
                raise RuntimeError(_t("队形位姿过期或不同步，已停止整组移动。"))
            while frames:
                yield map_poses(frames.popleft())

        async def confirm_local_adjustment():
            # Keep the group stationary while the Qt operator reviews exactly
            # this revision. No checkbox, saved setting or subsequent retry can
            # consume the answer. The event loop remains available for stops.
            decision = local_request.decision
            until = loop.time() + _LOCAL_CONFIRMATION_S
            accepted_at = None
            previous = dict(state["pose_times"])
            logger.info("本机自动调整等待单次确认 revision=%s request=%r", formation_revision, local_request)
            self.relative_position_status.emit(
                state["hold_id"], _t("等待本机确认本次自动调整，{seconds:g} 秒未确认将取消。", seconds=_LOCAL_CONFIRMATION_S))
            state["pending_local_adjustment"] = local_request
            try:
                self.local_adjustment_requested.emit(local_request)
                while True:
                    if (state.get("formation_spec") is not formation or self._formation_cancelled(formation)
                            or state.get("input") is not None):
                        return False
                    check_local_context()
                    stamps = check_review_samples(previous)
                    for poses in buffered_poses():
                        if any(math.dist(p[:2], poses_now[r][:2]) > _FORMATION_SETTLE_DRIFT_M
                               or abs(math.remainder(p[2] - poses_now[r][2], math.tau))
                               > _FORMATION_SETTLE_DRIFT_RAD for r, p in poses.items()):
                            raise RuntimeError(_t("确认期间站位已变化，请重新核对队形。"))
                    if loop.time() >= until:
                        return False
                    if decision.done():
                        if decision.cancelled() or decision.result() is not True:
                            return False
                        if accepted_at is None:
                            accepted_at = loop.time()
                        elif min(stamps.values()) > accepted_at:
                            return True
                    await asyncio.sleep(_FORMATION_JOYSTICK_INTERVAL_S)
            finally:
                state.pop("pending_local_adjustment", None)
                decision.cancel()

        def check_local_frame(poses):
            current = slot_pose(relative_slot(poses[leader], poses[wing]))
            target = active_formation_slots[wing]
            if compact_layout and not compact_path_ok((0., 0., 0.), current, target):
                raise RuntimeError(_t("近距横排间距、朝向或所在侧不符，已停止整组移动。"))
            if not compact_layout and math.hypot(*current[:2]) < DEFAULT_SPACING_M:
                raise RuntimeError(_t("自动调整时中心距不足 80 cm，已停止整组移动。"))
            distance = 0. if straighten else math.dist(current[:2], target[:2])
            yaw = abs(math.remainder(current[2] - target[2], math.tau))
            if local_request is not None:
                # Keep the leader fixed. A compact row must stay on the
                # confirmed segment. A regular layout may orbit the leader.
                if compact_layout and (segment_distance(current, slot_pose(local_request.current), target)
                                       > _COLUMN_TRACK_TOLERANCE_M or yaw > math.radians(ROW_YAW_LIMIT_DEG)):
                    raise RuntimeError(_t("站位变化超出本次调整范围，已停止整组移动。"))
                for rid in ids:
                    start = formation_start_poses[rid]
                    fixed = rid == leader or straighten
                    turn_limit = settled_yaw if rid == leader else math.radians(
                        ROW_YAW_LIMIT_DEG if compact_layout else local_request.turn_deg + 3.)
                    if ((fixed and math.dist(poses[rid][:2], start[:2]) > _FORMATION_ALIGN_POSITION_TOLERANCE_M)
                            or abs(math.remainder(poses[rid][2] - start[2], math.tau)) > turn_limit):
                        raise RuntimeError(_t("站位变化超出本次调整范围，已停止整组移动。"))
            if settling is not None:
                check_brake(poses, distance, yaw, local_at_target(current, target))

        def check_column_frame(poses):
            fixed = formation_start_poses[leader]
            reference = poses[leader]
            measured = relative_slot(reference, poses[wing])
            if (math.dist(reference[:2], fixed[:2]) > _FORMATION_ALIGN_POSITION_TOLERANCE_M
                    or abs(math.remainder(reference[2] - fixed[2], math.tau)) > settled_yaw
                    or abs(measured.yaw_deg) > ROW_YAW_LIMIT_DEG):
                raise RuntimeError(_t("换列时基准、朝向或控制状态变化，已停止整组移动。"))
            point = slot_pose(measured)
            start = slot_pose(column_plan.path[column_index - 1])
            goal = slot_pose(column_plan.path[column_index])
            if compact_layout:
                if not compact_path_ok((0., 0., 0.), point, goal):
                    raise RuntimeError(_t("近距横排间距、朝向或所在侧不符，已停止整组移动。"))
                if abs(point[1]) < abs(start[1]) - .02:
                    raise RuntimeError(_t("外移时两机反而靠近，已停止换列。"))
                if abs(point[0] - goal[0]) > settled_distance or abs(point[2] - goal[2]) > settled_yaw:
                    raise RuntimeError(_t("外移时前后偏差或朝向超限，已停止整组移动。"))
            elif math.hypot(*point[:2]) < DEFAULT_SPACING_M:
                raise RuntimeError(_t("绕行时中心距不足 80 cm，已停止换列。"))
            if segment_distance(point, start, goal) > _COLUMN_TRACK_TOLERANCE_M:
                raise RuntimeError(_t("跟随机偏离预览路线，已停止换列。"))
            if settling is not None:
                distance = math.dist(point[:2], goal[:2])
                yaw = abs(point[2] - goal[2])
                check_brake(poses, distance, yaw, distance <= settled_distance and yaw <= settled_yaw)

        def checked_layout_poses():
            # The post-stop observation must keep the same geometry and drift
            # checks as the active command, even if arrival was never reached.
            poses = map_poses(state["latest_poses"])
            reference_pose = poses[leader]
            closest_pair = None
            for index, first in enumerate(ids):
                for second in ids[index + 1:]:
                    distance = math.dist(poses[first][:2], poses[second][:2])
                    if closest_pair is None or distance < closest_pair[2]:
                        closest_pair = (first, second, distance)
            targets = {
                rid: formation_target_pose(
                    reference_pose, (0.0, 0.0, 0.0, 0.0),
                    (slot[0], slot[1], 0.0, slot[2]))
                for rid, slot in active_formation_slots.items()
            }
            # Re-check the same live authorization even while braking.
            check_layout_motion()
            if column_plan is not None:
                if state.get("paused") or state.get("input") is not None:
                    raise RuntimeError(_t("换列时基准、朝向或控制状态变化，已停止整组移动。"))
                for sample in buffered_poses():
                    check_column_frame(sample)
                check_column_frame(poses)
            elif review_only or local_request is not None:
                for sample in buffered_poses():
                    check_local_frame(sample)
                check_local_frame(poses)
            elif compact_layout:
                if not all(compact_path_ok(reference_pose, poses[rid], target)
                           for rid, target in targets.items()):
                    raise RuntimeError(_t("近距横排间距、朝向或所在侧不符，已停止整组移动。"))
            elif len(ids) == 2 and closest_pair[2] < DEFAULT_SPACING_M:
                # An ordinary layout must not silently enter the compact
                # corridor at its original speed or with avoidance disabled.
                raise RuntimeError(_t("近距横排间距、朝向或所在侧不符，已停止整组移动。"))
            if straighten:
                if not compact_layout and closest_pair[2] < DEFAULT_SPACING_M:
                    raise RuntimeError(_t("摆正时设备间距不足，已停止整组移动。"))
                for rid in ids:
                    start = formation_start_poses[rid]
                    current = poses[rid]
                    drift = math.dist(start[:2], current[:2])
                    if drift <= _FORMATION_ALIGN_POSITION_TOLERANCE_M:
                        continue
                    # Compare the actual sensor trajectory to the compensated
                    # centre. A turn about the front of the body can move the
                    # centre even when the LiDAR hardly translates.
                    sensor_cm = None
                    if state["selected_topics"][rid] == RTC_TOPIC["ROBOTODOM"]:
                        dx = current[0] - start[0] + _GO2_LIDAR_FORWARD_OFFSET_M * (
                            math.cos(current[2]) - math.cos(start[2]))
                        dy = current[1] - start[1] + _GO2_LIDAR_FORWARD_OFFSET_M * (
                            math.sin(current[2]) - math.sin(start[2]))
                        sensor_cm = round(100 * math.hypot(dx, dy), 2)
                    logger.warning("摆正平移保护 robot=%s centre_cm=%.2f sensor_cm=%s yaw_delta_deg=%.2f",
                                   rid, drift * 100, sensor_cm,
                                   math.degrees(math.remainder(current[2] - start[2], math.tau)))
                    raise RuntimeError(_t("摆正时机身中心位移超过 5 cm，已停止整组移动。"))
            if remote and ((not compact_layout and closest_pair[2] < _FORMATION_EMERGENCY_CLEARANCE_M)
                           or any(math.dist(poses[r][:2], formation_start_poses[r][:2])
                                  > (_FORMATION_ALIGN_POSITION_TOLERANCE_M if r == leader
                                     else _MCP_MAX_ADJUSTMENT_M) for r in ids)):
                raise RuntimeError(_t("实时站位已变化，目标超出 MCP 调整范围。"))
            return poses, reference_pose, targets, closest_pair

        def check_review_samples(previous):
            # The event loop can catch up to fresh telemetry after a long
            # scheduling delay. Do not count that unobserved gap as stability.
            stamps = state["pose_times"]
            if any(stamps[r] - previous[r] > _MCP_POSE_MAX_AGE_S for r in ids):
                raise RuntimeError(_t("队形位姿过期或不同步，已停止整组移动。"))
            previous.update(stamps)
            return stamps

        def review_complete():
            # The remote monitor sees every accepted frame, including short
            # excursions between the controller's 20 Hz samples.
            watch = state.get("mcp_observer", {}).get("current")
            return watch is None or watch.finish_review(time.monotonic())

        async def observe_failed_stop(spec):
            # A stalled Go2 can rebound for ~0.6 s as its controller releases.
            # No commands (including recovery or retries) enter this path.
            stopped = loop.time()
            anchor = None
            previous = dict(state["pose_times"])
            while True:
                await asyncio.sleep(_FORMATION_JOYSTICK_INTERVAL_S)
                if (self._manual_hold_state is not state
                        or self._motion.intent(("hold", state["hold_id"])) != state["intent"]):
                    raise asyncio.CancelledError
                if state["formation_spec"] is not None and state["formation_spec"] is not spec:
                    return None  # a new controller supplied its own explicit target
                if (self._formation_cancelled(spec) or state["formation_spec"] is not spec
                        or state["input"] is not None or state.get("paused")):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))
                check_layout_motion()
                if loop.time() - stopped > review_timeout:
                    raise RuntimeError(_t("停车后站位未稳定，未更新保持基准。"))
                poses, _, _, _ = checked_layout_poses()
                stamps = check_review_samples(previous)
                if min(stamps.values()) <= stopped:
                    continue
                if anchor is None or any(
                        math.dist(poses[r][:2], anchor[r][:2]) > .003
                        or abs(math.remainder(poses[r][2] - anchor[r][2], math.tau))
                            > math.radians(.35) for r in ids):
                    anchor, first = poses, dict(stamps)
                    continue
                if (min(stamps.values()) - stopped >= .65
                        and all(stamps[r] - first[r] >= settle_span for r in ids)
                        and review_complete()):
                    return poses

        def formation_state_summary(poses, targets, commands=None, routes=None):
            summary = {}
            for rid, target in targets.items():
                current = poses[rid]
                command = None if commands is None else commands.get(rid)
                entry = {
                    "pose": tuple(round(float(value), 3) for value in current),
                    "target": tuple(round(float(value), 3) for value in target),
                    "distance_m": round(math.dist(current[:2], target[:2]), 3),
                    "yaw_deg": round(math.degrees(math.remainder(
                        target[2] - current[2], math.tau)), 1),
                    "command": (None if command is None
                                else tuple(round(float(value), 3) for value in command)),
                }
                if routes is not None:
                    route = routes.get(rid)
                    if route is not None and math.dist(route[:2], target[:2]) > 0.005:
                        entry["via"] = tuple(round(float(value), 3) for value in route[:2])
                summary[rid] = entry
            return summary

        offsets = {rid: (*pose[:2], 0.0, pose[2])
                   for rid, pose in map_poses(state["initial_poses"]).items()}
        radius = max(math.hypot(offsets[rid][0] - offsets[leader][0],
                                offsets[rid][1] - offsets[leader][1]) for rid in ids)
        logger.info("主界面保持相对位置已启动 reference=%s pose_topics=%s initial_poses=%s",
                    leader, state["selected_topics"], offsets)
        recover_until = 0.0
        slowing = False
        manual_pair_weight = None
        loop = asyncio.get_running_loop()
        auto_task = None
        idle_since = None
        idle_poses = None
        last_auto_at = -math.inf
        active_formation_revision = None
        active_formation_slots = {}
        formation_best = None
        formation_deadline = 0.0
        formation_progress_at = 0.0
        formation_start_poses = {}
        settling = None
        compact_layout = False
        column_plan = None
        column_index = 0
        review_only = False
        local_request = None
        strict_after_adjustment = False
        formation_clearance_recovering = False
        formation_waiting = False
        formation_started_at = 0.0
        last_formation_log_at = 0.0
        formation_commands = {}

        while True:
            await asyncio.sleep(_FORMATION_JOYSTICK_INTERVAL_S)
            if state["stop_failed"]:
                raise RuntimeError(state["hold_error"])
            now = loop.time()
            context_ok = self.motion_context_current(state["motion_tickets"])
            intent_ok = self._motion.intent(("hold", state["hold_id"])) == state["intent"]
            calibration_ok = self._manual_hold_calibration(ids) is calibration
            closed = [rid for rid, pub in pubs.items()
                      if pub.channel.readyState != "open"]
            if not (context_ok and calibration_ok) or closed:
                logger.warning(
                    "主界面保持控制上下文失效 reference=%s hold=%s context=%s intent=%s "
                    "calibration=%s closed=%r robots=%r",
                    leader, state["hold_id"], context_ok, intent_ok, calibration_ok,
                    closed, {rid: getattr(self._robots.get(rid), "status", None) for rid in ids})
                raise RuntimeError(_t("相对位置保持设备连接已变化"))
            if not intent_ok:
                # Cancellation revokes the intent before its queued cleanup.
                # Exit through the normal group-stop path if this tick wins.
                return
            stale = {
                rid: round(now - state["pose_times"][rid], 3)
                for rid in ids
                if now - state["pose_times"][rid] > _PRECISION_TELEMETRY_TIMEOUT
            }
            gap = state.get("pose_gap")
            if stale or gap:
                state.pop("pending_cloud_fit", None)
                # Never extend a motion watchdog. Only an already stopped,
                # untouched hold can wait for telemetry to recover.
                if (not state["moving"] and state["input"] is None
                        and state.get("formation_spec") is None and not state.get("paused")
                        and now - (gap["since"] if gap else min(state["pose_times"].values()))
                        < _IDLE_HOLD_REACQUIRE_S):
                    if not gap:
                        state["pose_gap"] = {
                            "since": min(state["pose_times"].values()),
                            "poses": dict(state["latest_poses"]),
                        }
                        idle_since = idle_poses = None
                        if auto_task is not None:
                            auto_task.cancel()
                        self.relative_position_status.emit(
                            state["hold_id"], _t("静止保持等待位姿恢复，暂不接受运动指令。"))
                        continue
                    if stale:
                        gap.pop("first", None)
                        continue
                    if not self._auto_correction_poses_stable(
                            gap["poses"], state["latest_poses"], ids):
                        raise RuntimeError(_t("反馈中断后站位已变化，请重新校准"))
                    first = gap.setdefault("first", dict(state["pose_times"]))
                    if not all(state["pose_times"][rid] > first[rid] for rid in ids):
                        continue
                    state.pop("pose_gap")
                    state["last_input_at"] = time.monotonic()
                    self.relative_position_status.emit(
                        state["hold_id"], _t("位姿已恢复，继续保持原队形。"))
                    continue
                logger.warning(
                    "主界面保持位姿反馈超时 reference=%s hold=%s stale_s=%r topics=%r",
                    leader, state["hold_id"], stale, state["selected_topics"])
                raise RuntimeError(_t("相对位置保持缺少位姿反馈"))
            if auto_task is not None and auto_task.done():
                try:
                    auto_task.result()
                except asyncio.CancelledError:
                    pass
                except Exception:
                    logger.exception("主界面相对位置自动修正异常 reference=%s", leader)
                auto_task = None
                state["auto_correction_task"] = None
                last_auto_at = time.monotonic()
                logger.info("主界面后台点云自动核验结束 reference=%s", leader)
            control = state["input"]
            current_monotonic = time.monotonic()
            formation = state.get("formation_spec")
            formation_revision = state.get("formation_revision", 0)
            input_active = control is not None and current_monotonic - control[0] <= 0.35
            if input_active or formation is not None:
                state.pop("pending_cloud_fit", None)
            if formation is not None and input_active:
                logger.info(
                    "主界面队形被手动输入取消 reference=%s mode=%s axes=%r",
                    leader, formation.get("mode"),
                    None if control is None else control[1:])
                state["formation_spec"] = None
                state["formation_revision"] = formation_revision + 1
                state["formation_result"] = "cancelled"
                state["formation_rebase_pending"] = True
                formation = None
                active_formation_revision = None
                active_formation_slots = {}
                formation_waiting = False
                self._stop_manual_hold_group(state)
                await set_formation_avoidance(False)
                logger.info(
                    "主界面队形退出，恢复普通相对位置修正 reference=%s result=input_cancelled",
                    leader)
                self.relative_position_status.emit(
                    state["hold_id"],
                    _t("手动输入已取消队形调整，将按当前站位保持。"))
            if formation is not None and not input_active:
                if self._formation_cancelled(formation):
                    await self._cancel_manual_formation_async(tuple(ids))
                    continue
                self._check_hold_motion(state)
                straighten = formation.get("mode") == "straighten"
                if formation_revision != active_formation_revision:
                    if self._auto_fit_workers or (auto_task is not None and not auto_task.done()):
                        # The point-cloud solver runs in a worker thread and
                        # cannot be interrupted by Task.cancel().  Sending
                        # formation commands while it runs starves the 80 ms
                        # control loop and makes yaw correction look stalled.
                        if not formation_waiting:
                            self._stop_manual_hold_group(state)
                            formation_waiting = True
                            logger.info(
                                "主界面队形自动调整等待后台点云核验 reference=%s", leader)
                            self.relative_position_status.emit(
                                state["hold_id"],
                                _t("等待后台点云自动核验完成，再开始队形调整。"))
                        continue
                    if formation_waiting:
                        logger.info("主界面队形等待后台点云核验结束 reference=%s", leader)
                    formation_waiting = False
                    self._stop_manual_hold_group(state)
                    poses_now = map_poses(state["latest_poses"])
                    reference_now = poses_now[leader]
                    column_plan = None
                    column_index = 0
                    review_only = False
                    local_request = None
                    state.pop("review_frames", None)
                    if straighten:
                        cosine, sine = math.cos(reference_now[2]), math.sin(reference_now[2])
                        active_formation_slots = {}
                        for rid in ids:
                            if rid == leader:
                                continue
                            dx = poses_now[rid][0] - reference_now[0]
                            dy = poses_now[rid][1] - reference_now[1]
                            active_formation_slots[rid] = (
                                cosine * dx + sine * dy,
                                -sine * dx + cosine * dy,
                                0.0,
                            )
                    else:
                        active_formation_slots = {
                            rid: (float(value[0]), float(value[1]),
                                  math.radians(float(value[2])))
                            for rid, value in formation.get("slots", {}).items()
                            if rid != leader
                        }
                    positions = {leader: FormationSlot(0., 0., 0.)}
                    positions.update({rid: FormationSlot(x, y, math.degrees(yaw))
                                      for rid, (x, y, yaw) in active_formation_slots.items()})
                    if not straighten:
                        if not layout_clearance_ok(positions):
                            self._stop_manual_hold_group(state)
                            await set_formation_avoidance(False)
                            state["formation_spec"] = None
                            state["formation_revision"] = formation_revision + 1
                            state["formation_result"] = "rejected_too_close"
                            state["formation_rebase_pending"] = True
                            active_formation_revision = None
                            active_formation_slots = {}
                            formation_waiting = False
                            logger.warning("主界面队形目标间距或方向不合适 reference=%s", leader)
                            self.relative_position_status.emit(
                                state["hold_id"],
                                _t("目标间距或朝向不合适。仅两台同向并排时中心距最小 40 cm，其他队形至少 80 cm，请增大间距或调整朝向。"))
                            continue
                    approved = formation.get("column_start")
                    if approved is not None:
                        # Re-plan from fresh poses after any pending point-cloud
                        # work. The GUI supplies consent for this route only.
                        if (remote or straighten or len(ids) != 2 or formation.get("disable_avoidance")
                                or not isinstance(approved, FormationSlot)):
                            raise RuntimeError(_t("请在本机核对双机站位并重新预览换列路线。"))
                        wing = next(rid for rid in ids if rid != leader)
                        live = relative_slot(reference_now, poses_now[wing])
                        column_plan = plan_column_transition(live, positions[wing])
                        if (column_plan is None or plan_column_transition(approved, positions[wing]) is None
                                or math.hypot(live.forward_m - approved.forward_m,
                                              live.left_m - approved.left_m) > _FORMATION_ALIGN_POSITION_TOLERANCE_M
                                or abs(math.remainder(live.yaw_deg - approved.yaw_deg, 360.)) > 3.):
                            raise RuntimeError(_t("请在本机核对双机站位并重新预览换列路线。"))
                        column_index = 1
                        state["review_frames"] = deque(maxlen=128)
                        active_formation_slots = {wing: slot_pose(column_plan.opening)}
                    # An initial 79.9 cm pair can report 80.1 cm by the next
                    # tick. Preserve the close-row rules through the request.
                    compact_layout = len(ids) == 2 and (
                        (not remote and radius < DEFAULT_SPACING_M)
                        or any(min(math.dist(poses_now[rid][:2], reference_now[:2]), math.hypot(x, y))
                               < DEFAULT_SPACING_M for rid, (x, y, _) in active_formation_slots.items()))
                    # A 5 cm deadband swallows most of a 7 cm adjustment. Keep
                    # the wider stopping band at the compact clearance boundary.
                    brake_distance = settled_distance = _FORMATION_ALIGN_POSITION_TOLERANCE_M
                    if column_plan is not None:
                        brake_distance -= _FORMATION_SETTLE_DRIFT_M
                    if remote and (not compact_layout or all(
                            row_side((0., 0., 0.), slot, reserve_m=_FORMATION_ALIGN_POSITION_TOLERANCE_M)
                            for slot in active_formation_slots.values())):
                        brake_distance = _MCP_ALIGN_BRAKE_M
                        settled_distance = _MCP_ALIGN_POSITION_TOLERANCE_M
                    prompt_local = not remote and len(ids) == 2 and formation.get("prompt_local")
                    if (remote or compact_layout or prompt_local) and formation.get("disable_avoidance"):
                        raise RuntimeError(_t("MCP 不能代为关闭设备避障。") if remote else
                                           _t("自动调整不能代为关闭设备避障。"))
                    await set_formation_avoidance(bool(formation.get("disable_avoidance")))
                    if (state.get("formation_revision") != formation_revision
                            or state.get("formation_spec") is not formation or state.get("input")
                            or self._formation_cancelled(formation)):
                        continue
                    if prompt_local or (compact_layout and not remote and column_plan is None):
                        # A stationary local check never acquires authority to
                        # move, even if the pair drifts out of tolerance later.
                        self._check_hold_context(state, compact=True)
                        wing = next(iter(active_formation_slots))
                        current = relative_slot(reference_now, poses_now[wing])
                        target = positions[wing]
                        review_only = local_at_target(slot_pose(current), slot_pose(target))
                        if review_only:
                            state["review_frames"] = deque(maxlen=128)
                        elif prompt_local:
                            if not self.receivers(self.local_adjustment_requested):
                                raise RuntimeError(_t("本次自动调整需要在本机确认，未发送移动指令。"))
                            snapshots = tuple(self.avoidance_state(r) for r in ids)
                            local_request = LocalAdjustmentRequest(
                                tuple(ids), leader, current, target, straighten, snapshots,
                                column_plan=column_plan, compact=compact_layout)
                            if not local_request.eligible():
                                raise RuntimeError(_t("近距横排间距、朝向或所在侧不符，已停止整组移动。"))
                            state["review_frames"] = deque(maxlen=128)
                            if not await confirm_local_adjustment():
                                if (state.get("formation_spec") is formation
                                        and not self._formation_cancelled(formation)):
                                    state["formation_spec"] = None
                                    state["formation_revision"] += 1
                                    state["formation_result"] = "cancelled"
                                    self.relative_position_status.emit(
                                        state["hold_id"], _t("本次自动调整已取消，未发送移动指令。"))
                                logger.info("本机自动调整未获确认 revision=%s", formation_revision)
                                continue
                            logger.info("本机自动调整已单次确认 revision=%s", formation_revision)
                            strict_after_adjustment = True
                            poses_now = map_poses(state["latest_poses"])
                            reference_now = poses_now[leader]
                            updated = relative_slot(reference_now, poses_now[wing])
                            if not replace(local_request, current=updated).eligible():
                                raise RuntimeError(_t("确认期间站位已变化，请重新核对队形。"))
                            if column_plan is not None:
                                # Re-anchor the lateral leg to fresh telemetry after
                                # confirmation, without changing the final target.
                                column_plan = plan_column_transition(updated, target)
                                active_formation_slots[wing] = slot_pose(column_plan.opening)
                            review_only = local_at_target(slot_pose(updated), slot_pose(target))
                    check_layout_motion()
                    current_monotonic = time.monotonic()
                    now = loop.time()
                    active_formation_revision = formation_revision
                    formation_started_at = current_monotonic
                    last_formation_log_at = 0.0
                    formation_commands = {}
                    initial_commands = {}
                    formation_best = None
                    formation_progress_at = current_monotonic
                    formation_start_poses = poses_now
                    settling = None
                    formation_clearance_recovering = False
                    maximum_distance = 0.0
                    maximum_yaw = 0.0
                    initial_targets = {}
                    for rid, slot in active_formation_slots.items():
                        target = formation_target_pose(
                            reference_now, (0.0, 0.0, 0.0, 0.0),
                            (slot[0], slot[1], 0.0, slot[2]))
                        initial_targets[rid] = target
                        maximum_distance = max(
                            maximum_distance, math.dist(poses_now[rid][:2], target[:2]))
                        maximum_yaw = max(
                            maximum_yaw,
                            abs(math.remainder(target[2] - poses_now[rid][2], math.tau)),
                        )
                    # A 3.2 degree desktop correction used to brake after
                    # just 0.2 degrees of body sway. For a close pair that
                    # needs a turn, reserve the drift allowance INSIDE the
                    # final tolerance. Do not initiate a turn for an already
                    # aligned pair.
                    close_turn = (compact_layout or local_request is not None) and maximum_yaw > settled_yaw
                    brake_yaw = (_MCP_ALIGN_BRAKE_RAD if remote else
                                 settled_yaw - _FORMATION_SETTLE_DRIFT_RAD if close_turn else settled_yaw)
                    review_stop = remote or compact_layout or local_request is not None or review_only
                    settle_span = .40 if review_stop else _FORMATION_SETTLE_S
                    short_turn = close_turn and maximum_distance <= brake_distance
                    short_shift = (compact_layout and not straighten
                                   and brake_distance < maximum_distance <= _MCP_MAX_ADJUSTMENT_M
                                   and maximum_yaw <= _MCP_MAX_ADJUSTMENT_YAW)
                    lateral_axis = None
                    if column_plan is not None:
                        lateral_axis = outward_axis(reference_now, poses_now[wing], initial_targets[wing])
                        if lateral_axis is None:
                            raise RuntimeError(_t("请在本机核对双机站位并重新预览换列路线。"))
                    elif remote and compact_layout and not straighten:
                        wing = next(iter(initial_targets))
                        if math.dist(initial_targets[wing][:2], reference_now[:2]) < DEFAULT_SPACING_M:
                            lateral_axis = outward_axis(reference_now, poses_now[wing], initial_targets[wing])
                    stall_limit = _FORMATION_ALIGN_STALL_S
                    progress_step = .01
                    if remote or short_turn or short_shift or column_plan is not None or local_request is not None:
                        stall_limit = min(stall_limit, _MCP_ALIGN_STALL_S)
                        progress_step = .004
                    # Actual Go2 velocity can be far below the command value
                    # when most of the correction is lateral.  Keep a generous
                    # deadline for steady progress; the independent
                    # no-progress check still stops a truly blocked robot.
                    formation_deadline = now + min(
                        120.0, 20.0 + (column_plan.length_m if column_plan else maximum_distance) / 0.015
                        + maximum_yaw / 0.05)
                    if remote:
                        if (maximum_distance > _MCP_MAX_ADJUSTMENT_M + 1e-9
                                or maximum_yaw > _MCP_MAX_ADJUSTMENT_YAW + 1e-9):
                            raise RuntimeError(_t("实时站位已变化，目标超出 MCP 调整范围。"))
                        formation_deadline = now + 5.0
                    slots_summary = {
                        rid: tuple(round(float(value), 3) for value in slot)
                        for rid, slot in active_formation_slots.items()
                    }
                    logger.info(
                        "主界面队形接管控制 reference=%s：普通相对位置修正已暂停",
                        leader)
                    logger.info("主界面队形运动通道 reference=%s channel=%s", leader,
                                "observation_only" if review_only else "wireless_joystick")
                    logger.info(
                        "主界面队形自动调整开始 reference=%s mode=%s slots=%s "
                        "max_distance_m=%.2f max_yaw_deg=%.1f reference_pose=%s "
                        "initial=%s",
                        leader, formation.get("mode"), slots_summary,
                        maximum_distance, math.degrees(maximum_yaw),
                        tuple(round(float(value), 3) for value in reference_now),
                        formation_state_summary(poses_now, initial_targets))
                    if column_plan is not None:
                        logger.info("双机换列开始 reference=%s follower=%s start=%s opening=%s target=%s length_m=%.3f",
                                    leader, wing, live, column_plan.opening, column_plan.path[-1], column_plan.length_m)
                        self.relative_position_status.emit(
                            state["hold_id"], _t("跟随机正在沿原侧外移，基准机保持原地。"))
                    elif review_only:
                        self.relative_position_status.emit(
                            state["hold_id"], _t("已在目标容差内，正在静止复核双机站位。"))
                    elif local_request is not None:
                        self.relative_position_status.emit(
                            state["hold_id"], _t("仅本次低速调整，请现场看护，可随时停止移动。"))
                    else:
                        self.relative_position_status.emit(
                            state["hold_id"],
                            _t("正在按队形自动调整（相对位置保持的普通修正已暂停），机器人会低速移动。"))
                    idle_since = None
                    idle_poses = None
                if column_plan is not None or review_only or local_request is not None or formation.get("require_avoidance"):
                    check_layout_motion()
                recovery = [robot for robot in state["robots"] if robot.needs_recovery]
                if recovery:
                    logger.info(
                        "主界面队形检测到机器人需要恢复站立 reference=%s devices=%r",
                        leader, [robot.id for robot in recovery])
                    self._stop_manual_hold_group(state)
                    for robot in recovery:
                        self._send_precision_command(pubs[robot.id], SPORT_CMD["RecoveryStand"], {})
                        robot.needs_recovery = False
                    recover_until = now + 0.6
                if now < recover_until:
                    continue
                poses, reference_pose, targets, closest_pair = checked_layout_poses()
                if straighten:
                    # A heading-only request must never enter the orbit planner
                    # or convert odometry drift into translational drive.
                    targets = {rid: (*poses[rid][:2], reference_pose[2]) for rid in targets}
                if column_plan is not None and not compact_layout:
                    # Follow the previewed arc in order. Skipping a waypoint
                    # because the *final* target looks close could cut a corner.
                    while True:
                        slot = column_plan.path[column_index]
                        waypoint = formation_target_pose(
                            reference_pose, (0., 0., 0., 0.),
                            (slot.forward_m, slot.left_m, 0., math.radians(slot.yaw_deg)))
                        if (column_index == len(column_plan.path) - 1
                                or math.dist(poses[wing][:2], waypoint[:2]) > _COLUMN_WAYPOINT_TOLERANCE_M):
                            break
                        column_index += 1
                        formation_best = None
                    if segment_distance(reference_pose, poses[wing], waypoint) < DEFAULT_SPACING_M - 1e-9:
                        raise RuntimeError(_t("绕行路径净空不足，已停止换列。"))
                    routes = {wing: waypoint}
                else:
                    routes = targets if straighten or compact_layout else {
                        rid: formation_safe_target(
                            poses[rid], reference_pose, active_formation_slots[rid], target,
                            clearance_m=DEFAULT_SPACING_M,
                            margin_m=_FORMATION_ORBIT_CLEARANCE_MARGIN_M,
                            angle_step_rad=_FORMATION_ORBIT_STEP_RAD)
                        for rid, target in targets.items()
                    }
                close_pairs = []
                for index, first in enumerate(ids):
                    for second in ids[index + 1:]:
                        distance = math.dist(poses[first][:2], poses[second][:2])
                        if not compact_layout and distance < _FORMATION_EMERGENCY_CLEARANCE_M:
                            close_pairs.append((first, second, distance))
                if close_pairs:
                    recovery_ok = True
                    if not formation_clearance_recovering:
                        logger.warning(
                            "主界面队形间距恢复开始 reference=%s pairs=%r",
                            leader, [(a, b, round(d, 3)) for a, b, d in close_pairs])
                        formation_clearance_recovering = True
                    for first, second, distance in close_pairs:
                        if leader not in (first, second):
                            recovery_ok = False
                            break
                        other = second if first == leader else first
                        route = routes.get(other)
                        if route is None:
                            recovery_ok = False
                            break
                        route_distance = math.dist(route[:2], reference_pose[:2])
                        if route_distance <= distance + 0.02:
                            recovery_ok = False
                            break
                    if recovery_ok:
                        for rid in routes:
                            current_distance = math.dist(poses[rid][:2], reference_pose[:2])
                            route = routes[rid]
                            route_distance = math.dist(route[:2], reference_pose[:2])
                            if (current_distance < _FORMATION_EMERGENCY_CLEARANCE_M
                                    and route_distance > current_distance + 0.02):
                                # Back away without changing heading first.  The
                                # normal formation controller resumes as soon as
                                # the pair is outside the emergency radius.
                                routes[rid] = (route[0], route[1], poses[rid][2])
                    else:
                        self._stop_manual_hold_group(state)
                        await set_formation_avoidance(False)
                        state["formation_spec"] = None
                        state["formation_revision"] = formation_revision + 1
                        state["formation_result"] = "clearance"
                        state["formation_rebase_pending"] = True
                        active_formation_revision = None
                        active_formation_slots = {}
                        formation_best = None
                        formation_waiting = False
                        last_auto_at = time.monotonic()
                        logger.warning(
                            "主界面队形安全间距触发中止 reference=%s pair=%s distance_m=%.3f "
                            "minimum_m=%.2f elapsed_s=%.1f reference_pose=%s",
                            leader, closest_pair[:2] if closest_pair else None,
                            closest_pair[2] if closest_pair else 0.0,
                            _FORMATION_EMERGENCY_CLEARANCE_M,
                            current_monotonic - formation_started_at,
                            tuple(round(float(value), 3) for value in reference_pose))
                        self.relative_position_status.emit(
                            state["hold_id"],
                            _t("检测到设备间距过近（{distance_cm:.1f} cm），已停止队形调整。"
                               "请先手动将设备分开到至少 80 cm 后重试。",
                               distance_cm=closest_pair[2] * 100 if closest_pair else 0.0))
                        formation_clearance_recovering = False
                        continue
                elif formation_clearance_recovering:
                    logger.info("主界面队形间距恢复完成 reference=%s", leader)
                    formation_clearance_recovering = False
                maximum_distance = 0.0
                maximum_yaw = 0.0
                for rid, target in targets.items():
                    maximum_distance = max(
                        maximum_distance, math.dist(poses[rid][:2], target[:2]))
                    maximum_yaw = max(
                        maximum_yaw,
                        abs(math.remainder(target[2] - poses[rid][2], math.tau)),
                    )
                opening_row = (compact_layout and closest_pair[2] < DEFAULT_SPACING_M
                               and not straighten and all(math.hypot(x, y) >= DEFAULT_SPACING_M
                                                         for x, y, _ in active_formation_slots.values()))
                # Leave a small noise margin between the first braking sample
                # and the final check. The group never drives again to settle.
                in_tolerance = (maximum_distance <= (brake_distance if settling is None else settled_distance)
                                and not opening_row and (compact_layout or closest_pair[2] >= DEFAULT_SPACING_M)
                                and maximum_yaw <= (brake_yaw if settling is None else settled_yaw))
                if column_plan is not None and not compact_layout and column_index < len(column_plan.path) - 1:
                    in_tolerance = False
                if review_only and not in_tolerance:
                    raise RuntimeError(_t("站位复核未通过，未发送移动指令。"))
                if lateral_axis is not None:
                    dx = targets[wing][0] - poses[wing][0]
                    dy = targets[wing][1] - poses[wing][1]
                    remaining = dx*lateral_axis[0] + dy*lateral_axis[1]
                    cross_track = abs(dx*lateral_axis[1] - dy*lateral_axis[0])
                    # A leaning body can appear to be ahead by a centimetre.
                    # Never turn a sideways-only request into fore/aft or yaw
                    # corrections. Preserve the full final pose check.
                    if (cross_track > settled_distance or maximum_yaw > settled_yaw
                            or (remaining <= 0 and maximum_distance > settled_distance)):
                        raise RuntimeError(_t("外移时前后偏差或朝向超限，已停止整组移动。"))
                    if settling is None and remaining <= brake_distance:
                        # There is no fore/aft or yaw authority on this axis.
                        # Never keep driving for an error it cannot correct.
                        if maximum_distance > settled_distance:
                            raise RuntimeError(_t("外移时前后偏差或朝向超限，已停止整组移动。"))
                        in_tolerance = True
                if settling is not None:
                    check_brake(poses, maximum_distance, maximum_yaw, in_tolerance)
                if review_stop and settling is not None and now - settling["stopped"] > review_timeout:
                    raise RuntimeError(_t("停车后站位未稳定，未更新保持基准。"))
                if in_tolerance and (now <= formation_deadline or (review_stop and settling is not None)):
                    if settling is None:
                        # A single in-tolerance frame can be a transient or a
                        # stale peer. Stop first; never resume this adjustment.
                        if not self._stop_manual_hold_group(state):
                            raise RuntimeError(_t("停车指令未完整提交，请现场确认设备状态。"))
                        settling = {"poses": poses, "stopped": loop.time(),
                                    "previous": dict(state["pose_times"])}
                        if column_plan is not None and compact_layout:
                            self.relative_position_status.emit(state["hold_id"], _t("外移已停车，正在复核双机站位。"))
                        await set_formation_avoidance(False)
                        continue
                    stamps = check_review_samples(settling["previous"]) if review_stop else state["pose_times"]
                    if min(stamps.values()) <= settling["stopped"]:
                        continue
                    if review_stop:
                        settling.setdefault("quiet", poses)
                    first = settling.setdefault("first", dict(stamps))
                    if any(stamps[r] - first[r] < settle_span for r in ids):
                        continue
                    if self._formation_cancelled(formation) or not review_complete():
                        continue
                    if column_plan is not None and compact_layout:
                        # One request and one motion lease span both legs. Do
                        # not mark aligned, rebase the hold or schedule a retry.
                        check_layout_motion(dispatch=True)
                        live = relative_slot(reference_pose, poses[wing])
                        if (live.left_m * column_plan.opening.left_m <= 0
                                or abs(live.left_m) < DEFAULT_SPACING_M + _FORMATION_ORBIT_CLEARANCE_MARGIN_M):
                            raise RuntimeError(_t("外移后横向间距不足，已停止换列。"))
                        column_index = 2
                        active_formation_slots = {wing: slot_pose(column_plan.path[-1])}
                        compact_layout = short_turn = short_shift = False
                        lateral_axis = settling = formation_best = None
                        formation_commands = {}
                        formation_progress_at = current_monotonic
                        last_formation_log_at = 0.
                        brake_yaw = settled_yaw - _FORMATION_SETTLE_DRIFT_RAD
                        logger.info("双机换列外移复核通过 reference=%s follower=%s lateral_cm=%.1f quiet_s=%.3f",
                                    leader, wing, live.left_m * 100, min(stamps[r] - first[r] for r in ids))
                        self.relative_position_status.emit(
                            state["hold_id"], _t("已确认外移停稳，正在绕行至纵列。"))
                        continue
                    offsets = {
                        leader: (poses[leader][0], poses[leader][1], 0.0, poses[leader][2])
                    }
                    offsets.update({
                        rid: (*poses[rid][:2], 0.0, poses[rid][2]) if compact_layout or (review_stop and not remote)
                        else (target[0], target[1], 0.0, target[2])
                        for rid, target in targets.items()
                    })
                    radius = max(
                        math.hypot(offsets[rid][0] - offsets[leader][0],
                                   offsets[rid][1] - offsets[leader][1])
                        for rid in ids)
                    state["formation_spec"] = None
                    state["formation_revision"] = formation_revision + 1
                    state["formation_result"] = "aligned"
                    active_formation_revision = None
                    active_formation_slots = {}
                    formation_best = None
                    slowing = False
                    idle_since = None
                    idle_poses = None
                    last_auto_at = time.monotonic()
                    logger.info(
                        "主界面队形自动调整完成 reference=%s elapsed_s=%.1f "
                        "reference_pose=%s final=%s last_commands=%s",
                        leader, current_monotonic - formation_started_at,
                        tuple(round(float(value), 3) for value in reference_pose),
                        formation_state_summary(poses, targets, formation_commands, routes),
                        {rid: tuple(round(float(value), 3) for value in command)
                         for rid, command in formation_commands.items()})
                    formation_commands = {}
                    logger.info(
                        "主界面队形退出，恢复普通相对位置修正 reference=%s result=aligned",
                        leader)
                    if review_only:
                        message = _t("站位复核通过，已在目标容差内，未发送移动指令。")
                    elif column_plan is not None:
                        message = _t("换列完成，已按停车复核后的站位建立保持。")
                    elif local_request is not None and straighten:
                        message = _t("本次摆正已完成，朝向差 {yaw:.1f}°。", yaw=math.degrees(maximum_yaw))
                    elif local_request is not None:
                        message = _t("本次调整已完成。位置误差 {cm:.1f} cm，朝向差 {yaw:.1f}°。",
                                     cm=maximum_distance * 100, yaw=math.degrees(maximum_yaw))
                    else:
                        message = (_t("自动摆正完成，已建立新的队形。") if straighten
                                   else _t("排布完成，已建立新的队形。"))
                    if (review_only or local_request is not None) and any(
                            not self.avoidance_state(rid).verified_on for rid in ids):
                        message += _t("避障未确认开启，手动保持驾驶时请留意周围障碍。")
                    self.relative_position_status.emit(state["hold_id"], message)
                    continue
                # A near-row body can twist without taking a step. Do not let
                # yaw alone renew the watchdog while translation is required.
                metric = maximum_distance + .3 * maximum_yaw
                if lateral_axis is not None:
                    metric = remaining
                elif column_plan is not None:
                    metric = math.dist(poses[wing][:2], routes[wing][:2])
                    if column_index == len(column_plan.path) - 1 and metric <= brake_distance:
                        metric = .3 * maximum_yaw
                elif short_shift:
                    if maximum_distance > brake_distance:
                        metric = maximum_distance
                    else:
                        # Only one transition to the remaining heading task.
                        short_shift = False
                        formation_best = None
                improved = formation_best is None or metric < formation_best - progress_step
                if improved:
                    formation_best = metric
                    formation_progress_at = current_monotonic
                stalled = current_monotonic - formation_progress_at > stall_limit
                timed_out = now > formation_deadline
                if stalled or timed_out:
                    progress_age = current_monotonic - formation_progress_at
                    last_best = formation_best if formation_best is not None else metric
                    reason = "stalled" if stalled else "timeout"
                    stopped = self._stop_manual_hold_group(state)
                    if review_stop:
                        # Keep the task reserved until both peers settle. A
                        # timeout or stall never turns into a successful move.
                        state["formation_result"] = reason
                        try:
                            if not stopped:
                                raise RuntimeError(_t("停车指令未完整提交，请现场确认设备状态。"))
                            stable = await observe_failed_stop(formation)
                            if stable is None:
                                continue
                            offsets = {rid: (*p[:2], 0., p[2]) for rid, p in stable.items()}
                            radius = max(math.dist(p[:2], stable[leader][:2]) for p in stable.values())
                        except RuntimeError as exc:
                            state["formation_error"] = state["hold_error"] = str(exc)
                            raise
                        finally:
                            if state.get("formation_spec") is formation:
                                state["formation_spec"] = None
                                state["formation_revision"] = formation_revision + 1
                            if state.get("formation_spec") is None:
                                state.pop("formation_rebase_pending", None)
                                state["formation_result"] = reason
                    else:
                        await set_formation_avoidance(False)
                        state["formation_spec"] = None
                        state["formation_revision"] = formation_revision + 1
                        state["formation_result"] = reason
                        state["formation_rebase_pending"] = True
                    active_formation_revision = None
                    active_formation_slots = {}
                    formation_best = None
                    last_auto_at = time.monotonic()
                    logger.info(
                        "主界面队形自动调整中止 reference=%s reason=%s elapsed_s=%.1f "
                        "max_distance_m=%.3f max_yaw_deg=%.1f best=%.3f progress_age_s=%.2f "
                        "deadline_in_s=%.1f reference_pose=%s followers=%s last_commands=%s",
                        leader, "stalled" if stalled else "timeout",
                        current_monotonic - formation_started_at, maximum_distance,
                        math.degrees(maximum_yaw), last_best, progress_age,
                        formation_deadline - now,
                        tuple(round(float(value), 3) for value in reference_pose),
                        formation_state_summary(poses, targets, formation_commands, routes),
                        {rid: tuple(round(float(value), 3) for value in command)
                         for rid, command in formation_commands.items()})
                    formation_commands = {}
                    logger.info(
                        "主界面队形退出，恢复普通相对位置修正 reference=%s result=%s",
                        leader, "stalled" if stalled else "timeout")
                    if straighten:
                        outcome = _t("摆正停滞，未确认到位。") if stalled else _t("摆正超时，未确认到位。")
                    else:
                        outcome = _t("排布停滞，未确认到位。") if stalled else _t("排布超时，未确认到位。")
                    self.relative_position_status.emit(
                        state["hold_id"], outcome + _t("请核对站位和路径，勿直接补走。"))
                    continue
                commands = {}
                for rid, target in routes.items():
                    if column_plan is not None:
                        if compact_layout:
                            commands[rid] = outward_velocity(
                                lateral_axis, poses[rid], remaining, (0., CLOSE_SPEED_MPS, 0.))
                        else:
                            final = column_index == len(column_plan.path) - 1
                            # Bound total travel over the same 400 ms horizon
                            # as compact_commands, retaining a 2 cm stop reserve.
                            budget = (closest_pair[2] - DEFAULT_SPACING_M - .02) / .40
                            if budget <= 0.:
                                raise RuntimeError(_t("绕行路径净空不足，已停止换列。"))
                            speed = min(COLUMN_ORBIT_SPEED_MPS, budget)
                            commands[rid] = formation_velocity(
                                poses[rid], target, position_tolerance=(
                                    brake_distance if final else _FORMATION_WAYPOINT_TOLERANCE_M),
                                yaw_tolerance=brake_yaw, max_speed=speed,
                                min_speed=min(CLOSE_SPEED_MPS, speed), max_yaw_rate=CLOSE_YAW_RATE)
                        continue
                    direct_target = math.dist(target[:2], targets[rid][:2]) <= 0.005
                    if opening_row:
                        # Aim beyond the ordinary radius so tolerance cannot
                        # leave a widening pair just inside the boundary.
                        target = formation_safe_target(
                            poses[rid], reference_pose, active_formation_slots[rid], target,
                            clearance_m=DEFAULT_SPACING_M, margin_m=_FORMATION_ORBIT_CLEARANCE_MARGIN_M,
                            angle_step_rad=_FORMATION_ORBIT_STEP_RAD)
                        direct_target = False
                    # While closing a row, reduce residual yaw early and
                    # taper the approach before reaching the clearance guard.
                    # Within a roomy desktop row, a 1° correction threshold
                    # pulsed the turn stick even at 1.0–1.2° of harmless wobble.
                    # Near the clearance limit still square up early.
                    approach = (compact_layout and not straighten and
                                not row_side(reference_pose, targets[rid],
                                             reserve_m=_FORMATION_ALIGN_POSITION_TOLERANCE_M))
                    commands[rid] = formation_velocity(
                        poses[rid], target,
                        position_tolerance=brake_distance if direct_target else _FORMATION_WAYPOINT_TOLERANCE_M,
                        yaw_tolerance=math.radians(1.) if approach else brake_yaw,
                        max_speed=(CLOSE_SPEED_MPS if compact_layout or local_request is not None else
                                   _MCP_MAX_SPEED_MPS if remote else _FORMATION_ALIGN_SPEED_MPS),
                        min_speed=0. if review_stop else _FORMATION_ALIGN_MIN_SPEED_MPS,
                        max_yaw_rate=(CLOSE_YAW_RATE if compact_layout or local_request is not None else
                                      _MCP_MAX_YAW_RATE if remote else _FORMATION_ALIGN_YAW_RATE_RAD_S),
                    )
                    final_distance = math.dist(poses[rid][:2], targets[rid][:2])
                    final_yaw_error = abs(math.remainder(
                        targets[rid][2] - poses[rid][2], math.tau))
                    if opening_row or (not compact_layout and math.dist(poses[rid][:2], reference_pose[:2]) < DEFAULT_SPACING_M):
                        # A narrow row must open up before the legs sweep during a turn.
                        commands[rid] = (*commands[rid][:2], 0.)
                    elif (final_distance <= _FORMATION_YAW_FIRST_DISTANCE_M
                            and final_yaw_error > _FORMATION_YAW_FIRST_ANGLE_RAD):
                        # Near the target, align the heading first.  Moving at
                        # the 0.12 m/s minimum approach speed while correcting a
                        # large yaw error can overshoot toward the reference.
                        commands[rid] = (0.0, 0.0, commands[rid][2])
                    if (remote or short_turn) and compact_layout and direct_target and not opening_row:
                        first = initial_commands.setdefault(rid, commands[rid])
                        if lateral_axis is not None:
                            commands[rid] = outward_velocity(lateral_axis, poses[rid], remaining, first)
                        else:
                            commands[rid] = compact_approach(
                                commands[rid], first, reference_pose, poses[rid], targets[rid],
                                straighten=straighten or (short_turn and commands[rid][:2] == (0., 0.)))
                if current_monotonic - last_formation_log_at >= _FORMATION_LOG_INTERVAL_S:
                    last_formation_log_at = current_monotonic
                    logger.info(
                        "主界面队形跟踪 reference=%s elapsed_s=%.1f max_distance_m=%.3f "
                        "max_yaw_deg=%.1f metric=%.3f best=%.3f progress_age_s=%.2f "
                        "deadline_in_s=%.1f reference_pose=%s followers=%s",
                        leader, current_monotonic - formation_started_at,
                        maximum_distance, math.degrees(maximum_yaw), metric,
                        formation_best if formation_best is not None else metric,
                        current_monotonic - formation_progress_at,
                        formation_deadline - now,
                        tuple(round(float(value), 3) for value in reference_pose),
                        formation_state_summary(poses, targets, commands, routes))
                if compact_layout:
                    commands = compact_commands(poses, commands)
                    if commands is None:
                        raise RuntimeError(_t("近距横排预计净空不足，已停止整组移动。"))
                check_layout_motion(dispatch=True)
                state["moving"] = True
                formation_commands = dict(commands)
                for rid, command in commands.items():
                    payload = self._formation_joystick_payload(command)
                    if not self._motion.dispatch(
                            self._group_dispatch_set(state["motion_tickets"]),
                            self._motion_conn,
                            partial(publish_drive, rid, payload, formation),
                            intent=(("hold", state["hold_id"]), state["intent"])):
                        logger.warning(
                            "主界面队形指令被拒绝 reference=%s hold=%s robot=%s command=%r "
                            "expected_intent=%r actual_intent=%r context_ok=%s tickets=%r",
                            leader, state["hold_id"], rid, command, state["intent"],
                            self._motion.intent(("hold", state["hold_id"])),
                            self.motion_context_current(state["motion_tickets"]),
                            {robot_id: str(self._motion.status(robot_id))
                             for robot_id in ids})
                        raise RuntimeError(_t("控制任务已取消或连接已变化"))
                continue
            if formation is None:
                state.pop("review_frames", None)
                if active_formation_revision is not None:
                    logger.info(
                        "主界面队形退出，恢复普通相对位置修正 reference=%s result=cancelled",
                        leader)
                active_formation_revision = None
                active_formation_slots = {}
                formation_best = None
                formation_waiting = False
                await set_formation_avoidance(False)
                # Releasing the joystick or replacing a layout during a slow
                # avoidance restore supersedes the pre-await input sample.
                if state["input"] is not control or state["formation_spec"] is not None:
                    continue
                current_monotonic = time.monotonic()
                if state.pop("formation_rebase_pending", False):
                    current_poses = map_poses(state["latest_poses"])
                    offsets = {
                        rid: (pose[0], pose[1], 0.0, pose[2])
                        for rid, pose in current_poses.items()
                    }
                    radius = max(
                        math.hypot(offsets[rid][0] - offsets[leader][0],
                                   offsets[rid][1] - offsets[leader][1])
                        for rid in ids)
                    logger.info(
                        "主界面队形退出后按当前站位重建保持基准 reference=%s offsets=%s",
                        leader, offsets)
            if control is None or current_monotonic - control[0] > 0.35:
                manual_pair_weight = None
                self._stop_manual_hold_group(state)
                poses = {rid: state["latest_poses"][rid] for rid in ids}
                if (idle_since is None
                        or not self._auto_correction_poses_stable(idle_poses, poses, ids)):
                    idle_poses = poses
                    idle_since = current_monotonic
                elif (auto_task is None and not self._auto_fit_workers
                        and current_monotonic - idle_since >= _AUTO_CORRECTION_IDLE_S
                        and current_monotonic - last_auto_at >= _AUTO_CORRECTION_INTERVAL_S
                        and self._auto_correction_streams_free(ids)
                        and self._auto_correction_allowed(state)):
                    last_auto_at = current_monotonic
                    logger.info(
                        "主界面相对位置自动核验开始 reference=%s devices=%s idle_s=%.2f",
                        leader, ids, current_monotonic - idle_since)
                    auto_task = asyncio.create_task(
                        self._auto_correct_relative_position(state))
                    state["auto_correction_task"] = auto_task
                continue
            idle_since = None
            idle_poses = None
            # Preserve the stricter feedback checks after a small correction,
            # even if it widened the pair beyond 80 cm.
            check_drive(state, compact=strict_after_adjustment)
            if auto_task is not None and not auto_task.done():
                logger.info(
                    "主界面手动输入抢占后台点云核验 reference=%s axes=%r",
                    leader, control[1:])
                auto_task.cancel()

            poses = map_poses(state["latest_poses"])
            compact_drive = False
            for index, first in enumerate(ids):
                for second in ids[index + 1:]:
                    distance = math.dist(poses[first][:2], poses[second][:2])
                    # Preserve an already narrow row, but do not let it
                    # contract further under a steering or feedback command.
                    baseline = math.dist(offsets[first][:2], offsets[second][:2])
                    minimum = min(_FORMATION_EMERGENCY_CLEARANCE_M, max(MIN_CENTER_CLEARANCE_M, baseline - .02))
                    if len(ids) == 2 and min(baseline, distance) < DEFAULT_SPACING_M:
                        compact_drive = True
                        check_drive(state, compact=True)
                        minimum = max(MIN_CENTER_CLEARANCE_M, min(baseline, DEFAULT_SPACING_M) - .02)
                    elif remote:
                        minimum = max(_FORMATION_EMERGENCY_CLEARANCE_M,
                                      min(baseline, DEFAULT_SPACING_M) - .02)
                    if distance < minimum:
                        self._stop_manual_hold_group(state)
                        raise RuntimeError(_t(
                            "保持时两机间距过近（{distance_cm:.1f} cm），已停止整组移动。",
                            distance_cm=distance * 100))
            recovery = [robot for robot in state["robots"] if robot.needs_recovery]
            if recovery:
                self._stop_manual_hold_group(state)
                for robot in recovery:
                    self._send_precision_command(pubs[robot.id], SPORT_CMD["RecoveryStand"], {})
                    robot.needs_recovery = False
                recover_until = now + 0.6
            if now < recover_until:
                continue

            _, lx, ly, rx = control
            linear_scale = _FORMATION_CRUISE_SPEED_MPS / max(1.0, math.hypot(lx, ly))
            drive = (ly * linear_scale, -lx * linear_scale, -rx * 0.45)
            # Leave room for feedback and limit the feedforward speed of the
            # outermost robot while turning.
            speed_bound = math.hypot(*drive[:2]) + abs(drive[2]) * radius
            scale = max(1.0, speed_bound / _FORMATION_CRUISE_SPEED_MPS)
            targets = {rid: formation_target_pose(poses[leader], offsets[leader], offsets[rid])
                       for rid in ids if rid != leader}
            position_error = max(math.dist(poses[rid][:2], target[:2])
                                 for rid, target in targets.items())
            heading_error = max(abs(math.remainder(target[2] - poses[rid][2], math.tau))
                                for rid, target in targets.items())
            if (remote or compact_drive) and (position_error > _MCP_MAX_ADJUSTMENT_M
                                               or heading_error > math.radians(15.)):
                logger.warning(
                    "队形保持误差保护 source=%s compact=%s position_error_cm=%.2f yaw_error_deg=%.2f "
                    "position_exceeded=%s yaw_exceeded=%s",
                    "mcp" if remote else "manual", compact_drive, position_error*100,
                    math.degrees(heading_error), position_error > _MCP_MAX_ADJUSTMENT_M,
                    heading_error > math.radians(15.))
                if position_error > _MCP_MAX_ADJUSTMENT_M:
                    raise RuntimeError(_t("保持时相对位置误差超过 20 cm，已停止整组移动。"))
                raise RuntimeError(_t("保持时相对朝向误差超过 15°，已停止整组移动。"))
            pace = min(1.0, max(0.0, (_FORMATION_PAUSE_ERROR_M - position_error)
                               / (_FORMATION_PAUSE_ERROR_M - _FORMATION_SLOWDOWN_ERROR_M)))
            if (pace < 1.0) != slowing:
                slowing = pace < 1.0
                logger.info("主界面保持相对位置调整速度 reference=%s position_error_m=%.3f pace=%.2f",
                            leader, position_error, pace)
            drive = tuple(component * pace / scale for component in drive)
            measured = state.get("distance_input")
            # Bind the departure frame to this specific input. A manual
            # takeover or the next timed drive must never inherit the frame.
            measured_drive = (remote and measured is not None and measured[0] is control)
            commands = (pair_translation_velocities(poses, measured[1], leader, drive[0])
                        if measured_drive else {})
            for rid in ids:
                command = commands.get(rid, drive)
                if rid != leader and not measured_drive:
                    command = formation_drive_velocity(
                        poses[rid], targets[rid], poses[leader], drive, _FORMATION_MAX_SPEED_MPS)
                if remote:
                    vx, vy, omega = command
                    factor = max(1., math.hypot(vx, vy) / _MCP_MAX_SPEED_MPS)
                    command = (vx / factor, vy / factor, max(-_MCP_MAX_YAW_RATE, min(omega, _MCP_MAX_YAW_RATE)))
                commands[rid] = command
            if compact_drive:
                commands = compact_commands(poses, commands)
                if commands is None or not all(compact_path_ok(poses[leader], poses[rid], target)
                                               for rid, target in targets.items()):
                    raise RuntimeError(_t("近距横排预计净空不足，已停止整组移动。"))
            if not remote and len(ids) == 2:
                commands, manual_pair_weight = pace_manual_pair(
                    commands, min(baseline, distance), position_error, heading_error, manual_pair_weight)
                if compact_drive and compact_commands(poses, commands) is None:
                    raise RuntimeError(_t("近距横排预计净空不足，已停止整组移动。"))
            check_drive(state, compact=compact_drive or strict_after_adjustment)
            state["moving"] = True
            for rid, command in commands.items():
                payload = self._formation_joystick_payload(command)
                if not self._motion.dispatch(
                        self._group_dispatch_set(state["motion_tickets"]), self._motion_conn,
                        partial(publish_drive, rid, payload),
                        intent=(("hold", state["hold_id"]), state["intent"])):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))

    def start_lidar_capture(self, robot_id: str, map_obj=None,
                            map_pose=None) -> Future:
        """Start a manual LiDAR capture session for one connected Go2.

        The caller remains responsible for driving the robot around the scene.  Frames are
        decoded and accumulated on the asyncio thread so the Qt thread is never blocked.
        """
        return self._submit(self._start_manual_lidar_capture_async(robot_id, map_obj, map_pose))

    def set_live_preview(self, robot_id: Optional[str]) -> Future:
        """Select one robot for a passive camera and LiDAR preview.

        The preview owns no robot motion and shares the LiDAR subscription with an
        active capture session. Passing ``None`` releases the current preview.
        """
        return self._submit(self._set_live_preview_async(robot_id))

    def set_mapping_preview(self, robot_ids: Iterable[str]) -> Future:
        """Stream individual LiDAR frames for the selected mapping devices."""
        return self._submit(self._set_mapping_preview_async(tuple(dict.fromkeys(robot_ids))))

    def stop_lidar_capture(self, robot_id: str) -> Future:
        return self._submit(self._stop_manual_lidar_capture_async(robot_id))

    async def _start_manual_lidar_capture_async(self, robot_id: str, map_obj, map_pose):
        if robot_id in self._lidar_capture_requests:
            raise RuntimeError(_t("该机器人已有三维采集在执行"))
        self._lidar_capture_requests[robot_id] = asyncio.current_task()
        try:
            await self._start_lidar_capture_async(robot_id, map_obj, map_pose)
        finally:
            self._lidar_capture_requests.pop(robot_id, None)

    async def _cancel_lidar_capture_request(self, robot_id: str):
        task = self._lidar_capture_requests.get(robot_id)
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    async def _stop_manual_lidar_capture_async(self, robot_id: str):
        await self._cancel_lidar_capture_request(robot_id)
        session = self._lidar_sessions.get(robot_id)
        if robot_id in self._lidar_stopping or (session is not None and session["capture"]):
            await self._stop_lidar_capture_async(robot_id)

    async def _set_mapping_preview_async(self, robot_ids: tuple[str, ...]):
        async with self._live_preview_lock:
            await asyncio.gather(*(self._stop_mapping_preview_locked_async(robot_id)
                                   for robot_id in self._mapping_preview.keys() - set(robot_ids)))
            await asyncio.gather(*(self._start_mapping_preview_locked_async(robot_id)
                                   for robot_id in robot_ids if robot_id not in self._mapping_preview))

    async def _start_mapping_preview_locked_async(self, robot_id: str):
        robot = self._robots.get(robot_id)
        if not robot or robot.status != STATUS_CONNECTED or not robot.conn:
            self.mapping_preview_status.emit(robot_id, "waiting")
            return
        if not robot.is_go2:
            self.mapping_preview_status.emit(robot_id, "error")
            return
        self.mapping_preview_status.emit(robot_id, "waiting")
        state = {"timeout": None, "received": False}
        self._mapping_preview[robot_id] = state

        def report_no_data():
            if self._mapping_preview.get(robot_id) is state and not state["received"]:
                self.mapping_preview_status.emit(robot_id, "no_data")

        def on_cloud(points, metadata):
            if self._mapping_preview.get(robot_id) is not state:
                return
            if not state["received"]:
                state["received"] = True
                if state["timeout"] is not None:
                    state["timeout"].cancel()
                self.mapping_preview_status.emit(robot_id, "ready")
            self.mapping_preview_cloud.emit(robot_id, points, metadata)

        state["callback"] = on_cloud
        try:
            await self._attach_lidar_preview(robot_id, on_cloud)
            if not state["received"]:
                state["timeout"] = asyncio.get_running_loop().call_later(3.0, report_no_data)
        except asyncio.CancelledError:
            await self._stop_mapping_preview_locked_async(robot_id)
            raise
        except Exception:
            await self._stop_mapping_preview_locked_async(robot_id)
            self.mapping_preview_status.emit(robot_id, "error")
            logger.exception("[%s] 启动建图点云预览失败", robot.name)

    async def _stop_mapping_preview_locked_async(self, robot_id: str):
        state = self._mapping_preview.pop(robot_id, None)
        if state is not None:
            if state["timeout"] is not None:
                state["timeout"].cancel()
            await self._detach_lidar_preview(robot_id, state["callback"])

    async def _attach_lidar_preview(self, robot_id: str, callback):
        stopping = self._lidar_stopping.get(robot_id)
        if stopping is not None:
            await asyncio.shield(stopping)
        if robot_id not in self._lidar_sessions:
            await self._start_lidar_capture_async(robot_id, _preview_only=True)
        session = self._lidar_sessions.get(robot_id)
        if session is None:
            raise RuntimeError(_t("未连接"))
        session["preview_callbacks"].add(callback)

    async def _detach_lidar_preview(self, robot_id: str, callback):
        session = self._lidar_sessions.get(robot_id)
        if session is not None:
            session["preview_callbacks"].discard(callback)
            if session["preview_only"] and not session["preview_callbacks"]:
                await self._stop_lidar_capture_async(robot_id)

    async def _set_live_preview_async(self, robot_id: Optional[str]):
        async with self._live_preview_lock:
            await self._set_live_preview_locked_async(robot_id)

    async def _set_live_preview_locked_async(self, robot_id: Optional[str]):
        current = next(iter(self._live_preview), None)
        if current and current != robot_id:
            await self._stop_live_preview_locked_async(current)
        if not robot_id:
            return
        if robot_id in self._live_preview:
            return
        robot = self._robots.get(robot_id)
        if not robot or robot.status != STATUS_CONNECTED or not robot.conn:
            self.live_preview_status.emit(robot_id, "camera", "waiting")
            self.live_preview_status.emit(robot_id, "cloud", "waiting")
            return
        conn = robot.conn
        state = {"robot": robot, "conn": conn, "video_task": None,
                 "video_callback": None, "cloud_callback": None, "cloud_timeout": None}
        state["video_size"] = None
        self._live_preview[robot_id] = state
        try:
            video = getattr(conn, "video", None)
            switch = getattr(video, "switchVideoChannel", None)
            if switch is None:
                switch = getattr(conn.datachannel, "switchVideoChannel", None)
            if callable(switch):
                switch(True)

            async def read_track(track):
                try:
                    while self._live_preview.get(robot_id) is state:
                        frame = await track.recv()
                        array = frame.to_ndarray(format="rgb24")
                        height, width = array.shape[:2]
                        if state["video_size"] != (width, height):
                            state["video_size"] = (width, height)
                            logger.info("[%s] 摄像头源分辨率=%dx%d", robot.name, width, height)
                        image = QImage(array.data, width, height,
                                        int(array.strides[0]),
                                        QImage.Format.Format_RGB888).copy()
                        self.live_preview_frame.emit(robot_id, image)
                except asyncio.CancelledError:
                    raise
                except Exception as exc:
                    logger.debug("[%s] 摄像头预览结束：%s", robot.name, exc)
                    if self._live_preview.get(robot_id) is state:
                        self.live_preview_status.emit(robot_id, "camera", "error")

            callback = read_track
            state["video_callback"] = callback
            if video is not None and callable(getattr(video, "add_track_callback", None)):
                state["video_task"] = video.add_track_callback(callback)
            else:
                receivers = getattr(getattr(conn, "pc", None), "getReceivers", lambda: [])()
                track = next((item.track for item in receivers
                              if getattr(getattr(item, "track", None), "kind", None) == "video"), None)
                if track is not None:
                    state["video_task"] = asyncio.create_task(read_track(track))
                else:
                    self.live_preview_status.emit(robot_id, "camera", "no_data")

            if robot.is_go2:
                loop = asyncio.get_running_loop()
                last_frame_packets = None
                interrupted = False

                def report_cloud_timeout():
                    nonlocal interrupted
                    state["cloud_timeout"] = None
                    if self._live_preview.get(robot_id) is not state:
                        return
                    interrupted = True
                    session = self._lidar_sessions.get(robot_id)
                    status = "stalled" if last_frame_packets is not None else "no_data"
                    logger.warning(
                        "[%s] 主界面点云超时 status=%s lidar_callbacks=%s empty_frames=%s "
                        "replayed_frames=%s invalid_frames=%s callbacks_since_last_frame=%s",
                        robot.name, status,
                        session["lidar_callbacks"] if session else None,
                        session["empty_frames"] if session else None,
                        session["replayed_frames"] if session else None,
                        session["invalid_frames"] if session else None,
                        (session["lidar_callbacks"] - last_frame_packets
                         if session and last_frame_packets is not None else None),
                    )
                    self.live_preview_status.emit(robot_id, "cloud", status)

                def cloud_callback(points, metadata):
                    nonlocal last_frame_packets, interrupted
                    if self._live_preview.get(robot_id) is not state:
                        return
                    if last_frame_packets is None or interrupted:
                        logger.info("[%s] 主界面收到点云 status=%s frame=%s points=%d",
                                    robot.name, "resumed" if interrupted else "first_frame",
                                    metadata.frame_id, len(points))
                    interrupted = False
                    last_frame_packets = self._lidar_sessions[robot_id]["lidar_callbacks"]
                    if state["cloud_timeout"] is not None:
                        state["cloud_timeout"].cancel()
                    state["cloud_timeout"] = loop.call_later(_LIVE_CLOUD_TIMEOUT, report_cloud_timeout)
                    self.live_preview_cloud.emit(robot_id, points)

                state["cloud_callback"] = cloud_callback
                await self._attach_lidar_preview(robot_id, cloud_callback)
                if state["cloud_timeout"] is None:
                    state["cloud_timeout"] = loop.call_later(_LIVE_CLOUD_TIMEOUT, report_cloud_timeout)
            else:
                self.live_preview_status.emit(robot_id, "cloud", "no_data")
        except asyncio.CancelledError:
            await self._stop_live_preview_locked_async(robot_id)
            raise
        except Exception:
            await self._stop_live_preview_locked_async(robot_id)
            self.live_preview_status.emit(robot_id, "camera", "error")
            self.live_preview_status.emit(robot_id, "cloud", "error")
            logger.exception("[%s] 启动传感器预览失败", robot.name)

    async def _stop_live_preview_async(self, robot_id: str):
        async with self._live_preview_lock:
            await self._stop_live_preview_locked_async(robot_id)

    async def _stop_live_preview_locked_async(self, robot_id: str):
        state = self._live_preview.pop(robot_id, None)
        if not state:
            return
        if state["cloud_timeout"] is not None:
            state["cloud_timeout"].cancel()
        video_tasks = set()
        task = state.get("video_task")
        if task:
            task.cancel()
            video_tasks.add(task)
        callback = state.get("cloud_callback")
        if callback is not None:
            await self._detach_lidar_preview(robot_id, callback)
        video = getattr(state["conn"], "video", None)
        remove_track_callback = getattr(video, "remove_track_callback", None)
        if callable(remove_track_callback) and state.get("video_callback"):
            tasks = remove_track_callback(state["video_callback"])
            if tasks:
                video_tasks.update(tasks)
        if video_tasks:
            await asyncio.gather(*video_tasks, return_exceptions=True)
        switch = getattr(video, "switchVideoChannel", None)
        if switch is None:
            switch = getattr(state["conn"].datachannel, "switchVideoChannel", None)
        if callable(switch):
            try:
                switch(False)
            except Exception:
                pass

    async def _start_lidar_capture_async(self, robot_id: str, map_obj=None,
                                         map_pose=None, _preview_only: bool = False):
        from lidar_mapping import PointCloudMap, parse_native_lidar_message, parse_pose_message

        while (transition := self._lidar_starting.get(robot_id)
               or self._lidar_stopping.get(robot_id)) is not None:
            await asyncio.shield(transition)
        robot = self._robots.get(robot_id)
        if not robot or not robot.is_go2:
            raise RuntimeError(_t("三维建图仅支持 Go2"))
        if robot.status != STATUS_CONNECTED or not robot.conn:
            raise RuntimeError(_t("未连接"))
        existing = self._lidar_sessions.get(robot_id)
        if existing is not None:
            if not _preview_only and existing.get("preview_only"):
                existing["preview_only"] = False
                existing["capture"] = True
                existing["map"] = map_obj if map_obj is not None else PointCloudMap.full_resolution()
                existing["map_pose"] = tuple(map_pose) if map_pose is not None else None
                existing["frame_id"] = None
                existing["frames"] = existing["points"] = existing["discarded_frames"] = 0
                existing["frame_change_reported"] = False
                existing["capture_started"] = time.monotonic()
                self.lidar_capture_status.emit(robot_id, existing["map"], True,
                                               _t("已开始采集，请手动绕场移动机器人"))
                return
            if _preview_only:
                return
            raise RuntimeError(_t("该机器人已有三维采集在执行"))
        if (robot_id in self._lidar_starting or robot_id in self._lidar_stopping):
            raise RuntimeError(_t("该机器人已有三维采集在执行"))

        conn = robot.conn
        pub = conn.datachannel.pub_sub
        datachannel = conn.datachannel
        lidar_topic = RTC_TOPIC["ULIDAR_ARRAY"]
        clock_connection, clock = self._lidar_clocks.get(robot_id, (None, None))
        if clock_connection is not conn:
            clock = LidarSourceClock()
            self._lidar_clocks[robot_id] = conn, clock
        session = {
            "conn": conn,
            "datachannel": datachannel,
            "pub": pub,
            "map": map_obj if map_obj is not None else PointCloudMap.full_resolution(),
            "map_pose": tuple(map_pose) if map_pose is not None else None,
            "frames": 0,
            "points": 0,
            "last_emit": 0.0,
            "previous_decoder": getattr(datachannel, "decoder", None),
            "on_lidar": None,
            "on_robot_pose": None,
            "robot_pose_samples": {},
            "frame_id": None,
            "discarded_frames": 0,
            "frame_change_reported": False,
            "traffic_saving_disabled": False,
            "preview_only": bool(_preview_only),
            "capture": not _preview_only,
            "preview_callbacks": set(),
            "last_preview_emit": 0.0,
            "last_resolution_m": None,
            "capture_started": time.monotonic(),
            "lidar_callbacks": 0,
            "empty_frames": 0,
            "replayed_frames": 0,
            "invalid_frames": 0,
        }

        def on_lidar(message):
            if (self._lidar_sessions.get(robot_id) is not session
                    or self._robots.get(robot_id) is not robot or robot.conn is not conn):
                return
            now = time.monotonic()
            session["lidar_callbacks"] += 1
            try:
                points, parsed = parse_native_lidar_message(message)
                if points is None or len(points) == 0:
                    session["empty_frames"] += 1
                    return
                source_frame_id = parsed.get("frame_id")
                frame_id = str(source_frame_id or "").strip().lower()
                metadata = clock.observe(
                    frame_id=frame_id, source_frame_id=source_frame_id,
                    stamp=parsed.get("stamp"), pose=parsed.get("pose"),
                    received=now, connection=conn, resolution_m=parsed.get("resolution"))
                if metadata is None:
                    session["replayed_frames"] += 1
                    logger.debug("[%s] Dropped replayed LiDAR stamp %r", robot.name, parsed.get("stamp"))
                    return
                world_frame = frame_id in {"odom", "map", "world"}
                if world_frame:
                    pose = metadata.pose
                    sample = session["robot_pose_samples"].get(frame_id)
                    if pose is None and sample is not None:
                        pose_received, recent_pose = sample
                        captured = metadata.captured_monotonic
                        if captured is None:
                            captured = now
                        if (now - pose_received <= _LIDAR_POSE_MAX_AGE_S
                                and abs(captured - pose_received) <= _LIDAR_POSE_MAX_AGE_S):
                            pose = recent_pose
                    if pose is not None:
                        x, y, z, yaw = pose
                        center = (
                            x - _GO2_LIDAR_FORWARD_OFFSET_M * math.cos(yaw),
                            y - _GO2_LIDAR_FORWARD_OFFSET_M * math.sin(yaw),
                            z,
                        )
                        metadata = replace(metadata, robot_center=center, pose=pose)
                if metadata.resolution_m != session["last_resolution_m"]:
                    session["last_resolution_m"] = metadata.resolution_m
                    logger.info("[%s] LiDAR source resolution_m=%r frame=%s",
                                robot.name, metadata.resolution_m, frame_id)
                if session["preview_callbacks"] and now - session["last_preview_emit"] >= 0.25:
                    session["last_preview_emit"] = now
                    points.setflags(write=False)
                    for preview_callback in tuple(session["preview_callbacks"]):
                        try:
                            preview_callback(points, metadata)
                        except Exception:
                            logger.debug("[%s] 点云预览回调失败", robot.name, exc_info=True)
                if session["preview_only"]:
                    session["frames"] += 1
                    session["points"] += len(points)
                    return
                if (metadata.captured_monotonic is not None
                        and metadata.captured_monotonic < session["capture_started"]):
                    return
                if not world_frame:
                    session["discarded_frames"] += 1
                    if session["discarded_frames"] == 1:
                        self.lidar_capture_status.emit(
                            robot_id, session["map"], True,
                            _t("已跳过不支持的雷达坐标帧：{frame}", frame=frame_id or "未标注"))
                    return
                if session["frame_id"] is None:
                    session["frame_id"] = frame_id
                elif session["frame_id"] != frame_id:
                    session["discarded_frames"] += 1
                    if not session["frame_change_reported"]:
                        session["frame_change_reported"] = True
                        self.lidar_capture_status.emit(
                            robot_id, session["map"], True,
                            _t("坐标帧发生变化，已跳过：{frame}", frame=frame_id))
                    return
                if getattr(session["map"], "coordinate_frame", None) is None:
                    session["map"].coordinate_frame = frame_id
                session["map"].add_frame(points, pose=session["map_pose"])
                diagnostics = metadata.diagnostics()
                previous_capture = getattr(session["map"], "capture_metadata", {})
                resolutions = previous_capture.get("source_resolutions_m", ())
                if metadata.resolution_m is not None and metadata.resolution_m not in resolutions:
                    resolutions = tuple(sorted((*resolutions, metadata.resolution_m)))
                session["map"].capture_metadata = {
                    "first": previous_capture.get("first", diagnostics),
                    "last": diagnostics,
                    "source_frames": session["frames"] + 1,
                    "source_resolutions_m": resolutions,
                }
                session["frames"] += 1
                session["points"] += len(points)
                if session["frames"] == 1 and session["discarded_frames"]:
                    self.lidar_capture_status.emit(
                        robot_id, session["map"], True, _t("已收到注册坐标帧，正在累计"))
                if session["capture"] and now - session["last_emit"] >= 0.25:
                    session["last_emit"] = now
                    self.lidar_capture_frame.emit(
                        robot_id, session["map"], len(points), session["map"].point_count)
            except Exception as exc:
                session["invalid_frames"] += 1
                logger.debug("[%s] LiDAR 帧解析失败：%s", robot.name, exc)

        def on_robot_pose(message):
            if (self._lidar_sessions.get(robot_id) is not session
                    or self._robots.get(robot_id) is not robot or robot.conn is not conn):
                return
            try:
                pose = parse_pose_message(message)
                if pose is None:
                    return
                payload = message.get("data", message)
                header = payload.get("header", {}) if isinstance(payload, dict) else {}
                frame = payload.get("frame_id") if isinstance(payload, dict) else None
                frame = frame or (header or {}).get("frame_id") or "odom"
                frame = str(frame).strip().lower()
                if frame in {"odom", "map", "world"}:
                    session["robot_pose_samples"][frame] = (time.monotonic(), pose)
            except (AttributeError, KeyError, TypeError, ValueError, IndexError, OverflowError):
                return

        session["on_lidar"] = on_lidar
        session["on_robot_pose"] = on_robot_pose
        stream_started = False
        self._lidar_starting[robot_id] = asyncio.current_task()
        try:
            # The default decoder produces a triangle mesh.  Native decoding gives us
            # Nx3 points suitable for PCD export and offline registration.
            datachannel.set_decoder(decoder_type="native")
            try:
                session["traffic_saving_disabled"] = True
                applied = await asyncio.wait_for(
                    datachannel.disableTrafficSaving(True), timeout=3.0)
                if applied is False:
                    logger.info("[%s] 设备拒绝关闭雷达流量节省模式，使用当前点云流", robot.name)
            except Exception as exc:
                logger.info("[%s] 关闭雷达流量节省模式失败，继续采集：%s", robot.name, exc)
            if (self._robots.get(robot_id) is not robot or robot.conn is not conn
                    or robot.status != STATUS_CONNECTED
                    or datachannel.pub_sub.channel.readyState != "open"):
                raise RuntimeError(_t("未连接"))
            if lidar_topic in pub.subscriptions:
                raise RuntimeError(_t("雷达数据已被其它采集会话占用"))

            self._lidar_sessions[robot_id] = session
            self._add_shared_topic_callback(pub, RTC_TOPIC["ROBOTODOM"], on_robot_pose)
            pub.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"], "on")
            stream_started = True
            pub.subscribe(lidar_topic, on_lidar)
            if not _preview_only:
                self.lidar_capture_status.emit(robot_id, session["map"], True,
                                               _t("已开始采集，请手动绕场移动机器人"))
            logger.info("[%s] %s", robot.name, "点云预览已开始" if _preview_only else "三维采集已开始")
        except BaseException:
            self._lidar_sessions.pop(robot_id, None)
            for topic, callback in ((lidar_topic, session["on_lidar"]),):
                if pub.subscriptions.get(topic) is callback:
                    pub.subscriptions.pop(topic, None)
                    if pub.channel.readyState == "open":
                        try:
                            pub.unsubscribe(topic)
                        except Exception as exc:
                            logger.debug("取消雷达订阅失败：%s", exc)
            if stream_started and pub.channel.readyState == "open":
                try:
                    pub.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"], "off")
                except Exception as exc:
                    logger.debug("关闭雷达数据流失败：%s", exc)
            if conn.datachannel is datachannel:
                datachannel.decoder = session["previous_decoder"]
            self._remove_shared_topic_callback(pub, RTC_TOPIC["ROBOTODOM"], on_robot_pose)
            if session["traffic_saving_disabled"]:
                try:
                    await asyncio.wait_for(datachannel.disableTrafficSaving(False), timeout=1.0)
                except Exception as exc:
                    logger.debug("[%s] 恢复雷达流量节省模式失败：%s", robot.name, exc)
            raise
        finally:
            self._lidar_starting.pop(robot_id, None)

    async def _stop_lidar_capture_async(self, robot_id: str):
        current_task = asyncio.current_task()
        stopping = self._lidar_stopping.get(robot_id)
        if stopping and stopping is not current_task:
            await asyncio.gather(stopping, return_exceptions=True)
            return
        starting = self._lidar_starting.get(robot_id)
        if starting and starting is not current_task:
            starting.cancel()
            await asyncio.gather(starting, return_exceptions=True)
        session = self._lidar_sessions.pop(robot_id, None)
        if not session:
            return
        if session["preview_callbacks"]:
            self._lidar_sessions[robot_id] = session
            if session["capture"]:
                session["capture"] = False
                session["preview_only"] = True
                self.lidar_capture_status.emit(
                    robot_id, session["map"], False, _t("三维采集已停止"))
            return
        self._lidar_stopping[robot_id] = current_task
        pub = session["pub"]
        conn = session["conn"]
        lidar_topic = RTC_TOPIC["ULIDAR_ARRAY"]
        try:
            if pub.subscriptions.get(lidar_topic) is session["on_lidar"]:
                pub.subscriptions.pop(lidar_topic, None)
                if pub.channel.readyState == "open":
                    try:
                        pub.unsubscribe(lidar_topic)
                    except Exception as exc:
                        logger.debug("取消雷达订阅失败：%s", exc)
        finally:
            try:
                previous_decoder = session.get("previous_decoder")
                if getattr(conn, "datachannel", None) is session["datachannel"]:
                    session["datachannel"].decoder = previous_decoder
                if pub.channel.readyState == "open":
                    try:
                        pub.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"], "off")
                    except Exception as exc:
                        logger.debug("关闭雷达数据流失败：%s", exc)
                try:
                    await asyncio.wait_for(
                        session["datachannel"].disableTrafficSaving(False), timeout=1.0)
                except Exception as exc:
                    logger.debug("恢复雷达流量节省模式失败：%s", exc)
                if session["capture"]:
                    self.lidar_capture_status.emit(
                        robot_id, session["map"], False,
                        _t("三维采集已停止，共 {frames} 帧，{points} 个原始点",
                           frames=session["frames"], points=session["points"]))
                logger.info("[%s] %s，frames=%d points=%d",
                            robot.name if (robot := self._robots.get(robot_id)) else robot_id,
                            "点云预览已停止" if session["preview_only"] else "三维采集已停止",
                            session["frames"], session["points"])
            finally:
                self._remove_shared_topic_callback(
                    pub, RTC_TOPIC["ROBOTODOM"], session.get("on_robot_pose"))
                self._lidar_stopping.pop(robot_id, None)

    def g1_ids_among(self, robot_ids: List[str]) -> List[str]:
        """筛出 robot_ids 里的 G1，UI 用来判断要不要在急停前弹二次确认。"""
        return [rid for rid in robot_ids
                if (r := self._robots.get(rid)) and r.is_g1]

    def emergency_stop_go2(self, robot_ids: List[str]):
        """Go2 急停（发零值摇杆 + StopMove+Damp），安全，无需二次确认，优先级最高。"""
        logger.info("🚨 Go2 紧急停止 → %s", robot_ids)
        self._submit_motion_stop(robot_ids, self._emergency_stop_go2_async, _t("已请求急停"))

    def emergency_stop_g1(self, robot_ids: List[str]):
        """G1 急停（切阻尼）——**调用前必须已经过用户二次确认**，见 _emergency_stop_g1_async
        的风险说明（走跑中被切阻尼会直接摔倒，和 Go2 不是一个风险量级）。"""
        logger.info("🚨 G1 紧急停止（切阻尼，未验证安全性）→ %s", robot_ids)
        self._submit_motion_stop(robot_ids, self._emergency_stop_g1_async, _t("已确认 G1 急停请求"), go2=False)

    def emergency_stop_robots(self, robot_ids: List[str]):
        """兼容旧调用方保留的名字，现在只做 Go2 部分（安全）。G1 请显式调用
        emergency_stop_g1（走"先弹二次确认再执行"的流程，不能在这里顺手一起发）。"""
        self.emergency_stop_go2(robot_ids)

    def emergency_stop_all_go2(self):
        """紧急停止所有已连接 Go2（编排播放器急停用，安全部分）。"""
        all_ids = [
            rid for rid, r in self._robots.items()
            if r.status == STATUS_CONNECTED and r.is_go2
        ]
        if all_ids:
            logger.info("🚨 全体 Go2 紧急停止 → %d 台", len(all_ids))
            self._submit_motion_stop(all_ids, self._emergency_stop_go2_async, _t("已请求急停"))
        else:
            logger.info("🚨 全体 Go2 紧急停止：当前无已连接 Go2")

    def emergency_stop_all_g1(self):
        """紧急停止所有已连接 G1（编排播放器急停用，风险部分）——调用前 UI 必须已经过
        用户二次确认，别直接绑到按钮上。"""
        all_ids = [
            rid for rid, r in self._robots.items()
            if r.status == STATUS_CONNECTED and r.is_g1
        ]
        if all_ids:
            logger.info("🚨 全体 G1 紧急停止（切阻尼，未验证安全性）→ %d 台", len(all_ids))
            self._submit_motion_stop(all_ids, self._emergency_stop_g1_async, _t("已确认 G1 急停请求"), go2=False)
        else:
            logger.info("🚨 全体 G1 紧急停止：当前无已连接 G1")

    def stop_choreography(self, robot_ids: List[str]):
        self._submit_motion_stop(robot_ids, self._stop_choreography_async, _t("已请求停止"))

    async def _stop_choreography_async(self, robot_ids: List[str], *, stop_context=None):
        # Cancel the formation loop before the normal StopMove/mode reset so
        # its periodic Move command cannot race with choreography cleanup.
        await asyncio.gather(*(self._stop_relative_position_holds_for_robot(rid) for rid in robot_ids))
        await self._stop_go2_actions_async(robot_ids, stop_context=stop_context)

    def stop_go2_actions(self, robot_ids: List[str]):
        """停止 Go2 当前动作并恢复可控站立。"""
        self._submit_motion_stop(robot_ids, self._stop_go2_actions_async, _t("已请求停止"))

    def send_g1_arm_action(self, robot_ids: List[str], action_data: int, *, context=None):
        if self._rec_hook:
            self._rec_hook("arm", list(robot_ids), action_data=action_data)
        ids = list(robot_ids)
        self._submit(self._send_g1_arm_action_async(ids, action_data, tickets=self._command_context(ids, context)))

    def send_g1_switch_mode(self, robot_ids: List[str], mode_data: int, *, context=None):
        if self._rec_hook:
            self._rec_hook("g1_mode", list(robot_ids), mode_data=mode_data)
        ids = list(robot_ids)
        self._submit(self._send_g1_switch_mode_async(ids, mode_data, tickets=self._command_context(ids, context)))

    def send_vui_color(self, robot_ids: List[str], color: str, duration: int = 5):
        self._submit(self._send_go2_vui_async(
            list(robot_ids), 1007, {"color": color, "time": duration}))

    def send_vui_brightness(self, robot_ids: List[str], level: int):
        self._submit(self._send_go2_vui_async(
            list(robot_ids), 1005, {"brightness": level}))

    def send_motion_mode(self, robot_ids: List[str], mode: str):
        ids = list(robot_ids)
        self._submit(self._send_go2_motion_mode_async(ids, mode, tickets=self._command_context(ids)))

    # ── 音频控制（AudioHub）──

    @staticmethod
    def next_audio_list_request_id() -> int:
        return next(_audio_list_request_ids)

    def fetch_audio_list(self, robot_id: str, request_id: int = 0):
        """获取指定机器人上的音频列表（结果通过 audio_list_result 信号返回）。"""
        self._submit(self._fetch_audio_list_async(robot_id, request_id))

    def play_audio(self, robot_ids: List[str], audio_uuid: str, audio_name: str):
        """在指定机器人上播放音频。"""
        self._submit(self._play_audio_async(list(robot_ids), audio_uuid, audio_name))

    def play_audio_until_finished(self, robot_id: str, audio_uuid: str,
                                  limit_ms: int = 0) -> Future:
        return self._submit(self._play_audio_until_finished_async(robot_id, audio_uuid, limit_ms))

    def pause_audio(self, robot_ids: List[str]):
        """暂停音频播放。"""
        self._submit(self._pause_audio_async(list(robot_ids)))

    def resume_audio(self, robot_ids: List[str]):
        """恢复音频播放。"""
        self._submit(self._resume_audio_async(list(robot_ids)))

    def upload_audio(self, robot_id: str, file_path: str):
        """上传音频文件到机器人（MP3 自动转 WAV）。"""
        self._submit(self._upload_audio_async(robot_id, file_path))

    def cancel_audio_upload(self, robot_id: str):
        self._submit(self._cancel_audio_upload_async(robot_id))

    def delete_audio(self, robot_id: str, audio_uuid: str, audio_name: str):
        self._submit(self._delete_audio_async(robot_id, audio_uuid, audio_name))

    def scan_network(self, timeout: float = 3.0):
        self._submit(self._scan_network_async(timeout))

    @staticmethod
    def detect_type_from_sn(sn: str) -> Optional[str]:
        upper = sn.upper()
        for p in GO2_SN_PREFIXES:
            if upper.startswith(p):
                return ROBOT_TYPE_GO2
        for p in G1_SN_PREFIXES:
            if upper.startswith(p):
                return ROBOT_TYPE_G1
        return None

    # ── 内部异步实现 ──

    async def _connect_robot(self, robot_id: str):
        robot = self._robots.get(robot_id)
        if not robot:
            return
        connection_gen = self._connection_gen.get(robot_id, 0)
        addr = robot.ip or robot.sn or "?"

        # 等待同 IP/SN 的旧连接清理完成，避免端口冲突（最多等 5 秒）
        cleanup_key = robot.ip or robot.sn or robot_id
        if cleanup_key in self._pending_cleanup:
            self._log(f"⏳ 等待旧连接释放 [{robot.name}]…")
            for _ in range(50):
                if cleanup_key not in self._pending_cleanup:
                    break
                await asyncio.sleep(0.1)
            # 如果超时仍未清理，强制移除并短暂等待
            if cleanup_key in self._pending_cleanup:
                logger.warning("旧连接清理超时，强制继续 [key=%s]", cleanup_key)
                self._pending_cleanup.pop(cleanup_key, None)
                await asyncio.sleep(0.5)

        try:
            self._log(f"⏳ 正在连接 [{robot.name}] ({robot.robot_type}) @ {addr}…")

            aes_key = robot.aes_128_key or None
            if robot.ip:
                conn = UnitreeWebRTCConnection(
                    WebRTCConnectionMethod.LocalSTA, ip=robot.ip,
                    aes_128_key=aes_key)
            elif robot.sn:
                conn = UnitreeWebRTCConnection(
                    WebRTCConnectionMethod.LocalSTA, serialNumber=robot.sn,
                    aes_128_key=aes_key)
            else:
                raise ValueError("没有提供 IP 或 SN，无法连接")

            if robot.token:
                conn.token = robot.token

            await asyncio.wait_for(conn.connect(), timeout=15.0)
            if (self._robots.get(robot_id) is not robot
                    or self._connection_gen.get(robot_id, 0) != connection_gen):
                try:
                    await conn.disconnect()
                except Exception:
                    pass
                return
            robot.conn = conn

            # 等待数据通道就绪
            await asyncio.sleep(1.2)

            if (self._robots.get(robot_id) is not robot
                    or self._connection_gen.get(robot_id, 0) != connection_gen):
                try:
                    await conn.disconnect()
                except Exception:
                    pass
                if robot.conn is conn:
                    robot.conn = None
                return
            robot.status    = STATUS_CONNECTED
            robot.error_msg = ""
            self._start_avoidance_session(robot)
            self._log(f"✅ [{robot.name}] 连接成功！"
                      f"  IP={addr}  type={robot.robot_type}")
            self.robot_status_changed.emit(robot_id, STATUS_CONNECTED, "")

            if robot.is_go2:
                await self._setup_go2_monitoring(robot_id)
            elif robot.is_g1:
                await self._setup_g1_monitoring(robot_id)

            gen = self._watchdog_gen.get(robot_id, 0) + 1
            self._watchdog_gen[robot_id] = gen
            asyncio.ensure_future(self._connection_watchdog(robot_id, gen))

        except asyncio.TimeoutError:
            msg = _t("连接超时（15 秒），请检查 {addr} 是否在线", addr=addr)
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except AesKeyRequiredError:
            msg = _t("此机器人为新固件 (data2=3)，需要 AES-128 密钥。"
                     "请打开机器人编辑，从云端拉取 AES 密钥。")
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except AesKeyRejectedError as e:
            msg = _t("AES 密钥不匹配（机器人重置/重置 SN 后会重新分配）。"
                     "请重新从云端拉取。详情：{err}", err=e)
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except LocalSignalingPortError as e:
            msg = _t("无法连接机器人 9991/8081 端口，请检查电源 / 网络（{err}）", err=e)
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except RobotBusyError:
            msg = _t("机器人已被其它客户端占用（手机 APP 等），请断开后重试")
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except (NoSdpAnswerError, DataChannelTimeoutError) as e:
            msg = _t("握手超时，机器人可能掉线：{err}", err=e)
            self._log(f"❌ [{robot.name}] {msg}", "error")
            self._set_error(robot_id, msg, connection_gen)
        except ConnectionError as e:
            # 库返回的明确连接错误（旧 API / 兜底）
            self._log(f"❌ [{robot.name}] {e}", "error")
            self._set_error(robot_id, str(e), connection_gen)
        except ValueError as e:
            self._log(f"❌ [{robot.name}] 配置错误：{e}", "error")
            self._set_error(robot_id, str(e), connection_gen)
        except Exception as e:
            logger.exception("[%s] 连接异常详情", robot.name)
            self._log(f"❌ [{robot.name}] 连接异常：{type(e).__name__}: {e}", "error")
            self._set_error(robot_id, _t("连接失败：{err}", err=e), connection_gen)

    def _set_error(self, robot_id: str, msg: str, connection_gen: Optional[int] = None):
        robot = self._robots.get(robot_id)
        if connection_gen is not None and self._connection_gen.get(robot_id, 0) != connection_gen:
            return
        if robot:
            robot.status    = STATUS_ERROR
            robot.error_msg = msg
            self._drop_connection_monitors(robot)
        self.robot_status_changed.emit(robot_id, STATUS_ERROR, msg)
        if (robot_id in self._lidar_sessions or robot_id in self._lidar_starting
                or robot_id in self._lidar_stopping):
            asyncio.ensure_future(self._stop_robot_sensor_sessions_async(robot_id))

    async def _setup_go2_monitoring(self, robot_id: str):
        self._subscribe_battery(robot_id, RTC_TOPIC["LOW_STATE"], "bms_state", "soc")

    async def _setup_g1_monitoring(self, robot_id: str):
        # G1 reports a percentage directly at data.soc.
        self._subscribe_battery(robot_id, RTC_TOPIC.get("LF_BMS_STATE", "rt/lf/bmsstate"), "soc")

    def _subscribe_battery(self, robot_id: str, topic: str, *path: str):
        with self._lock:
            robot = self._robots.get(robot_id)
            if not robot or robot.status != STATUS_CONNECTED or robot.conn is None:
                return
            conn = robot.conn
            # The SDK can reuse conn on reconnect. Old callbacks must not
            # repopulate the new session's battery, even on the same object.
            session = robot._battery_session = object()
            robot.battery = None
            robot._manual_stick = None
            robot._last_manual_stick = None

        def on_battery(message):
            # Reuse the existing Go2 low-state stream even on frames where
            # the battery percentage has not changed. No extra device writes.
            if robot.is_go2 and robot._manual_stick is not None:
                motion = self.motion_status(robot_id)
                with self._lock:
                    entry = robot._manual_stick
                    if (entry is not None and motion.owner == "manual" and entry[0] == motion.generation
                            and robot._battery_session is session and robot.conn is conn
                            and robot.status == STATUS_CONNECTED and self._robots.get(robot_id) is robot):
                        entry[1].observe(message, time.monotonic())
            soc = get_nested_field(message, "data", *path)
            if isinstance(soc, str):
                soc = soc.strip()
                if not soc.isascii() or not soc.isdecimal() or len(soc) > 3:
                    return
                soc = int(soc)
            if type(soc) not in (int, float) or not 0 <= soc <= 100:
                return
            pct = int(soc)
            with self._lock:
                if (self._robots.get(robot_id) is not robot or robot.conn is not conn
                        or robot.status != STATUS_CONNECTED or robot._battery_session is not session
                        or robot.battery == pct):
                    return
                robot.battery = pct
            self.robot_battery_updated.emit(robot_id, pct)
            logger.debug("[%s] 电量=%d%%", robot.name, pct)

        try:
            conn.datachannel.pub_sub.subscribe(topic, on_battery)
            logger.info("[%s] 已订阅电量 %s", robot.name, topic)
        except Exception as exc:
            logger.warning("[%s] 订阅电量 %s 失败: %s", robot.name, topic, exc)

    async def _connection_watchdog(self, robot_id: str, gen: int):
        await asyncio.sleep(5)
        while robot_id in self._robots:
            # 代际检查：如果有新的看门狗产生，旧的自动退出
            if self._watchdog_gen.get(robot_id) != gen:
                logger.debug("[watchdog] robot_id=%s gen=%d 已过期，退出",
                             robot_id, gen)
                return

            robot = self._robots.get(robot_id)
            if not robot:
                break

            if robot.status == STATUS_CONNECTED and robot.conn:
                try:
                    pc = robot.conn.pc
                    if pc and pc.connectionState in ("disconnected", "failed", "closed"):
                        msg = f"WebRTC 连接中断（{pc.connectionState}）"
                        self._log(f"⚠️ [{robot.name}] {msg}，启动自动重连…", "warning")
                        robot.status    = STATUS_RECONNECTING
                        robot.error_msg = msg
                        self._drop_connection_monitors(robot)
                        self.robot_status_changed.emit(
                            robot_id, STATUS_RECONNECTING, msg)
                        await self._attempt_reconnect(robot_id)
                        return
                except Exception as e:
                    logger.debug("[%s] watchdog 检查异常: %s", robot.name, e)

            await asyncio.sleep(5)

    async def _attempt_reconnect(self, robot_id: str, max_attempts: int = 3, connection_gen=None):
        robot = self._robots.get(robot_id)
        if not robot:
            return
        if connection_gen is None:
            connection_gen = self._connection_gen.get(robot_id, 0)

        def current():
            return (self._robots.get(robot_id) is robot
                    and self._connection_gen.get(robot_id, 0) == connection_gen)

        if not current():
            return
        self._drop_connection_monitors(robot)
        await self._stop_robot_sensor_sessions_async(robot_id)
        await self._cancel_precision_move_async(robot_id)

        for attempt in range(1, max_attempts + 1):
            if not current():
                return

            msg = f"重连中 ({attempt}/{max_attempts})…"
            self._log(f"🔄 [{robot.name}] {msg}", "info")
            robot.status    = STATUS_RECONNECTING
            robot.error_msg = msg
            self.robot_status_changed.emit(robot_id, STATUS_RECONNECTING, msg)

            try:
                if not robot.ip and robot.sn:
                    scanned = await asyncio.get_event_loop().run_in_executor(
                        None, lambda: _do_multicast_scan(2.0))
                    if not current():
                        return
                    if robot.sn in scanned:
                        new_ip = scanned[robot.sn]
                        logger.info("[%s] 重扫到新 IP=%s", robot.name, new_ip)
                        robot.ip   = new_ip
                        robot.conn = None
                        # 持久化新 IP（ConfigManager 由外部持有，这里仅更新内存）
                        if hasattr(self, '_config') and self._config:
                            self._config.save_robot(
                                name=robot.name,
                                robot_type=robot.robot_type,
                                ip=new_ip,
                                sn=robot.sn
                            )

                if robot.conn:
                    # 如果底层 PC 已彻底关闭，直接创建新连接（不能 reconnect 死连接）
                    pc_state = None
                    try:
                        pc = robot.conn.pc
                        pc_state = pc.connectionState if pc else None
                    except Exception:
                        pass
                    if pc_state in ("failed", "closed"):
                        logger.info("[%s] 旧连接已死（%s），创建新连接", robot.name, pc_state)
                        try:
                            await robot.conn.disconnect()
                        except Exception:
                            pass
                        if not current():
                            return
                        robot.conn = None
                        await self._connect_robot(robot_id)
                        # _connect_robot 内部处理了异常，检查结果决定是否重试
                        if robot.status == STATUS_CONNECTED:
                            return
                        raise ConnectionError("新建连接失败")
                    # Bug4 修复：不用 wait_for，直接 await 避免 Future cancelled 问题
                    conn = robot.conn
                    await conn.reconnect()
                    if not current() or robot.conn is not conn:
                        return
                    # The SDK has a new session behind the very same Python
                    # object. Revoke old inputs BEFORE advertising it online.
                    self._motion.transition(robot_id, conn, "idle", _t("连接已变化"))
                else:
                    await self._connect_robot(robot_id)
                    if robot.status == STATUS_CONNECTED:
                        return
                    raise ConnectionError("新建连接失败")

                robot.status    = STATUS_CONNECTED
                robot.error_msg = ""
                self._start_avoidance_session(robot)
                self._log(f"✅ [{robot.name}] 重连成功")
                self.robot_status_changed.emit(robot_id, STATUS_CONNECTED, "")

                if robot.is_go2:
                    await self._setup_go2_monitoring(robot_id)
                elif robot.is_g1:
                    await self._setup_g1_monitoring(robot_id)
                gen = self._watchdog_gen.get(robot_id, 0) + 1
                self._watchdog_gen[robot_id] = gen
                asyncio.ensure_future(self._connection_watchdog(robot_id, gen))
                return

            except Exception as e:
                logger.warning("[%s] 重连第 %d 次失败: %s", robot.name, attempt, e)
                await asyncio.sleep(3)

        msg = f"重连 {max_attempts} 次均失败，请检查设备是否在线"
        self._log(f"❌ [{robot.name}] {msg}", "error")
        self._set_error(robot_id, msg, connection_gen)

    # ─────────────── 指令实现 ───────────────
    # ⚠️ 核心规则：
    #   - 每个机器人独立构建 options dict（不共享对象）。
    #   - 使用 asyncio.gather(return_exceptions=True) 并发发送。

    async def _send_sport_cmd_async(self, robot_ids, api_id, parameter, *, tickets, orders,
                                    preempt_hold: bool = True):
        """Ordinary manual sport requests, with per-device submit/ack/follow-up ordering."""
        cmd_name = next((k for k, v in SPORT_CMD.items() if v == api_id), str(api_id))
        if preempt_hold and set(robot_ids).intersection(
                self._relative_position_hold_robots.get("manual", ())):
            await self._stop_relative_position_hold_async("manual")
            self.relative_position_preempted.emit(
                "manual", _t("已切换到手动动作，保持相对位置和当前队形已退出。"))
            # The hold retired its motion generation.  Capture a fresh transport
            # context, but keep the operator-time order so an older queued action
            # cannot supersede a newer click while both wait for the hold to end.
            tickets = self._command_context(robot_ids)

        async def send(rid):
            ticket = tickets.get(rid)
            robot = self._robots.get(rid)
            if (ticket is None or not self._ticket_current(ticket) or robot is None or not robot.is_go2
                    or robot.status != STATUS_CONNECTED or robot.conn is not ticket.connection):
                return
            intent = (("manual_sport", rid), orders[rid])
            def guarded(emit, *, ordered=True):
                return self._motion.dispatch(self._dispatch_set(ticket), self._motion_conn, emit,
                                             intent=intent if ordered else None)

            if rid in self._relative_position_hold_robots.get("manual", ()) or rid in self._precision_move_tasks:
                guarded(lambda: self.command_result.emit(rid, False, _t("其他控制任务正在执行，请先停止")))
                return

            pub = ticket.connection.datachannel.pub_sub
            options = {"api_id": api_id}
            if parameter:
                options["parameter"] = dict(parameter)
            try:
                # Preserve *explicit* dance/event requests. Only competing
                # manual postures coalesce before send; old replies never arm recovery.
                response = await _guarded_sport_request(
                    lambda: pub.publish_request_new(topic=RTC_TOPIC["SPORT_MOD"], options=options),
                    lambda emit: guarded(emit, ordered=api_id in self._ORDERED_MANUAL_POSTURES))
                if response is _SPORT_SUPERSEDED:
                    return
                code = _sport_ack_code(response)
                if code is None:
                    raise ValueError(_t("无有效 SDK 状态码"))
                if code != 0:
                    raise RuntimeError(_t("机器人返回错误码 {code}", code=code))
            except Exception as exc:
                if guarded(lambda: self.command_result.emit(rid, False, str(exc))):
                    self._log(f"❌ [{robot.name}] 指令 [{cmd_name}] 失败：{exc}", "error")
                return

            def accepted():
                if api_id in self._POSTURE_BREAK_CMDS:
                    robot.needs_recovery = True
                elif api_id == SPORT_CMD["RecoveryStand"]:
                    robot.needs_recovery = False
                self.command_result.emit(rid, True, "")

            if not guarded(accepted):
                return
            if api_id in (SPORT_CMD["StandUp"], SPORT_CMD["BalanceStand"]):
                async def recover():
                    await asyncio.sleep(1.5)
                    await self._send_sport_cmd_async(
                        [rid], SPORT_CMD["RecoveryStand"], None,
                        tickets={rid: ticket}, orders={rid: orders[rid]}, preempt_hold=False)
                self._submit(recover())  # this robot need not wait for a peer's acknowledgement

        await asyncio.gather(*(send(rid) for rid in robot_ids))

    async def _send_sport_cmd_ff_async(self, robot_ids: List[str], api_id: int,
                                       parameter: Optional[dict], *, tickets=None, stopping=False,
                                       require_open=False):
        """Return locally submitted IDs, not device ACKs. Recovery requires a known-open channel to enable drive."""
        if tickets is None:
            tickets = self.capture_motion_context(robot_ids)
        allowed = set(self._motion_targets(tickets, stopping=stopping))
        robot_ids = [rid for rid in robot_ids if rid in allowed]
        cmd_name = next((k for k, v in SPORT_CMD.items() if v == api_id),
                        str(api_id))
        submitted = set()
        sent_names = []
        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2:
                continue
            if robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            if (robot_id in self._precision_move_tasks or
                    (not stopping and robot_id in self._relative_position_hold_robots.get("manual", ()))):
                continue
            # 构建与 publish_request_new 相同格式的 payload
            import random as _rnd
            generated_id = int(time.time() * 1000) % 2147483648 + _rnd.randint(0, 1000)
            request_payload = {
                "header": {"identity": {"id": generated_id, "api_id": api_id}},
                "parameter": ""
            }
            if parameter:
                request_payload["parameter"] = json.dumps(parameter) if not isinstance(parameter, str) else parameter
            ticket = tickets[robot_id]

            def publish():
                pub = ticket.connection.datachannel.pub_sub
                # The bundled SDK returns None even when a closed channel silently
                # drops the packet. Unknown/closed cannot satisfy a drive prerequisite.
                channel = getattr(pub, "channel", None)
                check_open = require_open or (api_id == SPORT_CMD["RecoveryStand"] and channel is not None)
                if check_open and getattr(channel, "readyState", None) != "open":
                    raise RuntimeError("recovery channel is not open")
                receipt = pub.publish_without_callback(
                    RTC_TOPIC["SPORT_MOD"], request_payload, DATA_CHANNEL_TYPE["REQUEST"])
                if receipt is False or (check_open and getattr(channel, "readyState", None) != "open"):
                    raise RuntimeError("local motion submission not accepted")
                if not self._ticket_current(ticket, stopping=stopping):
                    return
                submitted.add(robot_id)
                sent_names.append(robot.name)
                if api_id in self._POSTURE_BREAK_CMDS:
                    robot.needs_recovery = True
                elif api_id == SPORT_CMD["RecoveryStand"] and check_open:
                    robot.needs_recovery = False  # local request sent, NOT observed standing
            try:
                self._motion.dispatch(self._dispatch_set(ticket), self._motion_conn, publish, stopping=stopping)
            except Exception as e:
                logger.warning("[%s] fire-and-forget 发送失败: %s", robot.name, e)

        if api_id in (SPORT_CMD["StandUp"], SPORT_CMD["BalanceStand"]) and sent_names:
            async def _auto_recover_ff():
                await asyncio.sleep(1.5)
                logger.info("后台接力(ff): 准备为 StandUp 发送 RecoveryStand...")
                await self._send_sport_cmd_ff_async(submitted, SPORT_CMD["RecoveryStand"], None, tickets=tickets)
            self._submit(_auto_recover_ff())
        if sent_names:
            self._log(f"▶ 发送(ff) [{cmd_name}(api_id={api_id})] → "
                      f"{', '.join(sent_names)}")
        return frozenset(submitted)

    async def _emergency_stop_go2_async(self, robot_ids: List[str], *, stop_context=None):
    #Go2 急停：零摇杆 + StopMove + Damp（req，priority=1 插队）。安全，无需二次确认。
 
        payload = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
        names = []
        tasks = []

        await asyncio.gather(
            *(self._stop_relative_position_holds_for_robot(rid)
              for rid in robot_ids),
            *(self._cancel_precision_move_async(rid) for rid in robot_ids),
        )
        if stop_context is not None:
            robot_ids = self._motion_targets(stop_context, stopping=True)
        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2 or robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            try:
                robot.conn.datachannel.pub_sub.publish_without_callback(
                    RTC_TOPIC["WIRELESS_CONTROLLER"], payload)
            except Exception as e:
                logger.debug("[%s] 紧急停止摇杆失败: %s", robot.name, e)

            pub = robot.conn.datachannel.pub_sub
            # publish_request_new 会 await 机器人的响应，一旦机器人没回（离线、
            # 队列堵塞……）会一直挂着——急停这种最高优先级的操作绝不能被这个卡住，
            # 所以包一层超时，超时也当成"这条没发成功"处理，不影响其它机器人。
            tasks.append(asyncio.wait_for(
                pub.publish_request_new(
                    RTC_TOPIC["SPORT_MOD"],
                    {"api_id": SPORT_CMD["StopMove"], "priority": 1}),
                timeout=2.0))
            tasks.append(asyncio.wait_for(
                pub.publish_request_new(
                    RTC_TOPIC["SPORT_MOD"],
                    {"api_id": SPORT_CMD["Damp"], "priority": 1}),
                timeout=2.0))
            names.append(robot.name)

        if names:
            self._log(f"🚨 Go2 紧急停止 → {', '.join(names)}")

        if tasks:
            results = await asyncio.gather(*tasks, return_exceptions=True)
            for result in results:
                if isinstance(result, Exception):
                    logger.warning("Go2 紧急停止指令下发失败: %s", result)

    async def _emergency_stop_g1_async(self, robot_ids: List[str], *, stop_context=None):
        """G1 急停：切阻尼（api_id=7101, data=1）——目前唯一抓包验证过的"降低电机出力"手段。

        ⚠️ **高风险，调用前上层（UI）必须让用户二次确认**：G1 是双足人形，阻尼会让腿部
        立刻卸力，如果这时候正在走跑(fsm_id=801)，站不住直接摔倒——这和 Go2 完全不是
        一个风险量级（Go2 四足，阻尼后自然趴下更稳）。抓包时没能测出官方在"走跑过程中"
        点急停会发生什么（每次都是先手动切回阻尼再蹲下），这里是"唯一已知的降力手段"，
        不是"验证过安全"的手段。这个函数故意和 Go2 分开、不合并成一个统一急停入口，就是
        为了逼上层调用方必须显式决定"这次要不要对 G1 也执行"。
        """
        payload = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
        names = []
        tasks = []

        if stop_context is not None:
            robot_ids = self._motion_targets(stop_context, stopping=True)
        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_g1 or robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            try:
                robot.conn.datachannel.pub_sub.publish_without_callback(
                    RTC_TOPIC["WIRELESS_CONTROLLER"], payload)
            except Exception as e:
                logger.debug("[%s] 紧急停止摇杆失败: %s", robot.name, e)

            tasks.append(asyncio.wait_for(
                robot.conn.datachannel.pub_sub.publish_request_new(
                    "rt/api/sport/request", {"api_id": 7101, "parameter": {"data": 1}}),
                timeout=2.0))
            names.append(robot.name)

        if names:
            self._log(f"🚨 G1 紧急停止（切阻尼，未验证安全性）→ {', '.join(names)}")

        if tasks:
            results = await asyncio.gather(*tasks, return_exceptions=True)
            for result in results:
                if isinstance(result, Exception):
                    logger.warning("G1 紧急停止指令下发失败: %s", result)

    async def _stop_go2_actions_async(self, robot_ids: List[str], *, stop_context=None):
        """用正常模式切换打断舞蹈，再恢复站立。"""
        go2_robots = []
        for rid in robot_ids:
            r = self._robots.get(rid)
            if r and r.is_go2 and r.status == STATUS_CONNECTED and r.conn:
                go2_robots.append(r)
        if not go2_robots:
            return

        if set(robot_ids).intersection(self._relative_position_hold_robots.get("manual", ())):
            await self._stop_relative_position_hold_async("manual")
            self.relative_position_failed.emit("manual", _t("已停止移动"))

        if stop_context is not None:
            go2_robots = [r for r in go2_robots if r.id in self._motion_targets(stop_context, stopping=True)]
        names = [r.name for r in go2_robots]
        self._log(f"停止动作 → {', '.join(names)}")

        await asyncio.gather(*(self._cancel_precision_move_async(r.id) for r in go2_robots))
        go2_robots = [r for r in go2_robots
                      if self._robots.get(r.id) is r and r.conn and r.status == STATUS_CONNECTED
                      and (stop_context is None or r.id in self._motion_targets(stop_context, stopping=True))]

        zero = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
        for r in go2_robots:
            try:
                r.conn.datachannel.pub_sub.publish_without_callback(
                    RTC_TOPIC["WIRELESS_CONTROLLER"], zero)
            except Exception as e:
                logger.debug("[%s] 停止动作时摇杆归零失败: %s", r.name, e)

        go2_ids = [r.id for r in go2_robots]
        await self._send_sport_cmd_ff_async(go2_ids, SPORT_CMD["StopMove"], None,
                                            tickets=stop_context, stopping=True)

        # The mode reset also has to respect a newer emergency-stop or reconnect.
        async def reset_mode(rid, pub):
            if stop_context is not None and not self._motion.matches(
                    stop_context[rid], self._motion_conn(rid), allow_stopping=True):
                return
            await self._await_robot(pub.publish_request_new(
                RTC_TOPIC["MOTION_SWITCHER"], {"api_id": 1002, "parameter": {"name": "normal"}}), 2.0)
        mode_tasks = [reset_mode(r.id, r.conn.datachannel.pub_sub) for r in go2_robots]
        results = await asyncio.gather(*mode_tasks, return_exceptions=True)
        for r, result in zip(go2_robots, results):
            if isinstance(result, Exception):
                logger.warning("[%s] 停止动作时切 normal 失败: %s", r.name, result)

        await asyncio.sleep(0.3)
        await self._send_sport_cmd_ff_async(go2_ids, SPORT_CMD["RecoveryStand"], None,
                                            tickets=stop_context, stopping=True)

    @staticmethod
    def _formation_joystick_payload(command):
        """Translate a body-frame metre/second command to the Go2 stick topic."""
        forward, lateral_left, yaw_rate = (float(value) for value in command)
        linear_scale = _FORMATION_CRUISE_SPEED_MPS
        yaw_scale = _FORMATION_JOYSTICK_YAW_RATE_RAD_S
        lx = -lateral_left / linear_scale
        ly = forward / linear_scale
        magnitude = math.hypot(lx, ly)
        if magnitude > 1.0:
            lx /= magnitude
            ly /= magnitude
        rx = max(-1.0, min(1.0, -yaw_rate / yaw_scale))
        return {"lx": lx, "ly": ly, "rx": rx, "ry": 0.0, "keys": 0}

    @staticmethod
    def _send_precision_command(pub, api_id: int, parameter=None):
        return pub.publish_without_callback(
            RTC_TOPIC["SPORT_MOD"],
            {
                "header": {"identity": {
                    "id": next(_precision_request_ids), "api_id": api_id,
                }, "policy": {"priority": 0, "noreply": True}},
                "parameter": json.dumps(parameter) if parameter is not None else "",
                "binary": [],
            },
        )

    async def _run_precision_move(self, robot_id: str, distance_m: float, angle_deg: float,
                                  lateral_m: float = 0, speed_mps: Optional[float] = None, *, expected=None, intent=None):
        if (type(distance_m) not in (int, float) or not abs(distance_m) <= PRECISION_MAX_DISTANCE_M
                or type(lateral_m) not in (int, float) or not abs(lateral_m) <= PRECISION_MAX_DISTANCE_M
                or type(angle_deg) not in (int, float) or not -PRECISION_MAX_ANGLE_DEG <= angle_deg <= PRECISION_MAX_ANGLE_DEG
                or (distance_m == 0 and lateral_m == 0 and angle_deg == 0)
                or (speed_mps is not None and
                    (type(speed_mps) not in (int, float)
                     or not PRECISION_MIN_SPEED_MPS <= speed_mps <= PRECISION_MAX_SPEED_MPS))):
            raise ValueError(_t("精细移动参数超出范围"))
        if speed_mps is None:
            speed_mps = PRECISION_MAX_SPEED_MPS
        robot = self._robots.get(robot_id)
        if not robot or not robot.is_go2:
            raise RuntimeError(_t("精细移动仅支持 Go2"))
        if robot.status != STATUS_CONNECTED or not robot.conn:
            raise RuntimeError(_t("未连接"))
        if robot_id in self._precision_move_tasks:
            raise RuntimeError(_t("该机器人已有精细移动在执行"))
        if robot_id in self._relative_position_hold_robots.get("manual", ()):
            raise RuntimeError(_t("设备已参与其他相对位置保持"))

        conn = robot.conn
        pub = conn.datachannel.pub_sub
        if pub.channel.readyState != "open":
            raise RuntimeError(_t("未连接"))
        topic = RTC_TOPIC["LF_SPORT_MOD_STATE"]
        loop = asyncio.get_running_loop()
        telemetry = asyncio.Queue(maxsize=1)

        def on_pose(message):
            try:
                pose = read_pose(message)
            except (KeyError, TypeError, ValueError, IndexError, OverflowError):
                return
            if telemetry.full():
                telemetry.get_nowait()
            telemetry.put_nowait((loop.time(), pose))

        status = self.motion_status(robot_id)
        if status.owner == "stopping":
            raise RuntimeError(_t("控制任务正在停止"))
        # Choreography deliberately pauses follower correction during a scripted
        # precision step. Keep that parent's lease; do not evict the entire formation.
        nested = self._inside_playback(expected) or (
            status.owner == "choreography" and robot_id in self._relative_position_hold_robots.get("choreography", ()))
        expected = expected if expected is not None else self.capture_motion_context([robot_id])
        claimed = expected if nested else self._motion.claim(expected, self._motion_conn, "precision")
        if not claimed or not self.motion_context_current(claimed):
            raise RuntimeError(_t("控制任务已取消或连接已变化"))
        ticket = claimed[robot_id]
        if intent is None:
            intent = self._motion.intent(("precision", robot_id))
        self._precision_intents[robot_id] = intent
        self._precision_connections[robot_id] = conn
        self._precision_move_tasks[robot_id] = asyncio.current_task()
        logger.info("[%s] 精细移动目标 前后=%.2f m 横向=%.2f m 转角=%.1f° 平移限速=%.2f m/s",
                    robot.name, distance_m, lateral_m, angle_deg, speed_mps)
        motion_started = False
        end_reason = _t("精细移动已结束")
        try:
            self._add_shared_topic_callback(pub, topic, on_pose)
            controller = None
            previous_pose = None
            last_phase = None
            last_command = -math.inf
            duration_limit = 12 + math.hypot(distance_m, lateral_m) / 0.08 + abs(math.radians(angle_deg)) / 0.12
            deadline = loop.time() + duration_limit
            while loop.time() < deadline:
                try:
                    stamp, pose = await self._await_robot(
                        telemetry.get(), _PRECISION_TELEMETRY_TIMEOUT if motion_started else 2.5,
                    )
                except asyncio.TimeoutError as error:
                    raise RuntimeError(_t("精细移动缺少有效的机器人位姿反馈")) from error
                if (not self._motion.matches(ticket, self._motion_conn(robot_id))
                        or self._motion.intent(("precision", robot_id)) != intent
                        or robot.conn is not conn or self._robots.get(robot_id) is not robot
                        or robot.status != STATUS_CONNECTED or pub.channel.readyState != "open"):
                    raise RuntimeError(_t("未连接"))
                now = loop.time()
                if now - stamp > _PRECISION_TELEMETRY_TIMEOUT:
                    raise RuntimeError(_t("精细移动缺少有效的机器人位姿反馈"))
                if not motion_started:
                    motion_started = True
                    pub.publish_without_callback(RTC_TOPIC["WIRELESS_CONTROLLER"],
                                                 {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0})
                    self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
                    if robot.needs_recovery:
                        self._send_precision_command(pub, SPORT_CMD["RecoveryStand"], {})
                        await asyncio.sleep(0.6)
                        if not self._motion.matches(ticket, self._motion_conn(robot_id)):
                            raise RuntimeError(_t("控制任务已取消或连接已变化"))
                        robot.needs_recovery = False
                    previous_pose = pose
                    continue
                if controller is None:
                    dx, dy = pose[0] - previous_pose[0], pose[1] - previous_pose[1]
                    dyaw = math.remainder(pose[2] - previous_pose[2], math.tau)
                    previous_pose = pose
                    if math.hypot(dx, dy) > 0.02 or abs(dyaw) > math.radians(1):
                        continue
                    controller = PrecisionMotion(distance_m, angle_deg, pose, lateral_m, speed_mps)
                command = controller.update(pose)
                if command is None:
                    return
                (vx, vy, yaw_speed), phase, remaining = command
                if (phase != last_phase
                        or remaining < best_remaining - _precision_progress_threshold(best_remaining)):
                    last_phase, best_remaining, last_progress = phase, remaining, now
                elif now - last_progress > 4:
                    logger.warning("[%s] 精细移动停滞 phase=%s remaining=%.3f best=%.3f command=(%.3f, %.3f, %.3f)",
                                   robot.name, phase, remaining, best_remaining, vx, vy, yaw_speed)
                    raise RuntimeError(_t("精细移动未检测到进展"))
                if now - last_command >= 0.05:
                    if not self._motion.dispatch(self._dispatch_set(ticket), self._motion_conn, lambda:
                            self._send_precision_command(pub, SPORT_CMD["Move"], {"x": vx, "y": vy, "z": yaw_speed}),
                            intent=(("precision", robot_id), intent)):
                        raise RuntimeError(_t("控制任务已取消或连接已变化"))
                    last_command = now
            raise RuntimeError(_t("精细移动超时"))
        except asyncio.CancelledError:
            end_reason = _t("精细移动已取消")
            raise
        except Exception as exc:
            end_reason = str(exc)
            raise
        finally:
            owned = self._precision_move_tasks.get(robot_id) is asyncio.current_task()
            if owned:
                self._precision_move_tasks.pop(robot_id, None)
                self._precision_connections.pop(robot_id, None)
                self._precision_intents.pop(robot_id, None)
            try:
                if owned and motion_started and pub.channel.readyState == "open" and self._may_cleanup_motion(ticket):
                    self._send_precision_command(pub, SPORT_CMD["StopMove"], {})
            finally:
                self._remove_shared_topic_callback(pub, topic, on_pose)
                if owned and not nested:
                    self._finish_motion_ticket(ticket, end_reason)

    async def _cancel_precision_move_async(self, robot_id: str, *, connection=None, through=None):
        if through is not None and self._precision_intents.get(robot_id, math.inf) > through:
            return
        if connection is None or self._precision_connections.get(robot_id) is connection:
            await self._cancel_task(self._precision_move_tasks.get(robot_id))

    @staticmethod
    async def _cancel_task(task):
        if task and not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    def _observe_manual_stick(self, robot, ticket, payload):
        """Summarise a local gesture only. Never adapt or repeat its input."""
        now = time.monotonic()
        report = None
        with self._lock:
            if (self._robots.get(robot.id) is not robot or robot.conn is not ticket.connection
                    or robot.status != STATUS_CONNECTED):
                return
            entry = robot._manual_stick
            observer = entry[1] if entry is not None and entry[0] == ticket.generation else None
            if observer is not None and observer.expired(now):
                report = observer.report(now)
                observer = None
            if observer is None:
                observer = JoystickObservation()
            if observer.record_stick(payload, now):
                robot._manual_stick = (ticket.generation, observer)
            else:
                robot._manual_stick = None
                if observer.expired(now):
                    report = observer.report(now)
            if report and report["packets"]:
                robot._last_manual_stick = (robot.conn, now, report)
        if report and report["packets"]:
            force = report["low_state"]
            logger.info(
                "Go2 手动摇杆观测 robot=%s packets=%d duration_s=%.3f "
                "first=%s peak=%s last=%s first_cycle=%s force_evidence=%s loaded_frames=%d",
                robot.id, report["packets"], report["duration_s"], report["first"], report["peak"],
                report["last"], report["first_cycle"], force["force_evidence"], force["loaded_force_samples"])

    async def _send_joystick_async(self, robot_ids: List[str],
                                   lx: float, ly: float, rx: float, ry: float, *, tickets=None, stopping=False):
        if tickets is None:
            tickets = self.capture_motion_context(robot_ids)
        robot_ids = self._motion_targets(tickets, stopping=stopping)
        reserved = self._relative_position_hold_robots.get("manual", ())
        robot_ids = [rid for rid in robot_ids if rid not in self._precision_move_tasks and rid not in reserved]
        is_moving = (abs(lx) > 0.01 or abs(ly) > 0.01 or abs(rx) > 0.01)
        # 如果有 Go2 需要恢复行走姿态，先批量发 RecoveryStand
        if is_moving:
            recovery_targets = []
            for robot_id in robot_ids:
                robot = self._robots.get(robot_id)
                if (robot and robot.is_go2 and robot.needs_recovery
                        and robot.status == STATUS_CONNECTED and robot.conn):
                    recovery_targets.append(robot)
            if recovery_targets:
                names_to_recover = [r.name for r in recovery_targets]
                ids_to_recover = [r.id for r in recovery_targets]
                logger.info("摇杆触发自动 RecoveryStand -> %s", ", ".join(names_to_recover))
                # 使用标准的 ff_async 通道，确保发包格式和底层调用与 UI 一致
                submitted = await self._send_sport_cmd_ff_async(
                    ids_to_recover, SPORT_CMD["RecoveryStand"], None, tickets=tickets, require_open=True)
                rejected = set(ids_to_recover) - submitted
                # A later change to posture/connection is not a receipt for this
                # sample. Keep peers independent, but never re-add a rejected ID.
                robot_ids = [rid for rid in robot_ids if rid not in rejected]
                for rid in rejected:
                    self._motion.dispatch(self._dispatch_set(tickets[rid]), self._motion_conn,
                        lambda rid=rid: self.command_result.emit(
                            rid, False, _t("恢复站立未提交，已忽略本次摇杆输入")))
                ready_at = time.monotonic() + 0.6
                for rid in submitted:
                    t = tickets[rid]
                    self._joystick_ready_at[rid] = (t.generation, t.connection, ready_at)

            # All newer non-zero samples in this episode share the same delay;
            # a zero or a stop is immediate and makes pending drives obsolete.
            deadline = time.monotonic()
            for rid in robot_ids:
                dwell = self._joystick_ready_at.get(rid)
                if dwell and dwell[0] == tickets[rid].generation and dwell[1] is tickets[rid].connection:
                    deadline = max(deadline, dwell[2])
            delay = deadline - time.monotonic()
            if delay > 0:
                await asyncio.sleep(delay)

        payload = {"lx": lx, "ly": ly, "rx": rx, "ry": ry, "keys": 0}
        for robot_id in robot_ids:
            if not self._ticket_current(tickets[robot_id], stopping=stopping):
                continue
            if (robot_id in self._precision_move_tasks or
                    robot_id in self._relative_position_hold_robots.get("manual", ())):
                continue
            robot = self._robots.get(robot_id)
            if not robot or robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            # This includes a newly accepted posture during the dwell. A tiny
            # or fourth-axis input is not an all-zero release packet.
            if robot.is_go2 and robot.needs_recovery and any((lx, ly, rx, ry)):
                continue
            try:
                pub = robot.conn.datachannel.pub_sub
                def publish():
                    nonlocal receipt
                    receipt = pub.publish_without_callback(RTC_TOPIC["WIRELESS_CONTROLLER"], payload)

                receipt = None
                if not self._motion.dispatch(self._dispatch_set(tickets[robot_id]), self._motion_conn,
                                             publish, stopping=stopping):
                    continue
                if self.motion_status(robot_id).owner in ("idle", "manual"):
                    self._motion.note(tickets[robot_id], robot.conn, "manual" if is_moving else "idle",
                                      "" if is_moving else _t("摇杆已归零"))
                    if (robot.is_go2 and not stopping and receipt is not False
                            and tickets[robot_id].input_sequence is not None
                            and getattr(getattr(pub, "channel", None), "readyState", None) == "open"):
                        self._observe_manual_stick(robot, tickets[robot_id], payload)
            except Exception as e:
                logger.debug("摇杆发送失败 [%s]: %s", robot.name, e)

    async def _send_g1_arm_action_async(self, robot_ids: List[str], action_data: int, *, tickets=None):
        tickets = tickets if tickets is not None else self.capture_motion_context(robot_ids)
        robot_ids = self._motion_targets(tickets)
        action_label = next((l for d, l in G1_ARM_ACTIONS if d == action_data),
                            str(action_data))
        valid_ids = []
        valid_names = []
        tasks = []

        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_g1:
                continue
            if robot.status != STATUS_CONNECTED or not robot.conn:
                self._log(f"⚠️ [{robot.name}] 未连接，跳过 G1 手臂动作", "warning")
                self.command_result.emit(robot_id, False, f"未连接（{robot.status}）")
                continue
            async def send(rid=robot_id, pub=robot.conn.datachannel.pub_sub):
                if not self._ticket_current(tickets[rid]):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))
                return await pub.publish_request_new(
                "rt/api/arm/request",
                {"api_id": 7106, "parameter": {"data": action_data}})
            tasks.append(send())
            valid_ids.append(robot_id)
            valid_names.append(robot.name)

        if not tasks:
            return

        self._log(f"▶ G1 手臂动作 [{action_label}({action_data})] → "
                  f"{', '.join(valid_names)}")
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for robot_id, name, result in zip(valid_ids, valid_names, results):
            if not self._ticket_current(tickets[robot_id]):
                continue
            if isinstance(result, Exception):
                self._log(f"❌ [{name}] G1 动作失败：{result}", "error")
                self.command_result.emit(robot_id, False, str(result))
            else:
                logger.info("[%s] G1 动作 [%s] 成功", name, action_label)
                self.command_result.emit(robot_id, True, "")

    async def _send_g1_switch_mode_async(self, robot_ids: List[str], mode_data: int, *, tickets=None):
        tickets = tickets if tickets is not None else self.capture_motion_context(robot_ids)
        robot_ids = self._motion_targets(tickets)
        mode_label = next((l for c, l in G1_MOVE_MODES if c == mode_data),
                          str(mode_data))
        valid_ids = []
        valid_names = []
        tasks = []

        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_g1:
                continue
            if robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            async def send(rid=robot_id, pub=robot.conn.datachannel.pub_sub):
                if not self._ticket_current(tickets[rid]):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))
                return await pub.publish_request_new(
                "rt/api/sport/request",
                {"api_id": 7101, "parameter": {"data": mode_data}})
            tasks.append(send())
            valid_ids.append(robot_id)
            valid_names.append(robot.name)

        if not tasks:
            return

        self._log(f"▶ G1 切换模式 [{mode_label}({mode_data})] → "
                  f"{', '.join(valid_names)}")
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for robot_id, name, result in zip(valid_ids, valid_names, results):
            if not self._ticket_current(tickets[robot_id]):
                continue
            if isinstance(result, Exception):
                self._log(f"❌ [{name}] 模式切换失败：{result}", "error")
                self.command_result.emit(robot_id, False, str(result))
            else:
                logger.info("[%s] G1 模式切换 [%s] 成功", name, mode_label)
                self.command_result.emit(robot_id, True, "")

    async def _send_go2_vui_async(self, robot_ids: List[str],
                                  api_id: int, parameter: dict):
        valid_ids = []
        valid_names = []
        tasks = []

        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2:
                continue
            if robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            tasks.append(robot.conn.datachannel.pub_sub.publish_request_new(
                RTC_TOPIC["VUI"],
                {"api_id": api_id, "parameter": dict(parameter)}))
            valid_ids.append(robot_id)
            valid_names.append(robot.name)

        if not tasks:
            return

        self._log(f"▶ VUI api_id={api_id} {parameter} → {', '.join(valid_names)}")
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for robot_id, name, result in zip(valid_ids, valid_names, results):
            if isinstance(result, Exception):
                self._log(f"❌ [{name}] VUI 失败：{result}", "error")
                self.command_result.emit(robot_id, False, str(result))
            else:
                logger.info("[%s] VUI 成功", name)
                self.command_result.emit(robot_id, True, "")

    async def _send_go2_motion_mode_async(self, robot_ids: List[str], mode: str, *, tickets=None):
        tickets = tickets if tickets is not None else self.capture_motion_context(robot_ids)
        valid_ids = []
        valid_names = []
        tasks = []

        for robot_id in self._motion_targets(tickets):
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2:
                continue
            async def switch(rid=robot_id, pub=robot.conn.datachannel.pub_sub):
                if (not self._ticket_current(tickets[rid])
                        or rid in self._precision_move_tasks
                        or rid in self._relative_position_hold_robots.get("manual", ())):
                    raise RuntimeError(_t("控制任务已取消或连接已变化"))
                return await pub.publish_request_new(
                    RTC_TOPIC["MOTION_SWITCHER"], {"api_id": 1001, "parameter": {"name": mode}})
            tasks.append(switch())
            valid_ids.append(robot_id)
            valid_names.append(robot.name)

        if not tasks:
            return

        self._log(f"▶ 切换运动模式 [{mode}] → {', '.join(valid_names)}")
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for robot_id, name, result in zip(valid_ids, valid_names, results):
            if not self._ticket_current(tickets[robot_id]):
                continue
            if isinstance(result, Exception):
                self._log(f"❌ [{name}] 运动模式切换失败：{result}", "error")
                self.command_result.emit(robot_id, False, str(result))
            else:
                logger.info("[%s] 运动模式切换 [%s] 成功", name, mode)
                self.command_result.emit(robot_id, True, "")

    # ── 音频控制（AudioHub）内部异步实现 ──

    @staticmethod
    async def _await_robot(awaitable, timeout: float):
        # Python 3.10/3.11 的 wait_for 在回包与取消同时到达时可能吞掉取消。
        task = asyncio.create_task(awaitable)
        try:
            done, _ = await asyncio.wait((task,), timeout=timeout)
            if not done:
                raise asyncio.TimeoutError
            return task.result()
        except BaseException:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            raise

    @staticmethod
    async def _request_audio_hub(pub_sub, api_id: int, parameter: dict):
        try:
            response = await RobotManager._await_robot(
                pub_sub.publish_request_new(
                    RTC_TOPIC["AUDIO_HUB_REQ"],
                    {"api_id": api_id, "parameter": json.dumps(parameter)},
                ),
                timeout=_AUDIO_REQUEST_TIMEOUT,
            )
        except asyncio.TimeoutError as e:
            raise RuntimeError(_t("等待机器人回复超时")) from e

        if not isinstance(response, dict):
            raise ValueError(_t("机器人返回了无效的音频响应"))
        envelope = response.get("data", response)
        code = get_nested_field(envelope, "header", "status", "code")
        if code is None:
            code = get_nested_field(response, "header", "status", "code")
        if code not in (None, 0, "0"):
            raise RuntimeError(_t("机器人返回错误码 {code}", code=code))
        return envelope.get("data", envelope) if isinstance(envelope, dict) else envelope

    @staticmethod
    def _audio_pub_sub(robot: Optional[RobotInfo]):
        if not robot or not robot.is_go2:
            raise ValueError(_t("非 Go2 机器人"))
        if robot.status != STATUS_CONNECTED or not robot.conn:
            raise RuntimeError(_t("未连接"))
        return robot.conn.datachannel.pub_sub

    @staticmethod
    def _parse_audio_list(items) -> list:
        if isinstance(items, (str, bytes, bytearray)):
            items = json.loads(items)
        if isinstance(items, dict):
            for key in ("audio_list", "music_list", "list"):
                if key in items:
                    value = items[key]
                    items = [] if value is None else value
                    break
        if not isinstance(items, list):
            raise ValueError(_t("机器人返回了无效的音频列表"))

        audio_list = []
        for item in items:
            if not isinstance(item, dict):
                continue
            audio_uuid = item.get("UNIQUE_ID") or item.get("unique_id") or item.get("uuid")
            if not isinstance(audio_uuid, str) or not audio_uuid.strip():
                continue
            name = item.get("CUSTOM_NAME") or item.get("file_name") or item.get("name")
            if not isinstance(name, str) or not name.strip():
                name = _t("未知")
            audio_list.append({"name": name, "uuid": audio_uuid})
        return audio_list

    async def _request_audio_list_async(self, pub_sub) -> list:
        items = await self._request_audio_hub(
            pub_sub, AUDIO_API["GET_AUDIO_LIST"], {})
        return self._parse_audio_list(items)

    async def _fetch_audio_list_async(self, robot_id: str, request_id: int = 0):
        robot = self._robots.get(robot_id)
        try:
            audio_list = await self._request_audio_list_async(self._audio_pub_sub(robot))
        except Exception as e:
            name = robot.name if robot else robot_id
            self._log(f"❌ [{name}] 获取音频列表失败：{e}", "error")
            self.audio_list_result.emit(robot_id, [], str(e) or type(e).__name__, request_id)
        else:
            logger.info("[%s] 音频列表：%d 首", robot.name, len(audio_list))
            self.audio_list_result.emit(robot_id, audio_list, "", request_id)

    async def _audio_hub_cmd_async(self, robot_ids: List[str],
                                   api_id: int, parameter: dict,
                                   label: str):
        """通用 AudioHub 指令发送。"""
        tasks = []
        valid_ids = []
        valid_names = []
        for robot_id in robot_ids:
            robot = self._robots.get(robot_id)
            if not robot or not robot.is_go2:
                continue
            if robot.status != STATUS_CONNECTED or not robot.conn:
                continue
            tasks.append(self._request_audio_hub(
                robot.conn.datachannel.pub_sub, api_id, parameter))
            valid_ids.append(robot_id)
            valid_names.append(robot.name)

        if not tasks:
            return

        self._log(f"♪ {label} → {', '.join(valid_names)}")
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for robot_id, name, result in zip(valid_ids, valid_names, results):
            if isinstance(result, Exception):
                self._log(f"❌ [{name}] {label}失败：{result}", "error")
                self.command_result.emit(robot_id, False, str(result))
            else:
                logger.info("[%s] %s 成功", name, label)
                self.command_result.emit(robot_id, True, "")

    async def _play_audio_async(self, robot_ids: List[str],
                                audio_uuid: str, audio_name: str):
        for robot_id in robot_ids:
            self._cancel_audio_playback(robot_id)
        await self._audio_hub_cmd_async(
            robot_ids, AUDIO_API["SELECT_START_PLAY"],
            {"unique_id": audio_uuid}, f"播放音频 [{audio_name}]")

    def _cancel_audio_playback(self, robot_id: str):
        task = self._audio_playback_tasks.pop(robot_id, None)
        if task is not None:
            task.cancel()

    async def _play_audio_until_finished_async(self, robot_id: str, audio_uuid: str, limit_ms: int = 0):
        robot = self._robots.get(robot_id)
        pub_sub = self._audio_pub_sub(robot)
        topic = RTC_TOPIC["AUDIO_HUB_PLAY_STATE"]
        states = asyncio.Queue()

        def on_state(message):
            data = message.get("data")
            if isinstance(data, (str, bytes)):
                try:
                    data = json.loads(data)
                except ValueError:
                    return
            if isinstance(data, dict) and isinstance(data.get("is_playing"), bool):
                states.put_nowait((data.get("current_audio_unique_id"), data["is_playing"]))

        self._cancel_audio_playback(robot_id)
        task = asyncio.current_task()
        self._audio_playback_tasks[robot_id] = task
        try:
            pub_sub.subscribe(topic, on_state)
            await self._request_audio_hub(
                pub_sub, AUDIO_API["SELECT_START_PLAY"], {"unique_id": audio_uuid})
            loop = asyncio.get_running_loop()
            acknowledged_at = loop.time()
            stop_at = acknowledged_at + limit_ms / 1000 if limit_ms > 0 else None
            start_deadline = acknowledged_at + _AUDIO_STATE_TIMEOUT
            started = False
            playing_uuid = None
            while self._audio_playback_tasks.get(robot_id) is task:
                if stop_at is not None:
                    timeout = stop_at - loop.time()
                else:
                    timeout = _AUDIO_STATE_TIMEOUT if started else start_deadline - loop.time()
                try:
                    state_uuid, is_playing = await self._await_robot(states.get(), timeout)
                except asyncio.TimeoutError as e:
                    if self._audio_playback_tasks.get(robot_id) is not task:
                        raise asyncio.CancelledError from e
                    if stop_at is None:
                        raise RuntimeError(_t("等待机器人报告音频播放状态超时")) from e
                    if playing_uuid and playing_uuid != audio_uuid:
                        raise RuntimeError(_t("目标音频被另一首音频打断")) from e
                    await self._request_audio_hub(pub_sub, AUDIO_API["PAUSE"], {})
                    return
                playing_uuid = state_uuid if is_playing else None
                if started:
                    if not is_playing:
                        return
                    if state_uuid != audio_uuid:
                        raise RuntimeError(_t("目标音频被另一首音频打断"))
                elif is_playing and state_uuid == audio_uuid:
                    started = True
            raise asyncio.CancelledError
        except Exception as e:
            self._log(f"❌ [{robot.name}] 播放音频失败：{e}", "error")
            raise
        finally:
            if self._audio_playback_tasks.get(robot_id) is task:
                del self._audio_playback_tasks[robot_id]
            if pub_sub.subscriptions.get(topic) is on_state:
                del pub_sub.subscriptions[topic]
                if pub_sub.channel.readyState == "open":
                    pub_sub.unsubscribe(topic)

    async def _pause_audio_async(self, robot_ids: List[str]):
        for robot_id in robot_ids:
            self._cancel_audio_playback(robot_id)
        await self._audio_hub_cmd_async(
            robot_ids, AUDIO_API["PAUSE"], {}, "暂停音频")

    async def _resume_audio_async(self, robot_ids: List[str]):
        await self._audio_hub_cmd_async(
            robot_ids, AUDIO_API["UNSUSPEND"], {}, "恢复音频")

    async def _delete_audio_async(self, robot_id: str, audio_uuid: str, audio_name: str):
        robot = self._robots.get(robot_id)
        name = robot.name if robot else robot_id
        try:
            await self._request_audio_hub(
                self._audio_pub_sub(robot), AUDIO_API["SELECT_DELETE"], {"unique_id": audio_uuid})
        except Exception as e:
            error = str(e) or type(e).__name__
            self._log(f"❌ [{name}] 删除音频 [{audio_name}] 失败：{error}", "error")
            self.audio_delete_done.emit(robot_id, audio_uuid, False, error)
        else:
            self._log(f"✅ [{name}] 已删除音频 [{audio_name}]")
            self.audio_delete_done.emit(robot_id, audio_uuid, True, "")

    @staticmethod
    def _read_audio_for_upload(file_path: str) -> bytes:
        with open(file_path, "rb") as source:
            data = source.read()
        if not data:
            return b""

        try:
            with wave.open(BytesIO(data)) as wav:
                if not wav.getnframes():
                    return b""
                if wav.getsampwidth() == 2:
                    return data
        except (wave.Error, EOFError):
            pass

        import av

        wav_file = BytesIO()
        try:
            # Some players accept mislabeled files, but AudioHub expects PCM WAV.
            with av.open(BytesIO(data)) as source:
                if not source.streams.audio:
                    return b""
                audio = source.streams.audio[0]
                rate = 44100 if audio.codec_context.name.startswith("mp3") else audio.rate
                with av.open(wav_file, "w", format="wav") as output:
                    pcm = output.add_stream("pcm_s16le", rate=rate)
                    pcm.layout = audio.layout
                    for frame in source.decode(audio):
                        output.mux(pcm.encode(frame))
                    output.mux(pcm.encode(None))
        except av.FFmpegError as exc:
            raise ValueError(_t("无法解码音频文件，请检查文件格式")) from exc
        return wav_file.getvalue()

    async def _cancel_audio_upload_async(self, robot_id: str):
        task = self._audio_uploads.get(robot_id)
        if task is not None:
            self._audio_uploads[robot_id] = None
            task.cancel()

    async def _upload_audio_async(self, robot_id: str, file_path: str):
        if robot_id in self._audio_uploads:
            return
        robot = self._robots.get(robot_id)
        if not robot or not robot.is_go2:
            self.audio_upload_done.emit(robot_id, False, _t("非 Go2 机器人"))
            return
        if robot.status != STATUS_CONNECTED or not robot.conn:
            self.audio_upload_done.emit(robot_id, False, _t("未连接"))
            return

        file_name = os.path.splitext(os.path.basename(file_path))[0]
        self._log(f"♪ 上传音频 [{file_name}] → [{robot.name}]")

        self._audio_uploads[robot_id] = asyncio.current_task()
        try:
            pub = robot.conn.datachannel.pub_sub
            audio_list = await self._request_audio_list_async(pub)
            if any(item["name"] == file_name for item in audio_list):
                raise ValueError(_t(
                    "机器人中已存在同名音频「{name}」，请先删除或更改文件名",
                    name=file_name))
            audio_data = await asyncio.to_thread(self._read_audio_for_upload, file_path)
            if not audio_data:
                raise ValueError(_t("音频文件为空"))

            file_md5 = hashlib.md5(audio_data).hexdigest()
            b64_data = base64.b64encode(audio_data).decode("utf-8")

            chunk_size = 4096
            chunks = [b64_data[i:i + chunk_size]
                      for i in range(0, len(b64_data), chunk_size)]
            total = len(chunks)
            logger.info("[%s] 上传 %s: %d 块, %.1f KB",
                        robot.name, file_name, total,
                        len(audio_data) / 1024)

            for i, chunk in enumerate(chunks, 1):
                param = {
                    "file_name": file_name,
                    "file_type": "wav",
                    "file_size": len(audio_data),
                    "current_block_index": i,
                    "total_block_number": total,
                    "block_content": chunk,
                    "current_block_size": len(chunk),
                    "file_md5": file_md5,
                    "create_time": int(time.time() * 1000),
                }
                await self._request_audio_hub(pub, AUDIO_API["UPLOAD_AUDIO_FILE"], param)
                self.audio_upload_progress.emit(robot_id, i, total)
                if i < total:
                    await asyncio.sleep(0.05)

            self._log(f"✅ 音频 [{file_name}] 上传完成")
            self.audio_upload_done.emit(robot_id, True, "")
        except asyncio.CancelledError:
            self._log(_t("已取消向 {robot} 上传音频「{name}」", robot=robot.name, name=file_name))
            self.audio_upload_cancelled.emit(robot_id)
            raise
        except Exception as e:
            self._log(f"❌ [{robot.name}] 上传音频失败：{e}", "error")
            self.audio_upload_done.emit(robot_id, False, str(e) or type(e).__name__)
        finally:
            del self._audio_uploads[robot_id]

    # ── 网络扫描 ──

    async def _scan_network_async(self, timeout: float):
        self.scan_progress.emit("正在扫描局域网设备，请稍候…")
        logger.info("开始网络扫描，timeout=%.1fs", timeout)
        try:
            result: dict = await asyncio.get_event_loop().run_in_executor(
                None, lambda: _do_multicast_scan(timeout))
            logger.info("扫描完成，发现 %d 台设备：%s", len(result), result)
            self.scan_finished.emit(result)
        except Exception as e:
            logger.error("扫描异常：%s", e)
            self.scan_progress.emit(f"扫描出错：{e}")
            self.scan_finished.emit({})


# ──────────────────────────────────────────────────────────
# 多播扫描（纯同步，在 executor 里运行）
# ──────────────────────────────────────────────────────────
def _do_multicast_scan(timeout: float) -> Dict[str, str]:
    """返回 {sn: ip}。兼容 Windows 多网卡。"""
    RECV_PORT       = 10134
    MULTICAST_GROUP = "231.1.1.1"
    MULTICAST_PORT  = 10131
    found: Dict[str, str] = {}

    host_name = socket.gethostname()
    try:
        _, _, ips = socket.gethostbyname_ex(host_name)
    except Exception:
        ips = []
    ips.append("0.0.0.0")

    listen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        listen_sock.bind(("", RECV_PORT))
    except OSError as e:
        logger.error("绑定扫描端口 %d 失败: %s", RECV_PORT, e)
        listen_sock.close()  # 修复P3：socket謂江需要关閭
        return found

    for ip in ips:
        try:
            mreq = socket.inet_aton(MULTICAST_GROUP) + socket.inet_aton(ip)
            listen_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        except Exception:
            pass

    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    send_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 4)
    query = b'{"name": "unitree_dapengche"}'

    for ip in ips:
        if ip == "0.0.0.0":
            continue
        try:
            send_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                                 socket.inet_aton(ip))
            send_sock.sendto(query, (MULTICAST_GROUP, MULTICAST_PORT))
        except Exception:
            pass

    listen_sock.setblocking(False)
    deadline = time.time() + timeout

    while time.time() < deadline:
        try:
            data, addr = listen_sock.recvfrom(1024)
            msg = json.loads(data.decode("utf-8"))
            if "sn" in msg:
                sn     = msg["sn"]
                ip_str = msg.get("ip", addr[0])
                if sn not in found:
                    found[sn] = ip_str
                    logger.info("扫描发现设备: SN=%s IP=%s", sn, ip_str)
        except (BlockingIOError, json.JSONDecodeError):
            time.sleep(0.05)
        except Exception:
            break

    listen_sock.close()
    send_sock.close()
    return found
