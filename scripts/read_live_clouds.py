"""Connect directly to the saved Go2 robots and capture their current LiDAR clouds.

This is read-only with respect to motion: it only switches the LiDAR stream on,
listens to the point cloud and robot pose topics, then restores the stream.
The capture is stored in the same archive layout used by the mapping window.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import sys
import time
from datetime import datetime
from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lidar_mapping import PointCloudMap, parse_native_lidar_message, parse_pose_message
from unitree_webrtc_connect import RTC_TOPIC, UnitreeWebRTCConnection, WebRTCConnectionMethod

# Same body-center correction used by the mapping window: the published
# robot_pose is the LiDAR origin, not the Go2 body center.
_GO2_LIDAR_FORWARD_OFFSET_M = 0.28945
_WORLD_FRAMES = {"odom", "map", "world"}
_LIDAR_POSE_MAX_AGE_S = 0.5
_CONFIG_PATH = Path.home() / ".unitree_multicontrol" / "config.json"


def load_saved_robots(config_path: Path, config_name: str | None = None) -> list[dict]:
    data = json.loads(config_path.read_text(encoding="utf-8"))
    if data.get("saved_robots"):
        return list(data["saved_robots"])
    configs = data.get("saved_configs") or []
    if not configs:
        raise RuntimeError("No saved robot configuration found")
    if config_name:
        configs = [item for item in configs if item.get("name") == config_name]
        if not configs:
            raise RuntimeError(f"Saved configuration not found: {config_name}")
    return list(configs[0].get("robots") or [])


def _message_payload(message):
    if not isinstance(message, dict):
        return {}, {}
    payload = message.get("data", message)
    if not isinstance(payload, dict):
        return {}, {}
    header = payload.get("header") if isinstance(payload.get("header"), dict) else {}
    return payload, header


async def capture_one(robot: dict, seconds: float) -> tuple[PointCloudMap, dict]:
    name = str(robot.get("name") or robot.get("ip"))
    ip = robot.get("ip")
    if not ip:
        raise ValueError(f"{name}: missing IP")
    print(f"[{name}] connecting {ip} ...", flush=True)
    conn = UnitreeWebRTCConnection(
        WebRTCConnectionMethod.LocalSTA,
        ip=ip,
        aes_128_key=robot.get("aes_128_key") or None,
    )
    await asyncio.wait_for(conn.connect(), timeout=20.0)
    print(f"[{name}] connected", flush=True)

    datachannel = conn.datachannel
    pub = datachannel.pub_sub
    cloud = PointCloudMap.full_resolution()
    stats = {
        "name": name,
        "ip": ip,
        "sn": robot.get("sn"),
        "frames": 0,
        "source_points": 0,
        "empty_frames": 0,
        "unsupported_frames": 0,
        "pose": None,
        "center": None,
        "frame": None,
        "first_frame": None,
        "last_frame": None,
        "errors": [],
    }
    pose_samples: dict[str, tuple[float, tuple]] = {}

    def on_pose(message):
        try:
            pose = parse_pose_message(message)
            if pose is None:
                return
            payload, header = _message_payload(message)
            frame = payload.get("frame_id") or header.get("frame_id") or "odom"
            pose_samples[str(frame).strip().lower()] = (time.monotonic(), pose)
        except Exception as exc:  # keep the stream alive on malformed telemetry
            stats["errors"].append(f"pose: {exc}")

    def on_lidar(message):
        try:
            points, parsed = parse_native_lidar_message(message)
            if points is None or len(points) == 0:
                stats["empty_frames"] += 1
                return
            frame_id = str(parsed.get("frame_id") or "").strip().lower()
            if frame_id not in _WORLD_FRAMES:
                stats["unsupported_frames"] += 1
                return
            if stats["frame"] is None:
                stats["frame"] = frame_id
                cloud.coordinate_frame = frame_id
            elif stats["frame"] != frame_id:
                stats["unsupported_frames"] += 1
                return
            cloud.add_frame(points)
            stats["frames"] += 1
            stats["source_points"] += len(points)
            diagnostics = {
                "frame": frame_id,
                "stamp": parsed.get("stamp"),
                "resolution_m": parsed.get("resolution"),
                "points": len(points),
            }
            if stats["first_frame"] is None:
                stats["first_frame"] = diagnostics
            stats["last_frame"] = diagnostics
        except Exception as exc:
            stats["errors"].append(f"lidar: {exc}")

    started = False
    capture_ended = None
    try:
        datachannel.set_decoder(decoder_type="native")
        try:
            await asyncio.wait_for(datachannel.disableTrafficSaving(True), timeout=3.0)
        except Exception as exc:
            print(f"[{name}] traffic-saving request skipped: {exc}", flush=True)
        pub.subscribe(RTC_TOPIC["ROBOTODOM"], on_pose)
        pub.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"], "on")
        pub.subscribe(RTC_TOPIC["ULIDAR_ARRAY"], on_lidar)
        started = True
        await asyncio.sleep(seconds)
        # Freeze freshness before teardown: unsubscribing/disconnecting can take
        # longer than the sensor pose-freshness window and would discard a
        # perfectly valid body center from the end of the capture.
        capture_ended = time.monotonic()
    finally:
        try:
            if pub.subscriptions.get(RTC_TOPIC["ULIDAR_ARRAY"]) is on_lidar:
                pub.subscriptions.pop(RTC_TOPIC["ULIDAR_ARRAY"], None)
                if pub.channel.readyState == "open":
                    pub.unsubscribe(RTC_TOPIC["ULIDAR_ARRAY"])
            if pub.subscriptions.get(RTC_TOPIC["ROBOTODOM"]) is on_pose:
                pub.subscriptions.pop(RTC_TOPIC["ROBOTODOM"], None)
                if pub.channel.readyState == "open":
                    pub.unsubscribe(RTC_TOPIC["ROBOTODOM"])
        finally:
            if started and pub.channel.readyState == "open":
                try:
                    pub.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"], "off")
                except Exception:
                    pass
            if started and getattr(datachannel, "decoder", None) is not None:
                try:
                    await asyncio.wait_for(datachannel.disableTrafficSaving(False), timeout=1.0)
                except Exception:
                    pass
            try:
                await conn.disconnect()
            except Exception:
                pass
        print(f"[{name}] disconnected", flush=True)

    if stats["frames"] == 0:
        raise RuntimeError(f"{name}: no world-frame LiDAR points received")

    ended = capture_ended if capture_ended is not None else time.monotonic()
    frame = stats["frame"]
    sample = pose_samples.get(frame)
    if sample is not None and ended - sample[0] <= _LIDAR_POSE_MAX_AGE_S:
        pose = sample[1]
        stats["pose"] = list(pose)
        x, y, z, yaw = pose
        stats["center"] = [
            x - _GO2_LIDAR_FORWARD_OFFSET_M * math.cos(yaw),
            y - _GO2_LIDAR_FORWARD_OFFSET_M * math.sin(yaw),
            z,
        ]
    stats["unique_points"] = cloud.point_count
    stats["robot_type"] = robot.get("robot_type", "go2")
    return cloud, stats


async def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=_CONFIG_PATH)
    parser.add_argument("--config-name", default=None)
    parser.add_argument("--seconds", type=float, default=4.0)
    parser.add_argument("--root", type=Path, default=ROOT / "data" / "pointcloud")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(level=logging.ERROR)
    robots = load_saved_robots(args.config, args.config_name)
    if not robots:
        raise RuntimeError("No robots in saved configuration")
    clouds: dict[str, PointCloudMap] = {}
    details = []
    for robot in robots:
        name = str(robot.get("name") or robot.get("ip"))
        cloud, stats = await capture_one(robot, args.seconds)
        clouds[name] = cloud
        details.append(stats)
        print(
            f"[{name}] frames={stats['frames']} source_points={stats['source_points']} "
            f"unique_points={stats['unique_points']} center={stats['center']}",
            flush=True,
        )
    if args.dry_run:
        print(json.dumps(details, ensure_ascii=False, indent=2))
        return 0
    captured_at = datetime.now().astimezone()
    destination = args.root / f"{captured_at:%Y%m%d-%H%M%S}-live-{uuid4().hex[:8]}"
    destination.mkdir(parents=True, exist_ok=False)
    cloud_entries = {}
    for index, (name, cloud) in enumerate(clouds.items(), start=1):
        filename = f"{index:02d}-cloud.pcd"
        cloud.export_pcd(destination / filename)
        cloud_entries[name] = {
            "file": filename,
            "points": cloud.point_count,
            "frame": getattr(cloud, "coordinate_frame", None),
        }
    manifest = {
        "stage": "live-read",
        "created_at": captured_at.isoformat(),
        "clouds": cloud_entries,
        "metadata": {
            "source": "direct_local_webrtc_lidar",
            "capture_seconds": args.seconds,
            "devices": {item["name"]: item for item in details},
        },
    }
    (destination / "metadata.json").write_text(
        json.dumps(manifest, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"SAVED {destination}")
    for item in details:
        print(
            json.dumps(
                {
                    k: item[k]
                    for k in ("name", "ip", "sn", "frame", "frames", "source_points",
                              "unique_points", "pose", "center")
                },
                ensure_ascii=False,
            )
        )
    return 0


if __name__ == "__main__":
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    raise SystemExit(asyncio.run(main()))
