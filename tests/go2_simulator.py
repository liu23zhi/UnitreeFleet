"""In-memory Go2 plant for MCP tests. No WebRTC client or hardware discovery.

Each pose is integrated from the actual wireless controller packets in the
robot's body frame. This intentionally simple planar model can simulate
latency, dead zones and lost feedback, not balance or foot contact.
"""
import asyncio
import math
import time
from types import SimpleNamespace

import numpy as np

from backend import RTC_TOPIC, SPORT_CMD, STATUS_CONNECTED, RobotInfo


class SimulatedGo2:
    def __init__(self, rid, x, y, heading, index):
        self.id = rid
        self.x, self.y, self.heading = x, y, heading
        self.origin = x, y
        self.start_delay = self.dead_zone = self.stop_delay = 0.
        self.gain = 1.
        self.feedback = True
        self.avoidance = True
        self.packets = []
        self.channel = SimpleNamespace(readyState="open")
        self.subscriptions = {}
        self.datachannel = self
        self.pub_sub = self
        self.decoder = None
        self._stick = (0., 0., 0.)
        self._pressed = self._released = None
        self._frame = 0
        self._last_lidar = 0.
        self._index = index

    def subscribe(self, topic, callback):
        self.subscriptions[topic] = callback
        if topic == RTC_TOPIC["ULIDAR_ARRAY"]:
            self._frame = 0
            self._last_lidar = 0.

    def unsubscribe(self, topic):
        self.subscriptions.pop(topic, None)

    async def publish_request_new(self, topic, request):
        if topic == RTC_TOPIC.get("OBSTACLES_AVOID"):
            if "parameter" in request:
                self.avoidance = request["parameter"]["enable"]
        return {"data": {"header": {"status": {"code": 0}}, "data": {"enable": self.avoidance}}}

    def publish_without_callback(self, topic, payload=None, msg_type=None):
        now = time.monotonic()
        self.packets.append((now, topic, payload))
        if topic == RTC_TOPIC["WIRELESS_CONTROLLER"]:
            stick = tuple(payload[k] for k in ("ly", "lx", "rx"))
            if any(stick):
                if self._pressed is None:
                    self._pressed = now
                self._stick, self._released = stick, None
                return
        elif topic == RTC_TOPIC["SPORT_MOD"]:
            if payload["header"]["identity"]["api_id"] not in (SPORT_CMD["StopMove"], SPORT_CMD["Damp"]):
                return
        else:
            return
        if self._released is None:
            self._released = now

    def set_decoder(self, decoder_type):
        self.decoder = decoder_type

    async def disableTrafficSaving(self, switch):
        return True

    async def disconnect(self):
        self.channel.readyState = "closed"

    def _advance(self, now, dt):
        if self._pressed is None:
            return
        if self._released is not None and (now >= self._released + self.stop_delay
                                           or self._released < self._pressed + self.start_delay):
            self._pressed = None
            return
        if now < self._pressed + self.start_delay:
            return
        forward, right, turn = self._stick
        if max(map(abs, self._stick)) <= self.dead_zone:
            return
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.x += self.gain * dt * .60 * (c * forward + s * right)
        self.y += self.gain * dt * .60 * (s * forward - c * right)
        self.heading -= self.gain * dt * .45 * turn

    def tick(self, now, dt):
        self._advance(now, dt)
        if not self.feedback:
            return
        # Each device reports an independent odometry origin at its first body
        # position. The built-in LiDAR supplies the *sensor*, not body, pose.
        pose = self.subscriptions.get(RTC_TOPIC["ROBOTODOM"])
        if pose:
            x = self.x - self.origin[0] + .28945 * math.cos(self.heading)
            y = self.y - self.origin[1] + .28945 * math.sin(self.heading)
            pose({"data": {"frame_id": "odom", "stamp": now,
                           "position": [x, y, .31], "yaw": self.heading}})
        cloud = self.subscriptions.get(RTC_TOPIC["ULIDAR_ARRAY"])
        if cloud and now - self._last_lidar >= .26:
            self._last_lidar = now
            if not self._frame:
                # Fresh, asymmetric 3-D landmarks for each new scan. Both
                # sensors see the same world, with different missing returns.
                rng = np.random.default_rng(991 + self._scans)
                xy = rng.uniform((-3.8, -2.2), (4., 3.9), (360, 2))
                xy = xy[np.linalg.norm(xy, axis=1) > 2.0][:170]
                xyz = np.column_stack((np.repeat(xy, 9, axis=0),
                                       np.tile(np.linspace(.25, 1.20, 9), len(xy))))
                keep = np.arange(len(xyz)) % (13 + 4*self._index) != (2 + 2*self._index)
                self._points = xyz[keep] - (*self.origin, 0.)
                self._scans += 1
            points = np.vstack(([[0., 0., 0.]], self._points[:self._frame*170]))
            cloud({"data": {"frame_id": "odom", "stamp": now, "data": {"points": points}}})
            self._frame += 1

    def attach(self, manager):
        self._scans = 0
        r = RobotInfo(self.id, self.id, "go2", ip=f"192.0.2.{1 + self._index}")
        r.conn, r.status, r.battery = self, STATUS_CONNECTED, 80
        manager.robots[r.id] = r
        manager.robot_added.emit(r.id)
        manager._loop.call_soon_threadsafe(manager._start_avoidance_session, r)

    def sticks(self):
        return [p for _, t, p in self.packets if t == RTC_TOPIC["WIRELESS_CONTROLLER"]]


class SimulatedPair:
    def __init__(self, manager):
        self.leader = SimulatedGo2("sim-right", 0., 0., 0., 0)
        self.follower = SimulatedGo2("sim-left", -.038, .593, math.radians(6.), 1)
        self.robots = self.leader, self.follower
        self.args = dict(reference_id=self.leader.id, follower_id=self.follower.id)
        for robot in self.robots:
            robot.attach(manager)
        self.done = False
        self.pump = manager._submit(self._run())

    async def _run(self):
        before = time.monotonic()
        while not self.done:
            now = time.monotonic()
            for robot in self.robots:
                robot.tick(now, now - before)
            before = now
            await asyncio.sleep(.02)

    def stop(self):
        self.done = True
        self.pump.result(timeout=2)
