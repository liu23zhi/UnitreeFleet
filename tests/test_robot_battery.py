"""Battery telemetry through the existing SDK topics, with no live connections."""
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from backend import (
    ROBOT_TYPE_G1,
    ROBOT_TYPE_GO2,
    STATUS_CONNECTED,
    STATUS_RECONNECTING,
    RobotInfo,
    RobotManager,
)


def fake_connection():
    callbacks = {}
    pub = SimpleNamespace(subscribe=callbacks.__setitem__, subscriptions=callbacks)
    return SimpleNamespace(
        connect=AsyncMock(), disconnect=AsyncMock(), reconnect=AsyncMock(),
        datachannel=SimpleNamespace(pub_sub=pub), pc=SimpleNamespace(connectionState="connected"))


class RobotBatteryTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        with patch("backend.threading.Thread.start"):
            self.manager = RobotManager()
        self.addCleanup(self.manager._loop.close)
        self.manager._connection_watchdog = AsyncMock()
        self.manager._start_avoidance_session = Mock()
        self.updates = []
        self.manager.robot_battery_updated.connect(lambda rid, pct: self.updates.append((rid, pct)))

    async def connect(self, kind):
        robot = RobotInfo(kind, kind, kind, ip="127.0.0.1")
        self.manager.robots[kind] = robot
        with (patch("backend.UnitreeWebRTCConnection", return_value=fake_connection()),
              patch("backend.asyncio.sleep", new_callable=AsyncMock)):
            await self.manager._connect_robot(kind)
        self.assertEqual(robot.status, STATUS_CONNECTED)
        return robot

    async def test_go2_and_g1_publish_changed_percentages_including_zero(self):
        go2 = await self.connect(ROBOT_TYPE_GO2)
        g1 = await self.connect(ROBOT_TYPE_G1)
        dog = go2.conn.datachannel.pub_sub.subscriptions["rt/lf/lowstate"]
        body = g1.conn.datachannel.pub_sub.subscriptions["rt/lf/bmsstate"]
        self.assertIsNone(go2.battery)
        self.assertIsNone(g1.battery)
        dog({"data": {"bms_state": {"soc": 100}}})
        body({"data": {"soc": " 64 "}})
        dog({"data": {"bms_state": {"soc": "100"}}})
        body({"data": {"soc": 64.1}})
        dog({"data": {"bms_state": {"soc": 0}}})
        self.assertEqual((go2.battery, g1.battery), (0, 64))
        self.assertEqual(self.updates, [(go2.id, 100), (g1.id, 64), (go2.id, 0)])

    async def test_invalid_samples_cannot_change_a_reading(self):
        robot = await self.connect(ROBOT_TYPE_G1)
        receive = robot.conn.datachannel.pub_sub.subscriptions["rt/lf/bmsstate"]
        receive({"data": {"soc": 27}})
        for soc in (None, True, False, -1, 100.1, 255, float("nan"), float("inf"), "NaN", "", {}, []):
            receive({"data": {"soc": soc}})
        for bad in (None, {}, {"data": None}, {"data": {"bms_state": {"soc": 0}}}):
            receive(bad)
        self.assertEqual(robot.battery, 27)
        self.assertEqual(self.updates, [(robot.id, 27)])

    async def test_manual_gesture_uses_unchanged_battery_frames_without_extra_writes(self):
        robot = await self.connect(ROBOT_TYPE_GO2)
        pub = robot.conn.datachannel.pub_sub
        pub.channel = SimpleNamespace(readyState="open")
        pub.publish_without_callback = Mock(return_value=None)
        receive = pub.subscriptions["rt/lf/lowstate"]

        async def send(axis):
            ticket = self.manager._motion.capture(robot.id, robot.conn, joystick=True)
            await self.manager._send_joystick_async(
                [robot.id], axis, 0., 0., 0., tickets={robot.id: ticket})

        with self.assertLogs("unitree.backend", level="INFO") as log:
            for raw in (45, 0, 38):
                await send(-.23)
                receive({"data": {"bms_state": {"soc": 62}, "foot_force": [raw, 39, 42, 38]}})
            await send(0.)
        summary = " ".join(log.output)
        self.assertIn("packets=3", summary)
        self.assertIn("first_cycle=", summary)
        self.assertIn("force_evidence=cycle_observed", summary)
        self.assertIsNone(robot._manual_stick)
        observed = self.manager.last_manual_stick(robot.id)
        self.assertEqual(observed["packets"], 3)
        self.assertEqual(observed["first_cycle"]["stick"]["lx"], -.23)
        self.assertGreaterEqual(observed["age_s"], 0.)
        self.assertEqual(pub.publish_without_callback.call_count, 4)
        self.assertEqual(self.updates, [(robot.id, 62)])
        pub.publish_without_callback.return_value = False
        await send(-.18)
        self.assertIsNone(robot._manual_stick)
        pub.publish_without_callback.return_value = None
        await send(-.20)
        self.assertIsNotNone(robot._manual_stick)
        self.manager._drop_connection_monitors(robot)
        receive({"data": {"bms_state": {"soc": 55}, "foot_force": [45]*4}})
        self.assertIsNone(robot._manual_stick)
        self.assertIsNone(self.manager.last_manual_stick(robot.id))
        self.assertIsNone(robot.battery)

    async def test_same_connection_reconnect_requires_new_telemetry(self):
        robot = await self.connect(ROBOT_TYPE_GO2)
        pub = robot.conn.datachannel.pub_sub
        prior = pub.subscriptions["rt/lf/lowstate"]
        sample = {"data": {"bms_state": {"soc": 50}}}
        prior(sample)
        await self.manager._attempt_reconnect(robot.id, max_attempts=1)
        robot.conn.reconnect.assert_awaited_once()
        self.assertIsNone(robot.battery)
        prior(sample)
        self.assertIsNone(robot.battery)
        pub.subscriptions["rt/lf/lowstate"](sample)
        self.assertEqual(self.updates, [(robot.id, 50), (robot.id, 50)])

    async def test_watchdog_clears_stale_value_before_reconnect(self):
        robot = await self.connect(ROBOT_TYPE_G1)
        old = robot.conn.datachannel.pub_sub.subscriptions["rt/lf/bmsstate"]
        old({"data": {"soc": 60}})
        robot.conn.pc.connectionState = "disconnected"
        with (patch.object(self.manager, "_attempt_reconnect") as retry,
              patch("backend.asyncio.sleep", new_callable=AsyncMock)):
            await RobotManager._connection_watchdog(
                self.manager, robot.id, self.manager._watchdog_gen[robot.id])
        retry.assert_awaited_once_with(robot.id)
        self.assertEqual(robot.status, STATUS_RECONNECTING)
        old({"data": {"soc": 70}})
        self.assertIsNone(robot.battery)
        self.assertEqual(self.updates, [(robot.id, 60)])

    async def test_old_connection_or_removed_device_cannot_report_battery(self):
        robot = await self.connect(ROBOT_TYPE_G1)
        old = robot.conn.datachannel.pub_sub.subscriptions["rt/lf/bmsstate"]
        old({"data": {"soc": 80}})
        self.manager._set_error(robot.id, "disconnected")
        self.assertIsNone(robot.battery)
        robot.conn, robot.status = fake_connection(), STATUS_CONNECTED
        old({"data": {"soc": 99}})
        self.assertIsNone(robot.battery)
        await self.manager._setup_g1_monitoring(robot.id)
        receive = robot.conn.datachannel.pub_sub.subscriptions["rt/lf/bmsstate"]
        receive({"data": {"soc": 35}})
        with patch.object(self.manager, "_submit", side_effect=lambda coro: coro.close()):
            self.manager.remove_robot(robot.id)
        receive({"data": {"soc": 90}})
        self.assertIsNone(robot.battery)
        self.assertEqual(self.updates, [(robot.id, 80), (robot.id, 35)])
