"""No-hardware regression tests: AutoCharge OFF DO5 and SQL docking semantics."""
from __future__ import annotations

import asyncio
import json
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
from seer_client.sql_bridge import SqlBridge, SqlBridgeConfig
from test_auto_charge import FakeClient


class IndependentDockSignalTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "seer-sql-dock-live.json"
        self.c = FakeClient()
        self.c._station = "CP1"
        self.c._x = 1.0054  # user example: 5.4 mm from CP1
        self.c._y = 2.0
        self.s = SeerAutoChargeService(self.c, AutoChargeConfig(
            enabled=False, charge_cp="CP1", dock_position_tolerance_mm=10,
            dock_angle_tolerance_deg=1, dock_release_position_tolerance_mm=15,
            dock_release_angle_tolerance_deg=1, dock_confirm_count=3,
            sql_dock_snapshot_path=str(self.path),
        ))

    async def asyncTearDown(self):
        self.temp.cleanup()

    def sql(self, docking, cp="CP1", robot_ip="192.168.1.40", age=0, online=True):
        self.path.write_text(json.dumps({
            "sampled_at": time.time()-age, "poll_interval_sec": 0.25,
            "robot_ip": robot_ip, "connected": True, "online": online,
            "amr_docking": docking, "amr_currentP": cp,
        }), encoding="utf-8")

    async def test_autocharge_off_charging_turns_on_do5_not_do2(self):
        self.c._charging = True
        await self.s.tick()
        self.assertTrue(self.s.dock_latched)
        self.assertIn((5, True), self.c.io.calls)
        self.assertNotIn((2, True), self.c.io.calls)
        self.assertEqual(self.c.navigation.calls, [])

    async def test_sql_docking_true_cp_on_and_false_not_off(self):
        self.sql(True)
        await self.s.tick()
        self.assertTrue(self.s.dock_latched)
        self.assertIn((5, True), self.c.io.calls)
        self.sql(False)
        await self.s.tick()
        self.assertTrue(self.s.dock_latched)
        self.assertEqual(self.c.io.calls[-1], (5, True))
        self.assertNotIn((5, False), self.c.io.calls)
        self.assertNotIn((2, True), self.c.io.calls)

    async def test_sql_true_at_wrong_cp_or_stale_not_assert(self):
        self.c._station = "LM1"  # avoid non-SQL CP evidence
        self.sql(True, cp="CP2")
        await self.s.tick()
        self.assertNotIn((5, True), self.c.io.calls)
        self.sql(True, age=90)
        await self.s.tick()
        self.assertNotIn((5, True), self.c.io.calls)
        self.sql(True, robot_ip="192.168.1.99")
        await self.s.tick()
        self.assertNotIn((5, True), self.c.io.calls)

    async def test_sql_true_pose_outside_tolerance_not_assert(self):
        self.sql(True)
        self.c._station = "LM1"
        self.c._x = 1.040  # 40 mm (> 10 mm entry and 15 mm release)
        await self.s.tick()
        self.assertNotIn((5, True), self.c.io.calls)

    async def test_sql_departure_override_wins_over_docking(self):
        self.sql(True)
        await self.s.tick()
        self.c._charging = False
        self.s._external_departure_override = True
        await self.s.tick()
        self.assertEqual(self.c.io.calls[-1], (5, False))
        self.assertFalse(self.s.dock_latched)
        await self.s.tick()
        self.assertEqual(self.c.io.calls[-1], (5, False))

    async def test_camera_alignment_blocks_do5_even_when_sql_true(self):
        self.sql(True)
        self.c._dock_charge_in_progress = True
        self.c._dock_charge_camera_aligned = False
        await self.s.tick()
        self.assertNotIn((5, True), self.c.io.calls)

    async def test_sql_docking_false_departure_needs_two_pose_polls(self):
        self.sql(True)
        await self.s.tick()
        self.sql(False)
        self.c._station = "LM1"
        self.c._x = 1.034
        await self.s.tick()
        self.assertTrue(self.s.dock_latched)
        await self.s.tick()
        self.assertFalse(self.s.dock_latched)
        self.assertEqual(self.c.io.calls[-1], (5, False))

    async def test_sql_bridge_snapshot_is_removed_on_disconnect(self):
        bridge = SqlBridge(
            config_path=Path(self.temp.name) / "seer-sql-bridge.json",
            state_provider=lambda _key: {},
            command_sender=lambda *_args: (True, "ok", "a"),
        )
        with bridge._lock:
            bridge._enabled = True
            bridge._connected = True
        bridge._publish_dock_snapshot(
            SqlBridgeConfig(), {"amr_docking": True, "amr_currentP": "CP1"},
            {"robot_ip": "192.168.1.40", "online": True},
        )
        self.assertTrue(self.path.exists())
        self.assertTrue(self.s._sql_cp_docked())
        bridge.disconnect()
        self.assertFalse(self.path.exists())
        self.assertFalse(self.s._sql_cp_docked())
        bridge._publish_dock_snapshot(
            SqlBridgeConfig(), {"amr_docking": True, "amr_currentP": "CP1"},
            {"robot_ip": "192.168.1.40", "online": True},
        )
        self.assertFalse(self.path.exists())

    async def test_off_mode_starts_do5_watcher(self):
        self.s._running = False
        task = self.s.start()
        self.assertIsNotNone(task)
        self.assertTrue(self.s.running)
        await self.s.stop()


if __name__ == "__main__":
    unittest.main()
