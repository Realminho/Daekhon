from __future__ import annotations

import asyncio
import math
import sys
import time
import unittest
from pathlib import Path

SEER_CLIENT_ROOT = Path(__file__).resolve().parents[1]
if str(SEER_CLIENT_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(SEER_CLIENT_ROOT / "src"))

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService  # noqa: E402


class FakeIOCache:
    def __init__(self):
        self.latest = None


class FakeIO:
    def __init__(self):
        self.calls = []
        self.cache = FakeIOCache()

    async def set_do(self, do_id, status):
        do_id = int(do_id)
        status = bool(status)
        self.calls.append((do_id, status))
        channels = []
        if isinstance(self.cache.latest, dict):
            channels = [dict(item) for item in self.cache.latest.get("DO", [])]
        found = False
        for item in channels:
            if int(item.get("id", -1)) == do_id:
                item["status"] = status
                item["valid"] = True
                found = True
        if not found:
            channels.append({"id": do_id, "status": status, "valid": True})
        self.cache.latest = {"DO": channels}
        return {"ret_code": 0}


class FakeNavigation:
    def __init__(self, client):
        self.client = client
        self.calls = []

    async def goto_station(self, station):
        self.calls.append(str(station))
        self.client._pending_station = str(station)
        self.client._station = ""
        self.client._task_status = 2
        return {"ret_code": 0}


class FakeClient:
    def __init__(self):
        self.robot_ip = "192.168.1.40"
        self.adapter_position_unit = "m"
        self.adapter_orientation_unit = "rad"
        self._battery_known = True
        self._battery = 20.0
        self._station = "LM1"
        self._task_status = 4
        self._charging = False
        self._emergency = False
        self._blocked = False
        self._pending_station = ""
        self._target_id = ""
        self._speed = 0.0
        self._w = 0.0
        self._x = 0.0
        self._y = 0.0
        self._th = 0.0
        self._location_known = True
        self._map_nodes = {"CP1": (1.0, 2.0, 0.0)}
        self._map_raw = {}
        self._vda_position_provider = lambda: {
            'last_node_id': getattr(self, '_vda_node', self._station),
            'x': self._x, 'y': self._y, 'theta': self._th,
            'position_initialized': self._location_known,
            'updated_at_mono': time.monotonic(), 'driving': False,
        }
        self.io = FakeIO()
        self.navigation = FakeNavigation(self)
        self.straight_mm_calls = []

    async def move_straight_mm(self, distance_mm, speed_mps):
        self.straight_mm_calls.append((float(distance_mm), float(speed_mps)))
        return {"distance_mm": float(distance_mm), "speed_mps": float(speed_mps)}

    def is_connected(self):
        return True

    def position_to_native(self, value):
        return float(value)

    def angle_to_native(self, value):
        return float(value)

    async def get_localization_info(self):
        return {'x': self.position_to_native(self._x), 'y': self.position_to_native(self._y),
                'angle': self.angle_to_native(self._th), 'ret_code': 0}


class AutoChargeTests(unittest.IsolatedAsyncioTestCase):
    def cfg(self):
        return AutoChargeConfig(
            enabled=True,
            charge_cp="CP1",
            low_soc=30.0,
            high_soc=80.0,
            charge_do=2,
            docked_signal_do=5,
            poll_interval_sec=0.5,
            dock_confirm_count=3,
            reconnect_delay_sec=3.0,
            dock_position_tolerance_mm=3.0,
            dock_angle_tolerance_deg=0.3,
            dock_release_position_tolerance_mm=15.0,
            dock_release_angle_tolerance_deg=1.0,
        )

    async def test_low_soc_moves_then_pose_latches_do5_and_high_soc_keeps_it(self):
        c = FakeClient()
        service = SeerAutoChargeService(c, self.cfg())

        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP1"])
        self.assertNotIn((2, True), c.io.calls)

        # Simulate successful CP1 arrival within 3 mm / 0.3 deg.
        c._station = "CP1"
        c._task_status = 4
        c._pending_station = "CP1"
        c._x = 1.001
        c._y = 2.001
        c._th = math.radians(0.1)
        await service.tick()
        await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertNotIn((2, True), c.io.calls)

        # HIGH_SOC turns the charging relay off, but CP station may disappear on
        # some controllers. Physical pose still keeps DO5 latched.
        c._battery = 80.0
        c._station = ""
        c._task_status = 4
        await service.tick()
        self.assertIn((2, False), c.io.calls)
        self.assertEqual(c.io.calls[-1], (2, False))
        self.assertEqual(c.io.calls.count((5, True)), 1)

        # Out-of-range localization must persist for 2 polls; speed stays zero.
        c._x = 1.020
        await service.tick()
        self.assertTrue(service.dock_latched)
        await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))

    async def test_entry_requires_position_and_angle_window(self):
        c = FakeClient()
        c._station = ""
        c._task_status = 4
        c._pending_station = ""
        c._target_id = ""
        c._x, c._y = 1.004, 2.0  # 4 mm, outside 3 mm
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(4):
            await service.tick()
        self.assertNotIn((5, True), c.io.calls)

        c._x, c._y = 1.0, 2.0
        c._th = math.radians(0.4)  # outside 0.3 deg
        for _ in range(4):
            await service.tick()
        self.assertNotIn((5, True), c.io.calls)

        c._th = math.radians(0.2)
        for _ in range(3):
            await service.tick()
        self.assertIn((5, True), c.io.calls)

    async def test_soc_89_below_low_90_immediately_requests_charge_cp_when_idle(self):
        c = FakeClient()
        c._battery = 89.0
        c._station = "LM1"
        c._task_status = 4
        cfg = AutoChargeConfig(
            enabled=True,
            charge_cp="CP4",
            low_soc=90.0,
            high_soc=95.0,
            charge_do=2,
            docked_signal_do=5,
            poll_interval_sec=0.5,
            dock_confirm_count=3,
            reconnect_delay_sec=3.0,
            dock_position_tolerance_mm=3.0,
            dock_angle_tolerance_deg=0.3,
            dock_release_position_tolerance_mm=15.0,
            dock_release_angle_tolerance_deg=1.0,
            post_push_enabled=True,
            post_push_distance_mm=20.0,
            post_push_speed_mps=0.02,
        )
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()

        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertTrue(service.post_push_pending)
        self.assertIn("충전 이동 명령 수락", service.decision_reason)

    async def test_external_departure_cancels_charging_and_holds_outputs_off(self):
        c = FakeClient()
        c._battery = 20.0
        c._station = "CP1"
        c._task_status = 4
        c._charging = True
        c.io.cache.latest = {"DO": [
            {"id": 2, "status": True, "valid": True},
            {"id": 5, "status": True, "valid": True},
        ]}
        service = SeerAutoChargeService(c, self.cfg())
        service._auto_cycle_active = True
        service._dock_latched = True
        service._dock_signal_state = True
        service._charge_do_state = True

        await service.prepare_external_departure(reason="Daekhon SQL move")

        self.assertFalse(service.auto_cycle_active)
        self.assertTrue(service.external_departure_override)
        self.assertIn((2, False), c.io.calls)
        self.assertNotIn((5, False), c.io.calls)
        self.assertTrue(service.dock_latched)

        before = list(c.io.calls)
        await service.tick()
        self.assertEqual(before, c.io.calls)
        self.assertTrue(service.external_departure_override)
        self.assertNotIn((2, True), c.io.calls)
        self.assertNotIn((5, False), c.io.calls)

        c._charging = False
        c._station = ""
        c._pending_station = "LM2"
        c._task_status = 2
        await service.tick()
        # External command may release DO5 once actual charging becomes false.
        # The explicit move override must remain active until SQL ACK finishes.
        self.assertTrue(service.external_departure_override)
        self.assertNotIn((2, True), c.io.calls)
        self.assertIn((5, False), c.io.calls)

        await service.release_external_departure(reason="complete=0 committed")
        self.assertFalse(service.external_departure_override)

    async def test_hysteresis_band_does_not_start_auto_charge(self):
        c = FakeClient()
        c._battery = 90.0
        c._station = "LM1"
        c._task_status = 4
        cfg = AutoChargeConfig(enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0)
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()

        self.assertEqual(c.navigation.calls, [])
        self.assertFalse(service.auto_cycle_active)
        self.assertIn("자동충전 비동작", service.decision_reason)

    async def test_equal_low_starts_auto_charge(self):
        c = FakeClient()
        c._battery = 89.0
        c._station = "LM1"
        c._task_status = 4
        cfg = AutoChargeConfig(enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0)
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()

        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertTrue(service.auto_cycle_active)

    async def test_below_low_armed_but_band_prevents_new_cp_command(self):
        c = FakeClient()
        c._battery = 88.0
        c._station = "LM1"
        c._task_status = 2
        cfg = AutoChargeConfig(enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0)
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        # Below Low arms the cycle, but a currently active task delays CP nav.
        await service.tick()
        self.assertTrue(service.auto_cycle_active)
        self.assertEqual(c.navigation.calls, [])

        # If SOC recovers into the band before the CP move starts, the stale
        # latch must NOT issue CP4 later when the previous task becomes idle.
        c._battery = 90.0
        c._task_status = 4
        await service.tick()
        self.assertEqual(c.navigation.calls, [])
        self.assertFalse(service.auto_cycle_active)
        self.assertIn("새 이동/재시도 금지", service.decision_reason)

        # A fresh drop below Low may start a new CP navigation.
        c._battery = 88.0
        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertTrue(service.auto_cycle_active)

    async def test_inflight_auto_cp_move_is_not_canceled_when_soc_enters_band(self):
        c = FakeClient()
        c._battery = 88.0
        c._station = "LM1"
        c._task_status = 4
        cfg = AutoChargeConfig(enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0)
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertTrue(service.auto_cycle_active)

        # The CP move is already in flight. Entering the band must not cancel it
        # or send a duplicate CP command.
        c._battery = 90.0
        c._task_status = 2
        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertTrue(service.auto_cycle_active)
        self.assertIn("충전 이동 진행 중", service.decision_reason)

    async def test_failed_auto_cp_move_is_not_retried_after_soc_recovers_into_band(self):
        c = FakeClient()
        c._battery = 88.0
        c._station = "LM1"
        c._task_status = 4
        cfg = AutoChargeConfig(
            enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0,
            reconnect_delay_sec=0.2, terminal_status_timeout_sec=0.0,
        )
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])

        # Simulate the CP task being canceled after SOC recovered into the band.
        c._battery = 90.0
        c._station = "LM1"
        c._task_status = 6
        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertFalse(service.auto_cycle_active)
        self.assertIn("새 이동/재시도 금지", service.decision_reason)

        # Further ticks in the band remain idle and still do not retry CP4.
        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertFalse(service.auto_cycle_active)

    async def test_low_soc_active_task_explains_why_charge_move_waits(self):
        c = FakeClient()
        c._battery = 89.0
        c._task_status = 2
        cfg = AutoChargeConfig(
            enabled=True, charge_cp="CP4", low_soc=90.0, high_soc=95.0
        )
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()

        self.assertEqual(c.navigation.calls, [])
        self.assertIn("Task 상태가 2", service.decision_reason)

    async def test_low_soc_canceled_task_uses_terminal_timeout_then_moves(self):
        c = FakeClient()
        c._battery = 89.0
        c._task_status = 6
        cfg = AutoChargeConfig(
            enabled=True, charge_cp="CP4", low_soc=90.0, high_soc=95.0,
            terminal_status_timeout_sec=0.05,
        )
        c._map_nodes["CP4"] = (5.0, 5.0, 0.0)
        service = SeerAutoChargeService(c, cfg)

        await service.tick()
        self.assertEqual(c.navigation.calls, [])
        self.assertIn("Task 6(Canceled)", service.decision_reason)

        await asyncio.sleep(0.06)
        await service.tick()

        self.assertEqual(c.navigation.calls, ["CP4"])
        self.assertIn("충전 이동 명령 수락", service.decision_reason)

    async def test_already_at_cp_low_soc_turns_charge_do_on(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._pending_station = "CP1"
        c._x, c._y, c._th = 1.0, 2.0, 0.0
        c._battery = 25.0
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertIn((2, True), c.io.calls)
        self.assertEqual(c.navigation.calls, [])

    async def test_restart_at_cp_high_soc_rebuilds_do5_before_battery_is_known(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = None  # startup has no previous navigation history
        c._x, c._y, c._th = 1.001, 2.001, math.radians(0.1)
        c._battery = None
        c._battery_known = False
        c._charging = False
        service = SeerAutoChargeService(c, self.cfg())

        for _ in range(2):
            await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        await service.tick()
        self.assertIn((5, True), c.io.calls)

        # Battery can arrive later and already be above HIGH_SOC; DO5 stays ON.
        c._battery = 90.0
        c._battery_known = True
        await service.tick()
        self.assertIn((2, False), c.io.calls)
        self.assertNotIn((5, False), c.io.calls)

    async def test_restart_while_already_charging_recovers_do5_with_release_window(self):
        c = FakeClient()
        c._station = ""  # some controllers do not restore current_station
        c._task_status = 2  # stale/in-flight task state after process restart
        c._pending_station = "CP1"
        c._x, c._y, c._th = 1.010, 2.0, math.radians(0.6)
        c._battery = 55.0
        c._battery_known = True
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())

        for _ in range(3):
            await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertEqual(c.navigation.calls, [])

    async def test_restart_near_cp_waits_for_dock_recovery_instead_of_reissuing_goto(self):
        c = FakeClient()
        c._station = ""
        c._task_status = None
        c._x, c._y, c._th = 1.001, 2.0, 0.0
        c._battery = 20.0
        c._battery_known = True
        service = SeerAutoChargeService(c, self.cfg())

        await service.tick()
        await service.tick()
        self.assertEqual(c.navigation.calls, [])
        await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertIn((2, True), c.io.calls)
        self.assertEqual(c.navigation.calls, [])

    async def test_startup_current_station_cp_does_not_restore_do5_without_pose(self):
        c = FakeClient()
        c._map_nodes = {"CP1": (0.0, 0.0, 0.0)}
        c._x = c._y = c._th = 0.0
        c._location_known = False
        c._station = "CP1"
        c._task_status = None
        c._battery_known = False
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(2):
            await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        self.assertIn("pose/CP map unavailable", service.dock_status_reason)

    async def test_current_station_cp_latches_even_with_speed_jitter(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._x, c._y = 1.0, 2.0
        c._speed = 0.0  # CP recovery only after actual stop
        c._w = 0.0
        c._battery_known = False
        service = SeerAutoChargeService(c, self.cfg())

        await service.tick()
        await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertTrue(service.dock_latched)
        self.assertIn("confirmed", service.dock_status_reason)

    async def test_cp_station_with_60mm_pose_error_never_rearms_do5(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._battery_known = False
        # Roboshop says dock x=2.55m but AMR is x=2.49m: 60 mm.
        c._map_nodes["CP1"] = (2.55, 2.0, 0.0)
        c._x, c._y, c._th = 2.49, 2.0, 0.0
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(6):
            await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertNotIn((5, True), c.io.calls)
        self.assertIn("60.0 mm", service.dock_status_reason)

    async def test_cp_station_without_charging_requires_live_map_pose(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._battery_known = False
        c._x, c._y = 1.0, 2.0
        c._map_nodes.clear()
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(4):
            await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertIn("pose/CP map unavailable", service.dock_status_reason)

    async def test_restarted_near_postpush_dock_can_recover_after_3_polls(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._battery_known = False
        c._x, c._y = 1.020, 2.0
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(3):
            await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertIn((5, True), c.io.calls)

    async def test_charging_true_overrides_60mm_startup_pose_difference(self):
        c = FakeClient()
        c._station = "CP1"
        c._map_nodes["CP1"] = (2.55, 2.0, 0.0)
        c._x, c._y = 2.49, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertEqual(service._dock_reference_pose_native, (2.49, 2.0, 0.0))
        self.assertIn((5, True), c.io.calls)

    async def test_charging_was_seen_without_pose_does_not_reanchor_to_60mm_offset(self):
        c = FakeClient()
        c._station = "CP1"
        c._map_nodes["CP1"] = (2.55, 2.0, 0.0)
        c._location_known = False
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertTrue(service.dock_latched)
        c._charging = False
        c._location_known = True
        c._x, c._y = 2.49, 2.0
        await service.tick()
        self.assertTrue(service.dock_latched)
        await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))

    async def test_latched_cp_releases_on_persistent_pose_departure_even_if_station_stays_cp(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._x, c._y, c._th = 1.0, 2.0, 0.0
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(3):
            await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertIn((5, True), c.io.calls)

        # Even if CP1 station remains stale and speed reports zero, a stable
        # 16.5mm offset must drop DO5 on the second measurement.
        c._x = 1.0165
        await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertIn('release-confirm=1/2', service.dock_status_reason)
        await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))

    async def test_latched_cp_ignores_speed_jitter_until_departure_is_confirmed(self):
        c = FakeClient()
        c._station = "CP1"
        c._task_status = 4
        c._x, c._y, c._th = 1.0, 2.0, 0.0
        service = SeerAutoChargeService(c, self.cfg())
        for _ in range(3):
            await service.tick()
        self.assertIn((5, True), c.io.calls)

        # Telemetry jitter alone must not drop the robot-arm interlock.
        c._speed = 0.03
        c._w = math.radians(1.2)
        await service.tick()
        self.assertNotEqual(c.io.calls[-1], (5, False))
        self.assertTrue(service.dock_latched)

        # A navigation target alone does not prove actual departure.
        c._task_status = 2
        c._pending_station = "LM2"
        c._speed = 0.0
        c._w = 0.0
        await service.tick()
        self.assertTrue(service.dock_latched)
        # Sustained pose departure releases DO5; speed is not required.
        c._speed = 0.05
        c._x = 1.025
        await service.tick()
        await service.tick()
        self.assertEqual(c.io.calls[-1], (5, False))
        self.assertFalse(service.dock_latched)


    async def test_explicit_non_cp_station_vetoes_stale_cp_target_and_prevents_do5_chatter(self):
        c = FakeClient()
        c._station = "LM5"
        c._task_status = 4
        c._target_id = "CP1"      # stale completed navigation metadata
        c._pending_station = "CP1" # stale pending metadata
        c._battery_known = False
        service = SeerAutoChargeService(c, self.cfg())

        # Repeated polls at LM5 must never re-latch DO5 from stale CP target data.
        for _ in range(10):
            await service.tick()
        self.assertNotIn((5, True), c.io.calls)
        self.assertFalse(service.dock_latched)
        self.assertIn("current_station=LM5", service.dock_status_reason)
        self.assertIn("charge CP CP1", service.dock_status_reason)

    async def test_charging_forces_do5_immediately_even_without_station_or_pose(self):
        c = FakeClient()
        c._station = ""
        c._target_id = ""
        c._pending_station = ""
        c._location_known = False
        c._charging = True
        c._task_status = 2
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertTrue(service.dock_latched)
        self.assertIn("charging=true", service.dock_status_reason)

    async def test_controller_do_feedback_reasserts_dock_output(self):
        c = FakeClient()
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertEqual(c.io.calls.count((5, True)), 1)
        # Simulate controller/relay output dropping while the local latch remains ON.
        c.io.cache.latest = {"DO": [{"id": 5, "status": False, "valid": True}]}
        await service.tick()
        self.assertEqual(c.io.calls.count((5, True)), 2)

    async def test_active_task_is_not_interrupted(self):
        c = FakeClient()
        c._station = ""
        c._task_status = 2
        c._battery = 10.0
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertEqual(c.navigation.calls, [])

    def test_config_rejects_bad_thresholds_or_shared_do(self):
        with self.assertRaises(ValueError):
            AutoChargeConfig(enabled=True, low_soc=80, high_soc=80)
        with self.assertRaises(ValueError):
            AutoChargeConfig(enabled=True, charge_do=5, docked_signal_do=5)
        with self.assertRaises(ValueError):
            AutoChargeConfig(
                enabled=True,
                dock_position_tolerance_mm=5.0,
                dock_release_position_tolerance_mm=3.0,
            )



    async def test_auto_charge_post_push_runs_once_after_cp_arrival_and_inhibits_do5_until_done(self):
        c = FakeClient()
        cfg = AutoChargeConfig(
            enabled=True, charge_cp="CP1", low_soc=30.0, high_soc=80.0,
            charge_do=2, docked_signal_do=5, poll_interval_sec=0.5,
            dock_confirm_count=3, reconnect_delay_sec=3.0,
            dock_position_tolerance_mm=3.0, dock_angle_tolerance_deg=0.3,
            dock_release_position_tolerance_mm=15.0, dock_release_angle_tolerance_deg=1.0,
            post_push_enabled=True, post_push_distance_mm=18.0, post_push_speed_mps=0.015,
        )
        service = SeerAutoChargeService(c, cfg)
        await service.tick()
        self.assertEqual(c.navigation.calls, ["CP1"])
        self.assertTrue(service.post_push_pending)
        self.assertNotIn((5, True), c.io.calls)

        c._station = "CP1"
        c._task_status = 4
        c._pending_station = "CP1"
        c._x, c._y, c._th = 1.0, 2.0, 0.0
        await service.tick()
        self.assertEqual(c.straight_mm_calls, [(18.0, 0.015)])
        self.assertFalse(service.post_push_pending)
        for _ in range(3):
            await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertEqual(len(c.straight_mm_calls), 1)

    async def test_charging_is_higher_priority_than_post_push_inhibit(self):
        c = FakeClient()
        c._station = "CP1"
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        service.arm_post_push("CP1", source="path-nav")
        await service.tick()
        self.assertIn((5, True), c.io.calls)
        self.assertIn("charging=true", service.dock_status_reason)
        service.complete_post_push(success=True)
        await service.tick()
        self.assertTrue(service.dock_latched)

    async def test_charge_off_alone_stays_docked_even_at_high_soc(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y, c._th = 1.020, 2.0, 0.0  # physically pushed 20mm past map CP
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        self.assertEqual(service._dock_reference_pose_native, (1.020, 2.0, 0.0))
        c._charging = False
        c._battery = 95.0
        c._station = "CP1"
        for _ in range(5):
            await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertNotIn((5, False), c.io.calls)

    async def test_charge_off_motion_and_distance_then_station_still_cp_releases(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        await service.tick()
        c._speed = 0.04
        c._x = 1.030  # only 10mm from actual charging point
        await service.tick()
        self.assertTrue(service.dock_latched)
        c._speed = 0.0
        c._x = 1.039  # now 19mm; movement evidence was seen earlier
        await service.tick()
        self.assertTrue(service.dock_latched) # first release poll
        await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))
        # CP1 remains stale; cannot re-arm from that station name.
        for _ in range(5):
            await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls.count((5, True)), 1)

    async def test_charging_resumes_at_new_pose_resets_anchor(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        c._speed = 0.04
        c._x = 1.060
        await service.tick()
        await service.tick()
        self.assertFalse(service.dock_latched)
        c._speed = 0.0
        c._x = 1.070
        c._charging = True
        await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertEqual(service._dock_reference_pose_native, (1.070, 2.0, 0.0))
        self.assertEqual(c.io.calls[-1], (5, True))

    async def test_charging_off_angle_departure_releases_without_motion(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        c._th = math.radians(1.5)
        await service.tick()
        await service.tick()
        self.assertFalse(service.dock_latched)  # yaw > 1 deg for two polls, speed zero
        self.assertEqual(c.io.calls[-1], (5, False))

    async def test_charging_true_remains_highest_priority_when_pose_out_of_range(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._x = 1.200  # 180 mm away from captured charge pose
        c._th = math.radians(10.0)
        for _ in range(4):
            await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertEqual(c.io.calls.count((5, False)), 0)
        self.assertIn("charging=true", service.dock_status_reason)

    async def test_one_outlier_does_not_clear_dock_latch(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        c._x = 1.040
        await service.tick()  # first outlier, stays ON
        self.assertTrue(service.dock_latched)
        c._x = 1.021
        await service.tick()  # reset release counter
        self.assertTrue(service.dock_latched)
        c._x = 1.040
        await service.tick()  # one sample again
        self.assertTrue(service.dock_latched)
        await service.tick()  # second consecutive sample
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))

    async def test_missing_pose_resets_release_counter(self):
        c = FakeClient()
        c._station = "CP1"
        c._x, c._y = 1.020, 2.0
        c._charging = True
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        c._x = 1.050
        await service.tick()
        self.assertTrue(service.dock_latched)
        c._location_known = False
        await service.tick()
        self.assertTrue(service.dock_latched)
        c._location_known = True
        await service.tick()
        self.assertTrue(service.dock_latched)
        await service.tick()
        self.assertFalse(service.dock_latched)

    async def test_missing_pose_keeps_existing_dock_latch_after_charge_off(self):
        c = FakeClient()
        c._charging = True
        c._location_known = False
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        c._station = "LM5"
        c._speed = 0.2
        for _ in range(3):
            await service.tick()
        self.assertTrue(service.dock_latched)
        self.assertNotIn((5, False), c.io.calls)

    async def test_repeated_position_measurements_show_motion_without_speed(self):
        c = FakeClient()
        c._charging = True
        c._x, c._y = 1.020, 2.0
        service = SeerAutoChargeService(c, self.cfg())
        await service.tick()
        c._charging = False
        await service.tick()
        for position in (1.024, 1.028, 1.032, 1.037, 1.040):
            c._x = position
            await service.tick()
        self.assertFalse(service.dock_latched)
        self.assertEqual(c.io.calls[-1], (5, False))


if __name__ == "__main__":
    unittest.main()
