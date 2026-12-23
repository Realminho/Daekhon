"""restartAdapter — 어댑터 프로세스 자신을 정상 종료 경로로 다시 띄운다.

restartUrobot 이 벤더 제어 스택을 되살리는 것과 달리, 이쪽은 **어댑터의 인메모리
상태**가 엉켰을 때의 유일한 원격 레버다(구간 goto 마커처럼 어떤 인스턴트 액션으로도
지울 수 없는 값이 그 예다).
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

import main as adaptor_main
from core.factsheet import INSTANT_ACTION_TYPES
from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus  # adapter_jibot.py:31 과 동일 정본
from tests._stop_reason_harness import make_adapter, start_state


class FakeParam:
    def __init__(self, key, value):
        self.key = key
        self.value = value

    def to_dict(self):
        return {"key": self.key, "value": self.value}


class FakeAction:
    def __init__(self, **params):
        self.action_id = "ia-1"
        self.action_type = "restartAdapter"
        self.action_descriptor = None
        self.action_parameters = [FakeParam(k, v) for k, v in params.items()]


class RestartAdapterTest(unittest.IsolatedAsyncioTestCase):
    def test_action_type_is_registered(self):
        """factsheet 로 노출돼야 FMS 가 지원 여부를 발견한다."""
        self.assertIn("restartAdapter", INSTANT_ACTION_TYPES)

    def test_restart_exit_code_is_not_zero_or_one(self):
        """journal 에서 크래시/정상 종료와 구분되어야 하고, non-zero 여야
        Restart=on-failure 가 되살린다."""
        self.assertNotIn(adaptor_main.RESTART_EXIT_CODE, (0, 1))
        self.assertNotEqual(adaptor_main.RESTART_EXIT_CODE, 0)

    async def _adapter(self, uptime_sec=120.0):
        adapter = make_adapter()
        task = await start_state(adapter)
        adapter._adapter_started_at = time.time() - uptime_sec
        adapter._work_in_progress = None
        adapter._manual_control_active = False
        adapter._order_motion_in_flight = lambda: False
        self.statuses = []
        adapter._update_instant_action_status = (
            lambda aid, status, result_description=None: self.statuses.append(
                (status, result_description or "")
            )
        )
        return adapter, task

    async def test_idle_and_settled_requests_the_restart(self):
        adapter, task = await self._adapter()
        try:
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertTrue(adapter.restart_requested)
            self.assertEqual(self.statuses[-1][0], ActionStatus.FINISHED)
        finally:
            task.cancel()

    async def test_missing_confirm_is_refused(self):
        adapter, task = await self._adapter()
        try:
            adapter._handle_restart_adapter_instant_action(FakeAction())
            self.assertFalse(adapter.restart_requested)
            self.assertIn("confirm=true", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_restart_right_after_boot_is_refused(self):
        """systemd start limit(기본 10초에 5회)에 걸리면 유닛이 failed 로 주저앉는다."""
        adapter, task = await self._adapter(uptime_sec=1.0)
        try:
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertFalse(adapter.restart_requested)
            self.assertIn("uptime", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_order_in_flight_is_refused_with_the_next_step(self):
        """프로세스가 죽어도 로봇은 안 멈춘다 — 주행 중 재시작은 감시자 없는 주행을 만든다."""
        adapter, task = await self._adapter()
        try:
            adapter._order_motion_in_flight = lambda: True
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertFalse(adapter.restart_requested)
            self.assertIn("cancelOrder", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_work_in_progress_is_refused(self):
        adapter, task = await self._adapter()
        try:
            adapter._work_in_progress = "loading"
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertFalse(adapter.restart_requested)
            self.assertIn("loading", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_group_restart_blast_radius_is_reported(self):
        """멀티로봇 배포에서는 형제 인스턴스가 함께 내려간다. 오퍼레이터가 알아야 한다."""
        adapter, task = await self._adapter()
        try:
            adapter._reboot_sibling_count = lambda: 3
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertIn("instances=3", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_single_instance_omits_the_group_note(self):
        adapter, task = await self._adapter()
        try:
            adapter._reboot_sibling_count = lambda: 1
            adapter._handle_restart_adapter_instant_action(FakeAction(confirm="true"))
            self.assertNotIn("instances=", self.statuses[-1][1])
        finally:
            task.cancel()


if __name__ == "__main__":
    unittest.main()
