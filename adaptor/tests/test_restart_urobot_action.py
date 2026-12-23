"""restartUrobot — 벤더 제어 스택(urobot.service)만 FMS 에서 재시작한다.

게이트를 rebootHost 에서 그대로 베끼지 않는 것이 이 테스트의 핵심이다.
rebootHost 는 7273 이 살아 있으면 거절하는데, 같은 게이트를 여기 걸면 이 액션이
쓰여야 할 상황(스택은 떠 있는데 엉킴)에서 정확히 거절한다.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from core.factsheet import INSTANT_ACTION_TYPES
from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus  # adapter_jibot.py:31 과 동일 정본
from tests._stop_reason_harness import make_adapter, start_state


class FakeParam:
    def __init__(self, key, value):
        self.key = key
        self.value = value

    def to_dict(self):
        return {"key": self.key, "value": self.value}


class FakeBlockingType:
    value = "NONE"


class FakeAction:
    def __init__(self, **params):
        self.action_id = "ia-1"
        self.action_type = "restartUrobot"
        self.action_descriptor = None
        self.blocking_type = FakeBlockingType()
        self.action_parameters = [FakeParam(k, v) for k, v in params.items()]


class FakeUnit:
    def __init__(self, ok=True, message="restart urobot.service: ok"):
        self.calls = 0
        self.ok = ok
        self.message = message

    def restart(self):
        self.calls += 1
        return (self.ok, self.message)


class RestartUrobotTest(unittest.IsolatedAsyncioTestCase):
    def test_action_type_is_registered(self):
        """factsheet 로 노출돼야 FMS 가 지원 여부를 발견한다."""
        self.assertIn("restartUrobot", INSTANT_ACTION_TYPES)

    async def _adapter(self, robot_ip="127.0.0.1", ok=True, message="restart urobot.service: ok"):
        adapter = make_adapter()
        task = await start_state(adapter)
        adapter._vehicle.robot_ip = robot_ip
        adapter._vehicle.robot_port = 7273
        adapter._urobot_controller = FakeUnit(ok=ok, message=message)
        self.statuses = []
        adapter._update_instant_action_status = (
            lambda aid, status, result_description=None: self.statuses.append(
                (status, result_description or "")
            )
        )
        return adapter, task

    async def test_remote_vehicle_is_refused(self):
        adapter, task = await self._adapter(robot_ip="192.0.2.1")
        try:
            adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._urobot_controller.calls, 0)
            self.assertEqual(self.statuses[-1][0], ActionStatus.FAILED)
            self.assertIn("not this host", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_unset_vehicle_ip_is_refused(self):
        adapter, task = await self._adapter(robot_ip="")
        try:
            adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._urobot_controller.calls, 0)
            self.assertIn("not configured", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_missing_confirm_is_refused(self):
        adapter, task = await self._adapter()
        try:
            adapter._handle_restart_urobot_instant_action(FakeAction())
            self.assertEqual(adapter._urobot_controller.calls, 0)
            self.assertIn("confirm=true", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_live_port_is_not_a_gate(self):
        """rebootHost 와 달리 7273 이 살아 있어도 실행한다 — 그게 이 액션의 용도다."""
        adapter, task = await self._adapter()
        try:
            adapter._reboot_port_is_up = lambda: True
            adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._urobot_controller.calls, 1)
            self.assertEqual(self.statuses[-1][0], ActionStatus.FINISHED)
        finally:
            task.cancel()

    async def test_confirm_accepts_house_truthy_forms(self):
        """VDA5050 파라미터가 JSON true 로 오면 파이썬에서 'True' 가 된다."""
        for raw in (True, "TRUE", "yes", "on", "1"):
            adapter, task = await self._adapter()
            try:
                adapter._handle_restart_urobot_instant_action(FakeAction(confirm=raw))
                self.assertEqual(
                    adapter._urobot_controller.calls, 1, f"confirm={raw!r}"
                )
            finally:
                task.cancel()

    async def test_polkit_denial_gets_an_actionable_hint(self):
        """폴킷 룰이 빠진 호스트에서 오퍼레이터가 볼 것은 이 메시지 하나다.

        가짜 컨트롤러가 아니라 진짜 SystemdController 를 쓴다 — use_sudo=False 라
        systemd.py 의 sudo 안내 분기에는 절대 닿지 않고, polkit 원문만 올라온다는
        것이 이 테스트가 지키려는 사실이다.
        """
        from core.systemd import SystemdController

        controller = SystemdController("urobot.service", use_sudo=False)
        controller.have_systemctl = True
        controller._run = lambda args, sudo: (1, "", "Interactive authentication required.")

        adapter, task = await self._adapter()
        adapter._urobot_controller = controller
        try:
            adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
            status, detail = self.statuses[-1]
            self.assertEqual(status, ActionStatus.FAILED)
            self.assertIn("Interactive authentication required", detail)
            self.assertIn("setup-adaptor-service.sh", detail)
        finally:
            task.cancel()

    async def test_unrelated_failure_is_not_dressed_up_as_a_permission_problem(self):
        adapter, task = await self._adapter(
            ok=False, message="Unit urobot.service not found."
        )
        try:
            adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
            self.assertEqual(self.statuses[-1][0], ActionStatus.FAILED)
            self.assertNotIn("setup-adaptor-service.sh", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_result_says_whether_an_order_was_cut(self):
        """주행 중 재시작은 막지 않는다 — 대신 무엇을 끊었는지 결과에 남긴다."""
        for in_flight, expected in ((True, "orderInFlight=true"), (False, "orderInFlight=false")):
            adapter, task = await self._adapter()
            try:
                adapter._order_motion_in_flight = lambda: in_flight
                adapter._handle_restart_urobot_instant_action(FakeAction(confirm="true"))
                self.assertEqual(self.statuses[-1][0], ActionStatus.FINISHED)
                self.assertIn(expected, self.statuses[-1][1])
            finally:
                task.cancel()


if __name__ == "__main__":
    unittest.main()
