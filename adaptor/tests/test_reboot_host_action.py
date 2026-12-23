"""rebootHost — 마지막 수단인 호스트 재부팅을 FMS 에서 실행한다.

게이트가 confirm 하나뿐인 것은 타협이 아니라 제약이다: 로봇이 작업 중인지 알려면
7273 으로 상태를 읽어야 하는데, 7273 이 죽었다는 것이 이 액션의 전제다.
"""
import asyncio
import io
import sys
import threading
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from core.factsheet import INSTANT_ACTION_TYPES
from protocol.vda5050_3_0.messages import State as V3State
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
        self.action_type = "rebootHost"
        self.action_descriptor = None
        self.blocking_type = FakeBlockingType()
        self.action_parameters = [FakeParam(k, v) for k, v in params.items()]


class FakeHeader:
    header_id = 7
    version = "3.0.0"
    serial_number = ""


class FakeInstantActions:
    """instant_actions_accept_procedure 가 읽는 필드만 갖춘 요청."""

    def __init__(self, *actions):
        self.header = FakeHeader()
        self.actions = list(actions)


class FakeHost:
    def __init__(self, ok=True):
        self.calls = 0
        self.ok = ok

    def reboot(self):
        self.calls += 1
        return (self.ok, "reboot requested" if self.ok else "denied")


class RebootHostTest(unittest.IsolatedAsyncioTestCase):
    def test_action_type_is_registered(self):
        """factsheet 로 노출돼야 FMS 가 지원 여부를 발견한다."""
        self.assertIn("rebootHost", INSTANT_ACTION_TYPES)

    async def _adapter(self, robot_ip="127.0.0.1", port_up=False, stub_status=True):
        adapter = make_adapter()
        task = await start_state(adapter)
        adapter._vehicle.robot_ip = robot_ip
        adapter._vehicle.robot_port = 7273
        adapter._host_controller = FakeHost()
        adapter._reboot_port_is_up = lambda: port_up
        adapter._reboot_permission = lambda: True
        self.statuses = []
        if stub_status:
            # 발행되는 메시지 자체를 보는 테스트는 진짜 구현이 돌아야 하므로
            # stub_status=False 로 끈다.
            adapter._update_instant_action_status = (
                lambda aid, status, result_description=None: self.statuses.append(
                    (status, result_description or "")
                )
            )
        return adapter, task

    async def test_remote_vehicle_is_refused(self):
        adapter, task = await self._adapter(robot_ip="192.0.2.1")
        try:
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._host_controller.calls, 0)
            self.assertEqual(self.statuses[-1][0], ActionStatus.FAILED)
            self.assertIn("not this host", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_unset_vehicle_ip_is_refused(self):
        adapter, task = await self._adapter(robot_ip="")
        try:
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._host_controller.calls, 0)
            self.assertIn("not configured", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_live_port_is_refused(self):
        adapter, task = await self._adapter(port_up=True)
        try:
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._host_controller.calls, 0)
            self.assertIn("7273 is up", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_missing_confirm_is_refused(self):
        adapter, task = await self._adapter()
        try:
            adapter._handle_reboot_host_instant_action(FakeAction())
            self.assertEqual(adapter._host_controller.calls, 0)
            self.assertIn("confirm=true", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_confirm_accepts_house_truthy_forms(self):
        """VDA5050 파라미터가 JSON true 로 오면 파이썬에서 'True' 가 된다."""
        for raw in (True, "TRUE", "yes", "on", "1"):
            adapter, task = await self._adapter()
            try:
                adapter._handle_reboot_host_instant_action(FakeAction(confirm=raw))
                self.assertEqual(
                    adapter._host_controller.calls, 1, f"confirm={raw!r}"
                )
            finally:
                task.cancel()

    async def test_no_permission_is_refused_with_actionable_message(self):
        adapter, task = await self._adapter()
        try:
            adapter._reboot_permission = lambda: False
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(adapter._host_controller.calls, 0)
            self.assertIn("setup-adaptor-service.sh", self.statuses[-1][1])
        finally:
            task.cancel()

    async def test_finished_is_flushed_before_reboot(self):
        """순서가 뒤집히면 FMS 는 액션이 끝났는지 영영 모른다."""
        adapter, task = await self._adapter()
        order = []

        class Info:
            def wait_for_publish(self, timeout=None):
                order.append("flush")

        adapter._vda3.publish_state = lambda state, qos=0: order.append(
            f"publish:{qos}"
        ) or Info()
        adapter._host_controller.reboot = lambda: (order.append("reboot"), (True, "ok"))[1]
        try:
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(order, ["publish:1", "flush", "reboot"])
        finally:
            task.cancel()

    async def test_result_carries_blast_radius(self):
        """호스트 재부팅은 형제 인스턴스를 전부 내린다. 오퍼레이터가 알아야 한다."""
        adapter, task = await self._adapter()
        try:
            adapter._reboot_sibling_count = lambda: 3
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            finished = [s for s in self.statuses if s[0] == ActionStatus.FINISHED]
            self.assertIn("instances=3", finished[-1][1])
        finally:
            task.cancel()

    async def test_unknown_instance_count_is_omitted(self):
        adapter, task = await self._adapter()
        try:
            adapter._reboot_sibling_count = lambda: None
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            finished = [s for s in self.statuses if s[0] == ActionStatus.FINISHED]
            self.assertNotIn("instances=", finished[-1][1])
        finally:
            task.cancel()

    async def test_flush_error_still_reboots(self):
        """paho 는 rc>0 일 때만 예외를 던진다(2.1.0 client.py:553-554). 그 경로."""
        adapter, task = await self._adapter()
        order = []

        class Info:
            def wait_for_publish(self, timeout=None):
                raise RuntimeError("no PUBACK")

        adapter._vda3.publish_state = lambda state, qos=0: Info()
        adapter._host_controller.reboot = lambda: (order.append("reboot"), (True, "ok"))[1]
        try:
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(order, ["reboot"])
        finally:
            task.cancel()

    async def test_flush_timeout_is_logged_and_still_reboots(self):
        """타임아웃은 예외로 오지 않는다.

        paho 는 rc==0 이면 대기가 만료돼도 조용히 돌아온다
        (2.1.0 client.py:556-566). 예외를 기다리면 타임아웃은 영영 감지되지 않으므로
        is_published() 로 직접 확인해야 하고, 그래도 재부팅은 진행해야 한다
        (설계 문서 4.3절).
        """
        adapter, task = await self._adapter()
        order = []

        class Info:
            """실제 paho 타임아웃 모양: 예외 없이 돌아오고 미발행으로 보고한다."""

            def wait_for_publish(self, timeout=None):
                return None

            def is_published(self):
                return False

        adapter._vda3.publish_state = lambda state, qos=0: Info()
        adapter._host_controller.reboot = lambda: (order.append("reboot"), (True, "ok"))[1]
        buffer = io.StringIO()
        try:
            with redirect_stdout(buffer):
                adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))
            self.assertEqual(order, ["reboot"])
            self.assertIn("state flush timed out", buffer.getvalue())
        finally:
            task.cancel()

    async def test_flush_publishes_the_v3_message_with_a_fresh_header(self):
        """2.0 State 를 그대로 보내면 결과가 actionResult 가 아니라
        resultDescription 으로 나가 3.0 FMS 가 읽지 못한다. blast radius 고지가
        통째로 사라지는 자리다. headerId 도 새로 올려야 재전송으로 버려지지 않는다.
        """
        adapter, task = await self._adapter(stub_status=False)
        try:
            adapter._reboot_sibling_count = lambda: 3
            published = []

            class Info:
                def wait_for_publish(self, timeout=None):
                    return None

                def is_published(self):
                    return True

            adapter._vda3.publish_state = lambda msg, qos=0: (
                published.append((qos, msg)) or Info()
            )
            adapter._host_controller.reboot = lambda: (True, "ok")

            # 하트비트를 한 번 흘려 직전 headerId 를 확보한다(interval_sec=0.02).
            await asyncio.sleep(0.08)
            baseline = [msg for qos, msg in published if qos == 0][-1]

            # 핸들러를 직접 부르지 않고 실제 진입점을 탄다. WAITING 항목을
            # instant_action_states 에 넣어 주는 것이 이 함수이므로(:7240-7249),
            # 직접 부르면 테스트가 검증해야 할 전제를 테스트가 만들어버린다.
            adapter.instant_actions_accept_procedure(
                FakeInstantActions(FakeAction(confirm="true"))
            )

            flushed = [msg for qos, msg in published if qos == 1]
            self.assertEqual(len(flushed), 1)
            message = flushed[0]
            self.assertIsInstance(message, V3State)
            self.assertIsNot(message, adapter.state)
            self.assertNotEqual(
                message.header.header_id, baseline.header.header_id
            )

            action_state = message.to_dict()["instantActionStates"][0]
            self.assertEqual(action_state["actionId"], "ia-1")
            self.assertEqual(action_state["actionStatus"], "FINISHED")
            self.assertIn("instances=3", action_state["actionResult"])
            self.assertNotIn("resultDescription", action_state)
        finally:
            task.cancel()

    async def test_flush_runs_on_the_adapter_loop_not_the_caller_thread(self):
        """paho 는 on_message 콜백을 네트워크 스레드에서 그대로 실행한다.

        그 스레드에서 wait_for_publish() 로 막으면 PUBLISH 를 써 보내고 PUBACK 을
        읽을 루프 자신이 멈춰 대기가 타임아웃으로만 끝난다. 발행과 재부팅은
        반드시 어댑터 이벤트 루프에서 일어나야 한다.
        """
        adapter, task = await self._adapter()
        loop_thread = threading.get_ident()  # 테스트 본문 = 어댑터 루프 스레드
        seen = {}
        finished = asyncio.Event()

        class Info:
            def wait_for_publish(self, timeout=None):
                return None

            def is_published(self):
                return True

        def record_publish(msg, qos=0):
            if qos == 1:  # qos=0 은 하트비트라 무시한다
                seen["publish"] = threading.get_ident()
            return Info()

        def record_reboot():
            seen["reboot"] = threading.get_ident()
            adapter._loop.call_soon_threadsafe(finished.set)
            return (True, "ok")

        adapter._vda3.publish_state = record_publish
        adapter._host_controller.reboot = record_reboot

        def invoke_off_loop():
            seen["caller"] = threading.get_ident()
            adapter._handle_reboot_host_instant_action(FakeAction(confirm="true"))

        try:
            await asyncio.to_thread(invoke_off_loop)
            await asyncio.wait_for(finished.wait(), timeout=2.0)
            self.assertNotEqual(seen["caller"], loop_thread)
            self.assertEqual(seen["publish"], loop_thread)
            self.assertEqual(seen["reboot"], loop_thread)
        finally:
            task.cancel()


if __name__ == "__main__":
    unittest.main()
