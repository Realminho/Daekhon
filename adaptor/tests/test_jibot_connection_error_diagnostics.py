"""JIBOT_CONNECTION_LOST 에 워치독 진단이 붙는지.

새 토픽을 만들지 않고 이미 FMS 로 가는 에러를 확장한다. FMS 가 모르는 키는
무시하고 지나가므로 FMS 쪽 변경 없이 배포할 수 있다.
"""
import asyncio
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from protocol.vda_2_0_0.vda5050_2_0_0_state import ErrorType
from tests._stop_reason_harness import make_adapter, start_state


def connection_error(adapter):
    for err in adapter.state.errors:
        if err.error_type == ErrorType.JIBOT_CONNECTION_LOST:
            return err
    return None


def refs(error):
    return {r.reference_key: r.reference_value for r in error.error_references}


class ConnectionErrorDiagnosticsTest(unittest.IsolatedAsyncioTestCase):
    async def test_diagnosis_is_attached_and_base_refs_survive(self):
        adapter = make_adapter()
        task = await start_state(adapter)
        try:
            adapter._vehicle.robot_ip = "127.0.0.1"
            adapter._vehicle.robot_port = 7273
            # FakeVehicle.is_connected() 가 상수 True 를 반환하므로 속성이 아니라
            # 메서드 자체를 갈아끼워야 링크가 끊긴 것으로 인식된다.
            adapter._vehicle.is_connected = lambda: False
            adapter._host_diagnose = lambda ip: {
                "serialPorts": "0",
                "usbDownstream": "0",
                "watchdogRebinds": "3",
                "watchdogGaveUp": "serial=absent",
                "remedy": "hostReboot",
            }
            adapter._refresh_jibot_connection_errors()
            error = connection_error(adapter)
            self.assertIsNotNone(error)
            found = refs(error)
            self.assertEqual(found["robotIp"], "127.0.0.1")
            self.assertEqual(found["robotPort"], "7273")
            self.assertEqual(found["reason"], "disconnected")
            self.assertEqual(found["remedy"], "hostReboot")
            self.assertEqual(found["watchdogGaveUp"], "serial=absent")
        finally:
            task.cancel()

    async def test_empty_diagnosis_leaves_base_refs_only(self):
        adapter = make_adapter()
        task = await start_state(adapter)
        try:
            adapter._vehicle.robot_ip = "192.0.2.1"
            adapter._vehicle.robot_port = 7273
            adapter._vehicle.is_connected = lambda: False
            adapter._host_diagnose = lambda ip: {}
            adapter._refresh_jibot_connection_errors()
            found = refs(connection_error(adapter))
            self.assertEqual(set(found), {"robotIp", "robotPort", "reason"})
        finally:
            task.cancel()

    async def test_diagnosis_failure_does_not_break_the_error(self):
        adapter = make_adapter()
        task = await start_state(adapter)
        try:
            adapter._vehicle.robot_ip = "127.0.0.1"
            adapter._vehicle.is_connected = lambda: False

            def boom(_ip):
                raise RuntimeError("sysfs exploded")

            adapter._host_diagnose = boom
            adapter._refresh_jibot_connection_errors()
            self.assertIsNotNone(connection_error(adapter))
        finally:
            task.cancel()


if __name__ == "__main__":
    unittest.main()
