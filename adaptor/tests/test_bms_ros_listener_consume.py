import asyncio
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from bms_ros_listener import BmsRosListener


class FakeConfig:
    enabled = True
    topic = "/jrobot_status"
    ros_setup = "/x/setup.bash"
    ros_master_uri = "http://localhost:11311"
    stale_after_sec = 0.05
    restart_backoff_sec = 0.01


class FakeVehicle:
    def __init__(self):
        self.set_calls = []
        self.clear_calls = 0

    def set_bms(self, voltage, current):
        self.set_calls.append((voltage, current))

    def clear_bms(self):
        self.clear_calls += 1

    def set_robot_safety(self, safety):
        pass

    def clear_robot_safety(self):
        pass


class ScriptedStream:
    """async readline() that yields queued byte lines then EOF (b'')."""

    def __init__(self, lines):
        self._lines = list(lines)

    async def readline(self):
        if self._lines:
            return self._lines.pop(0)
        return b""


class BlockingStream:
    async def readline(self):
        await asyncio.Event().wait()  # never returns -> triggers wait_for timeout


class HeaderThenBlockingStream:
    """헤더 한 줄만 주고 그 뒤로 영영 조용한 stream."""

    def __init__(self, header):
        self._header = header

    async def readline(self):
        if self._header is not None:
            header, self._header = self._header, None
            return header
        await asyncio.Event().wait()


HEADER = b"%time,field.charge,field.EQ,field.bms_voltage,field.bms_current,field.system_status\n"


class ConsumeTest(unittest.IsolatedAsyncioTestCase):
    async def test_header_then_rows_cache_values(self):
        vehicle = FakeVehicle()
        listener = BmsRosListener(vehicle, FakeConfig())
        stream = ScriptedStream([
            HEADER,
            b"1700000000,1,88,54.6,7.2,Normal\n",
            b"1700000001,1,88,54.7,7.1,Normal\n",
        ])
        await listener._consume(stream)
        self.assertEqual(vehicle.set_calls, [(54.6, 7.2), (54.7, 7.1)])

    async def test_data_before_header_ignored(self):
        vehicle = FakeVehicle()
        listener = BmsRosListener(vehicle, FakeConfig())
        stream = ScriptedStream([b"1700000000,1,88,54.6,7.2,Normal\n"])
        await listener._consume(stream)
        self.assertEqual(vehicle.set_calls, [])

    async def test_staleness_clears(self):
        vehicle = FakeVehicle()
        listener = BmsRosListener(vehicle, FakeConfig())
        task = asyncio.ensure_future(listener._consume(BlockingStream()))
        await asyncio.sleep(0.12)  # > stale_after_sec, allows >=1 timeout cycle
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        self.assertGreaterEqual(vehicle.clear_calls, 1)

    async def test_silent_child_returns_so_run_respawns_it(self):
        """무음 자식은 EOF를 내지 않으므로 _consume 이 스스로 빠져나와야 한다.

        2026-08-25 06:50 .61 에서 `rostopic echo` 가 부팅 경합으로 토픽 타입을
        `store_motor/RobotStatus` 로 잡는 바람에 퍼블리셔가
        `Dropping connection` 했다. 이때 자식은 죽지 않고 조용히 살아 있어서
        EOF 가 영영 오지 않는다. 스톨에서 continue 로 같은 stdout 을 계속
        기다리면 그 부팅 내내 BMS 가 무음이 된다.
        """
        vehicle = FakeVehicle()
        listener = BmsRosListener(vehicle, FakeConfig())
        await asyncio.wait_for(listener._consume(BlockingStream()), timeout=1.0)
        self.assertGreaterEqual(vehicle.clear_calls, 1)

    async def test_silence_after_header_keeps_the_child(self):
        """헤더를 받은 뒤의 무음은 재시작 대상이 아니다.

        구독이 한 번 성립했다면 퍼블리셔가 잠깐 사라진 것이고 ROS 가 다시 붙는다.
        여기서까지 자식을 재시작하면 부팅 혼잡 중에 33초마다 bash+rostopic 을
        새로 띄우는 비용만 생긴다. 값은 비우되 자식은 유지해야 한다.
        """
        vehicle = FakeVehicle()
        listener = BmsRosListener(vehicle, FakeConfig())
        task = asyncio.ensure_future(
            listener._consume(HeaderThenBlockingStream(HEADER))
        )
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wait_for(asyncio.shield(task), timeout=0.3)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        self.assertGreaterEqual(vehicle.clear_calls, 1)


if __name__ == "__main__":
    unittest.main()
