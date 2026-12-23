import asyncio
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from bms_ros_listener import BmsRosListener, start_bms_listener


class FakeConfig:
    enabled = True
    topic = "/jrobot_status"
    ros_setup = "/x/setup.bash"
    ros_master_uri = "http://localhost:11311"
    stale_after_sec = 0.05
    restart_backoff_sec = 0.0


class FakeVehicle:
    def __init__(self):
        self.clear_calls = 0

    def set_bms(self, voltage, current):
        pass

    def clear_bms(self):
        self.clear_calls += 1


class EofStdout:
    async def readline(self):
        return b""  # immediate EOF -> _run_once returns at once


class FakeProc:
    def __init__(self):
        self.stdout = EofStdout()
        self.returncode = None  # alive, like a real child -> _terminate calls terminate()
        self.terminated = False

    def terminate(self):
        self.terminated = True

    async def wait(self):
        return 0


class SilentStdout:
    """열려는 있으나 한 줄도 주지 않는 stdout — 타입을 잘못 잡은 `rostopic echo`."""

    async def readline(self):
        await asyncio.Event().wait()


class SilentProc(FakeProc):
    def __init__(self):
        super().__init__()
        self.stdout = SilentStdout()


class FullFakeVehicle(FakeVehicle):
    """safety 훅까지 갖춘 vehicle. 이게 없으면 _consume 이 AttributeError 로 빠져
    supervisor 의 예외 경로를 타므로, 정작 검증하려는 정상 복귀 경로가 가려진다."""

    def set_robot_safety(self, safety):
        pass

    def clear_robot_safety(self):
        pass


class _StopLoop(Exception):
    pass


class CommandTest(unittest.TestCase):
    def test_command_sources_ros_and_echoes_topic(self):
        listener = BmsRosListener(FakeVehicle(), FakeConfig())
        cmd = listener.command()
        self.assertEqual(cmd[0], "bash")
        self.assertEqual(cmd[1], "-lc")
        self.assertIn("source /x/setup.bash", cmd[2])
        self.assertIn("export ROS_MASTER_URI=http://localhost:11311", cmd[2])
        self.assertIn("exec rostopic echo -p /jrobot_status", cmd[2])


class RunSupervisionTest(unittest.IsolatedAsyncioTestCase):
    async def test_run_restarts_until_sleep_stops_it(self):
        vehicle = FakeVehicle()
        spawned = []

        async def fake_spawn():
            proc = FakeProc()
            spawned.append(proc)
            return proc

        calls = {"n": 0}

        async def fake_sleep(_):
            calls["n"] += 1
            if calls["n"] >= 3:
                raise _StopLoop

        listener = BmsRosListener(vehicle, FakeConfig(), spawn=fake_spawn, sleep=fake_sleep)
        with self.assertRaises(_StopLoop):
            await listener.run()

        self.assertEqual(len(spawned), 3)               # respawned each cycle
        self.assertTrue(all(p.terminated for p in spawned))
        self.assertGreaterEqual(vehicle.clear_calls, 3)  # cleared between cycles

    async def test_run_respawns_a_silent_child(self):
        """무음 자식은 EOF 를 내지 않으므로, 스톨 복귀로 종료·재기동돼야 한다.

        2026-08-25 06:50 .61 의 실제 고장 경로다. 기존 테스트는 즉시 EOF 를 주는
        stdout 을 써서 이 경로를 한 번도 지나가지 않았다.
        """
        vehicle = FullFakeVehicle()
        spawned = []

        async def fake_spawn():
            proc = SilentProc()
            spawned.append(proc)
            return proc

        async def fake_sleep(_seconds):
            if len(spawned) >= 3:
                raise _StopLoop

        listener = BmsRosListener(
            vehicle, FakeConfig(), spawn=fake_spawn, sleep=fake_sleep
        )
        with self.assertRaises(_StopLoop):
            await listener.run()

        self.assertEqual(len(spawned), 3)                    # 무음마다 재기동
        self.assertTrue(all(p.terminated for p in spawned))  # 이전 자식은 정리됨

    async def test_run_disabled_does_not_spawn(self):
        vehicle = FakeVehicle()
        spawned = []

        async def fake_spawn():
            spawned.append(1)
            return FakeProc()

        cfg = FakeConfig()
        cfg.enabled = False
        listener = BmsRosListener(vehicle, cfg, spawn=fake_spawn)
        await listener.run()
        self.assertEqual(spawned, [])


class StartHelperTest(unittest.IsolatedAsyncioTestCase):
    async def test_returns_none_for_simulator(self):
        self.assertIsNone(start_bms_listener(FakeVehicle(), FakeConfig(), simulator=True))

    async def test_returns_none_when_disabled(self):
        cfg = FakeConfig()
        cfg.enabled = False
        self.assertIsNone(start_bms_listener(FakeVehicle(), cfg, simulator=False))

    async def test_returns_task_when_enabled(self):
        task = start_bms_listener(FakeVehicle(), FakeConfig(), simulator=False)
        self.assertIsNotNone(task)
        task.cancel()  # cancel before it yields -> no real subprocess spawned
        try:
            await task
        except asyncio.CancelledError:
            pass


if __name__ == "__main__":
    unittest.main()
