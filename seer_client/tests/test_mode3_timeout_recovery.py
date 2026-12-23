"""Offline regressions for mode-3 slow links and charge/transport deadlines."""
import asyncio
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

import seer_client.dock_charge as docking
from mode3_test_helpers import stub_mode3_charger

pytestmark = pytest.mark.usefixtures("stub_mode3_charger")
from seer_client.client import SeerClient
from seer_client.control import SeerControlService
from seer_client.dock_charge import DockChargeError, run_dock_charge
from seer_client.docking_action import _safe_stop
from seer_client.protocol import ApiPort
from seer_client.connection import SeerPortConnection
from seer_client.protocol import HEADER_SIZE, pack_message, unpack_header, response_type_for
from seer_client.status import SeerStatusService


class Robot:
    def __init__(self, failure=""):
        self._emergency = self._blocked = self._charging = False
        self._dock_charge_in_progress = False
        self._charging_status_seq = 0
        self._x = self._y = 0.0
        self.auto_charge = None
        self.navigation = SimpleNamespace(goto_station=AsyncMock())
        self.io = SimpleNamespace(set_do=AsyncMock(side_effect=self.set_do),
                                  query=AsyncMock(side_effect=self.query))
        self.outputs = []
        self.output_on = False
        self.steps = 0
        self.events = []
        self.failure = failure
        self.failed_once = False
        self.stop_fails = False
        self.imu = SimpleNamespace(request=AsyncMock(side_effect=self.imu_request))
        self._ports = {ApiPort.STATE: self.imu}
        self.control = SeerControlService(self)

    def position_to_native(self, value):
        return value

    async def get_localization_info(self):
        return {'x': self._x, 'y': self._y, 'angle': 0., 'ret_code': 0}

    async def set_do(self, pin, on):
        self.outputs.append((pin, on))
        self.output_on = on

    async def query(self):
        if self.failure == "io" and not self.failed_once:
            self.failed_once = True
            raise TimeoutError("API1013 response timeout")
        return {"DO": [{"id": 2, "status": self.output_on, "valid": True}]}

    async def imu_request(self, api, body, *, timeout):
        assert timeout == 10.0
        if self.failure == "imu" and not self.failed_once:
            self.failed_once = True
            raise TimeoutError("API1014 response timeout after 10s")
        return {"yaw": 0.0}

    async def read_imu_heading_rad(self):
        return await SeerClient.read_imu_heading_rad(self)

    async def move_straight_imu_mm(self, *args, **kwargs):
        return await SeerClient.move_straight_imu_mm(self, *args, **kwargs)

    async def send_command(self, command, **kwargs):
        self.events.append((command, dict(kwargs)))
        if command == "stop":
            assert kwargs["timeout"] == 10.0
            if self.stop_fails:
                raise TimeoutError("stop lost")
            return {}
        assert command == "motion"
        assert kwargs["timeout"] == 10.0
        if self.stop_fails and not kwargs["vx"]:
            raise TimeoutError("zero lost")
        if kwargs["vx"]:
            self.steps += 1
            self._x += kwargs['vx'] * kwargs['duration'] / 1000
            if self.steps >= 3:
                self._charging = True
                self._charging_status_seq += 1
        kind = "forward" if kwargs["vx"] else "zero"
        if self.failure == "persistent" and kwargs["vx"]:
            self._charging = False
            raise TimeoutError("persistent forward timeout")
        if self.failure == kind and not self.failed_once:
            self.failed_once = True
            raise TimeoutError(f"{kind} response timeout after 10s")
        return {}


async def camera(robot, **kwargs):
    assert not robot.output_on
    return SimpleNamespace(success=True)


async def run(robot, **kwargs):
    kwargs.setdefault('post_charge_target_dz_mm', None)
    kwargs.setdefault('post_charge_push_speed_mps', .005)
    return await run_dock_charge(robot, camera_only=True,
        dock_mode="marker_charge_creep", dock_runner=camera,
        charging_timeout_s=100, **kwargs)


@pytest.mark.asyncio
@pytest.mark.parametrize("failure", ["imu", "forward", "zero", "io"])
async def test_transient_timeout_recovers_and_confirms_charge(failure):
    robot = Robot(failure)
    message = await run(robot)
    assert "charging=true" in message
    assert robot._dock_charge_status["state"] == "success"
    assert robot._dock_charge_status["recovery_count"] >= 1
    assert robot._dock_charge_status["last_timeout"]
    assert robot.output_on
    if failure in {"forward", "zero"}:
        first_stop = next(i for i, e in enumerate(robot.events) if e[0] == "stop")
        forwards = [i for i, e in enumerate(robot.events)
                    if e[0] == "motion" and e[1]["vx"]]
        assert forwards[0] < first_stop < forwards[1]


@pytest.mark.asyncio
async def test_persistent_timeouts_fail_with_cause_and_turn_off():
    robot = Robot("persistent")
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_COMM_TIMEOUT"):
        await run(robot)
    status = robot._dock_charge_status
    assert status["error_code"] == "CONTACT_PUSH_COMM_TIMEOUT"
    assert "forward ACK" in status["last_timeout"]
    assert status["charging_timeout_s"] == 100
    assert status["contact_elapsed_s"] < 10
    assert status["exception_type"] == "DockChargeError"
    assert robot.outputs[-1] == (2, False)
    assert robot.steps == 3


@pytest.mark.asyncio
async def test_unconfirmed_stop_never_resumes():
    robot = Robot("forward")
    robot.stop_fails = True
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_STOP_FAILED"):
        await run(robot)
    assert robot.steps == 1
    assert not robot.output_on


@pytest.mark.asyncio
async def test_real_charge_deadline_is_not_reset_by_recovery(monkeypatch):
    robot = Robot()
    clock = [0.0]
    monkeypatch.setattr(docking, "time", SimpleNamespace(
        time=time.time, monotonic=lambda: clock[0]))
    async def slow_step(*args, **kwargs):
        clock[0] += 60
        robot._x += .0005
        raise TimeoutError("API2010 simulated 60s including reconnect")
    robot.move_straight_imu_mm = slow_step
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_TIMEOUT"):
        await run(robot)
    status = robot._dock_charge_status
    assert status["contact_elapsed_s"] == 120
    assert status["charging_timeout_s"] == 100
    assert status["recovery_count"] == 1
    assert not robot.output_on


@pytest.mark.asyncio
async def test_safety_change_during_slow_imu_read_prevents_motion():
    robot = Robot()
    async def imu(*args, **kwargs):
        robot._emergency = True
        return {"yaw": 0}
    robot.imu.request.side_effect = imu
    with pytest.raises(RuntimeError, match="SAFETY_STOP"):
        await SeerClient.move_straight_imu_mm(robot, .5, .02, reference_yaw_rad=0)
    assert not robot.events


@pytest.mark.asyncio
async def test_motion_rejection_is_not_hidden_by_zero_timeout():
    robot = Robot()
    async def reject(command, **kwargs):
        if kwargs["vx"]:
            raise RuntimeError("controller rejected motion")
        raise TimeoutError("zero ACK lost")
    robot.send_command = reject
    with pytest.raises(RuntimeError, match="controller rejected motion") as error:
        await robot.move_straight_imu_mm(.5, .02, reference_yaw_rad=0)
    assert not isinstance(error.value, TimeoutError)


@pytest.mark.asyncio
async def test_explicit_stop_uses_ten_second_budget_and_zero_fallback():
    robot = Robot()
    original = robot.send_command
    async def stop_timeout(command, **kwargs):
        if command == "stop":
            raise TimeoutError("API2000 ACK lost")
        return await original(command, **kwargs)
    robot.send_command = stop_timeout
    result = await _safe_stop(robot, timeout_s=10)
    assert "fallback confirmed" in result
    assert robot.events[-1][1]["timeout"] == 10


@pytest.mark.asyncio
async def test_charging_during_lost_zero_ack_succeeds_after_confirmed_stop():
    robot = Robot("zero")
    original = robot.send_command
    async def contact(command, **kwargs):
        if command == "motion" and kwargs["vx"]:
            robot._charging = True
            robot._charging_status_seq += 1
        return await original(command, **kwargs)
    robot.send_command = contact
    await run(robot)
    assert robot.steps == 5  # first contact pulse, then four 0.5 mm seating pulses
    assert any(command == "stop" for command, _ in robot.events)
    assert robot._dock_charge_status["state"] == "success"


@pytest.mark.asyncio
async def test_cancellation_is_not_converted_to_recoverable_timeout():
    robot = Robot()
    async def cancel(command, **kwargs):
        if kwargs["vx"]:
            raise asyncio.CancelledError()
        raise TimeoutError("zero ACK lost")
    robot.send_command = cancel
    with pytest.raises(asyncio.CancelledError):
        await robot.move_straight_imu_mm(.5, .02, reference_yaw_rad=0)


@pytest.mark.asyncio
async def test_real_delayed_tcp_responses_exceed_old_limits_but_succeed():
    """Use loopback only: 1.1s IMU and 3.1s motion/stop responses."""
    requests = []
    async def handle(reader, writer):
        try:
            while True:
                header = await reader.readexactly(HEADER_SIZE)
                length, sequence, api = unpack_header(header)
                if length:
                    await reader.readexactly(length)
                requests.append(api)
                await asyncio.sleep(1.1 if api == 1014 else 3.1)
                writer.write(pack_message(sequence, response_type_for(api), {"yaw": 0.0}))
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        finally:
            writer.close()
            await writer.wait_closed()

    server = await asyncio.start_server(handle, "127.0.0.1", 0)
    port = server.sockets[0].getsockname()[1]
    conn = SeerPortConnection("127.0.0.1", port, command_timeout=3)
    client = SeerClient("127.0.0.1", ports=())
    client._ports = {ApiPort.STATE: conn, ApiPort.CONTROL: conn}
    await conn.connect()
    try:
        heading = await client.read_imu_heading_rad()
        await client.move_straight_imu_mm(.5, .02, reference_yaw_rad=heading)
        assert "confirmed" in await _safe_stop(client, timeout_s=10)
        assert requests == [1014, 1014, 2010, 2010, 2000]
        assert conn.health_snapshot()["error_count"] == 0
    finally:
        await conn.disconnect()
        server.close()
        await server.wait_closed()


@pytest.mark.asyncio
async def test_first_charge_adds_exactly_four_half_mm_pulses():
    robot = Robot()
    await run(robot)
    assert robot.steps == 7  # charge starts on pulse 3, then 4 seating pulses
    status = robot._dock_charge_status
    assert status["charging_contact_seen"]
    assert status["post_charge_push_commanded_mm"] == pytest.approx(2)
    assert status["post_charge_push_completed"]
    assert status["commanded_mm"] == pytest.approx(3.5)
    assert robot.output_on


@pytest.mark.asyncio
@pytest.mark.parametrize("distance_mm", [0.0, 0.1, 0.3, 1.2, 3.0, 5.0, 20.0])
async def test_configured_seating_distance_is_sent_after_first_charging(distance_mm):
    robot = Robot()
    await run(robot, post_charge_push_distance_mm=distance_mm)
    forward = [kw for cmd, kw in robot.events if cmd == "motion" and kw["vx"]]
    # Three contact-search pulses precede the first charging sample. Verify
    # actual API2010 duration/velocity for seating, including a fractional tail.
    seating = forward[3:]
    assert sum(kw["duration"] * kw["vx"] for kw in seating) == pytest.approx(distance_mm)
    assert all(0 < kw["duration"] <= 100 and kw['vx'] == .005 for kw in seating)
    status = robot._dock_charge_status
    assert status["post_charge_push_target_mm"] == distance_mm
    assert status["post_charge_push_commanded_mm"] == pytest.approx(distance_mm)
    assert status["post_charge_push_completed"]
    assert status["state"] == "success"
    assert robot.output_on


@pytest.mark.asyncio
async def test_zero_seating_stops_if_charge_arrives_during_do_feedback():
    robot = Robot()
    queries = 0
    original = robot.query

    async def contact_on_query():
        nonlocal queries
        queries += 1
        if queries == 2:
            robot._charging = True
            robot._charging_status_seq += 1
        return await original()

    robot.io.query.side_effect = contact_on_query
    await run(robot, post_charge_push_distance_mm=0)
    assert robot.steps == 0
    assert robot._dock_charge_status["post_charge_push_completed"]


@pytest.mark.asyncio
@pytest.mark.parametrize("value", [-0.1, 20.1, float("nan"), float("inf")])
async def test_invalid_seating_distance_is_rejected_before_io(value):
    robot = Robot()
    with pytest.raises(DockChargeError, match="post_charge_push_distance_mm"):
        await run(robot, post_charge_push_distance_mm=value)
    assert robot.outputs == []
    assert robot.events == []


@pytest.mark.asyncio
async def test_brief_and_repeated_charge_samples_latch_one_two_mm_target():
    robot = Robot()
    status_service = SeerStatusService(robot)
    original = robot.send_command
    async def flicker(command, **kwargs):
        result = await original(command, **kwargs)
        if command == "motion" and kwargs["vx"] and robot.steps >= 3:
            status_service._apply_battery({"charging": True})
            if robot.steps < 7:
                # Both arrive while awaiting a single pulse. The outer loop
                # sees false and must use evidence of the brief true sample.
                status_service._apply_battery({"charging": False})
        return result
    robot.send_command = flicker
    await run(robot)
    assert robot.steps == 7
    assert robot._dock_charge_status["post_charge_push_commanded_mm"] == 2


@pytest.mark.asyncio
async def test_old_charge_sample_does_not_start_seating_early():
    robot = Robot()
    robot._charging_status_seq = 100
    robot._charging_last_true_seq = 90
    await run(robot)
    assert robot.steps == 7


@pytest.mark.asyncio
async def test_charge_during_imu_read_does_not_count_a_skipped_pulse():
    robot = Robot()
    reads = [0]
    async def imu(*args, **kwargs):
        reads[0] += 1
        if reads[0] == 3:
            robot._charging = True
            robot._charging_status_seq += 1
        return {"yaw": 0}
    robot.imu.request.side_effect = imu
    await run(robot)
    assert robot.steps == 5
    assert robot._dock_charge_status["commanded_mm"] == pytest.approx(2.5)
    assert robot._dock_charge_status["post_charge_push_commanded_mm"] == 2


@pytest.mark.asyncio
@pytest.mark.parametrize("safety", ["_emergency", "_blocked"])
async def test_safety_stop_wins_over_post_charge_seating(safety):
    robot = Robot()
    original = robot.send_command
    async def unsafe(command, **kwargs):
        result = await original(command, **kwargs)
        if robot.steps == 3:
            setattr(robot, safety, True)
        return result
    robot.send_command = unsafe
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_SAFETY_STOP"):
        await run(robot)
    assert robot.steps == 3
    assert not robot.output_on


@pytest.mark.asyncio
async def test_do2_drop_during_seating_stops_before_next_pulse():
    robot = Robot()
    original = robot.send_command
    async def drop(command, **kwargs):
        result = await original(command, **kwargs)
        if robot.steps == 4:
            robot.output_on = False
        return result
    robot.send_command = drop
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_DO2_OFF"):
        await run(robot)
    assert robot.steps == 4


@pytest.mark.asyncio
async def test_seating_heading_deviation_stops_motion():
    robot = Robot()
    async def imu(*args, **kwargs):
        return {"yaw": .06 if robot.steps >= 4 else 0.0}
    robot.imu.request.side_effect = imu
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_IMU_DEVIATION"):
        await run(robot)
    assert robot.steps == 4
    assert not robot.output_on


@pytest.mark.asyncio
async def test_uncertain_seating_delivery_is_not_replayed():
    robot = Robot()
    original = robot.send_command
    async def lost_ack(command, **kwargs):
        result = await original(command, **kwargs)
        if command == "motion" and kwargs["vx"] and robot.steps == 4:
            raise TimeoutError("seating pulse ACK lost")
        return result
    robot.send_command = lost_ack
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_SEATING_TIMEOUT"):
        await run(robot)
    assert robot.steps == 4
    assert not robot._dock_charge_status["post_charge_push_completed"]


@pytest.mark.asyncio
async def test_seating_does_not_restart_the_charge_deadline(monkeypatch):
    robot = Robot()
    clock = [0.0]
    monkeypatch.setattr(docking, "time", SimpleNamespace(time=time.time, monotonic=lambda: clock[0]))
    original = robot.send_command
    async def late_contact(command, **kwargs):
        result = await original(command, **kwargs)
        if command == "motion" and kwargs["vx"]:
            if robot.steps == 3:
                clock[0] = 99.9
            if robot.steps == 4:
                clock[0] = 100.1
        return result
    robot.send_command = late_contact
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_TIMEOUT"):
        await run(robot)
    assert robot.steps == 4
    assert robot._dock_charge_status["post_charge_push_commanded_mm"] == .5


@pytest.mark.asyncio
async def test_lost_charge_after_seating_cannot_report_success_or_keep_pushing(monkeypatch):
    robot = Robot()
    clock = [0.0]
    monkeypatch.setattr(docking, "time", SimpleNamespace(time=time.time, monotonic=lambda: clock[0]))
    original = robot.send_command
    async def lost_charge(command, **kwargs):
        result = await original(command, **kwargs)
        if command == "motion" and kwargs["vx"] and robot.steps == 7:
            robot._charging = False
            robot._charging_status_seq += 1
            clock[0] = 100
        return result
    robot.send_command = lost_charge
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_TIMEOUT"):
        await run(robot)
    assert robot.steps == 7
    assert not robot._dock_charge_status["post_charge_push_completed"]
    assert not robot.output_on
