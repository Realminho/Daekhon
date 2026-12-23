"""Bounded output/IMU recovery while retaining one healthy motor stream."""
import asyncio
import time

import pytest

from test_continuous_contact_v15 import Chassis


@pytest.mark.asyncio
@pytest.mark.parametrize('read_error', [False, True])
async def test_established_do2_recovers_without_interrupting_fresh_motion(read_error):
    robot = Chassis(goal=-35.)
    recovery = {'start': None, 'end': None, 'imu_before': None, 'imu_after': None}
    original_check = robot.check_do2

    async def check():
        if robot.count >= 2 and recovery['start'] is None:
            recovery['start'] = time.monotonic()
            recovery['imu_before'] = robot.imu_count
        if recovery['start'] is not None and time.monotonic() - recovery['start'] < .55:
            if read_error:
                raise TimeoutError('temporary API1013 read delay')
            return False
        if recovery['start'] is not None and recovery['end'] is None:
            recovery['end'] = time.monotonic()
            recovery['imu_after'] = robot.imu_count
        return await original_check()

    robot.check_do2 = check
    result = await robot.run()
    assert result['dz_mm'] <= -35.
    assert recovery['end'] is not None
    assert recovery['imu_after'] > recovery['imu_before']
    assert any(e[0] == 'do2_on' for e in robot.events)
    assert any(e[0] == 'forward' and recovery['start'] < e[1] < recovery['end'] for e in robot.events)
    assert not any(e[0] == 'stop' and recovery['start'] <= e[1] < recovery['end'] for e in robot.events)
    assert robot.diagnostics['do2_recovery_count'] >= 1
    assert robot.diagnostics['do2_recovery_status'] == 'ON_CONFIRMED'


@pytest.mark.asyncio
async def test_first_on_must_be_read_back_before_any_positive_velocity():
    robot = Chassis()

    async def off():
        return False

    robot.check_do2 = off
    started = time.monotonic()
    with pytest.raises(RuntimeError, match='DO2_RECOVERY_FAILED'):
        await robot.run()
    assert robot.count == 0
    assert 2.8 < time.monotonic() - started < 3.8
    assert any(e[0] == 'do2_on' for e in robot.events)
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_explicit_stop_prevents_later_do2_reassertions_during_recovery():
    robot = Chassis(goal=-50.)
    original = robot.set_do
    stop_requested_at = []

    async def off_after_start():
        return robot.count < 2

    async def set_do(pin, on):
        result = await original(pin, on)
        robot._mode3_output_stop_requested = True
        stop_requested_at.append(time.monotonic())
        return result

    robot.check_do2 = off_after_start
    robot.io.set_do = set_do
    with pytest.raises(RuntimeError, match='SAFETY_STOP'):
        await robot.run()
    assert stop_requested_at
    assert not any(e[0] == 'do2_on' and e[1] > stop_requested_at[0] for e in robot.events)
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_delayed_imu_pauses_then_resumes_only_after_current_heading_returns():
    robot = Chassis(goal=-70.)
    recovery_until = [None]

    async def heading():
        if robot.count >= 2 and recovery_until[0] is None:
            recovery_until[0] = time.monotonic() + 1.9
        if recovery_until[0] is not None:
            await asyncio.sleep(max(0., recovery_until[0] - time.monotonic()))
        return 0.

    robot.read_imu_heading_rad = heading
    result = await robot.run()
    assert result['dz_mm'] <= -70.
    stops = [e[1] for e in robot.events if e[0] == 'stop']
    assert len(stops) >= 2
    assert stops[0] < recovery_until[0]
    resumed = [e[1] for e in robot.events if e[0] == 'forward' and e[1] > stops[0]]
    assert resumed and resumed[0] >= recovery_until[0]
    assert robot.diagnostics['imu_recovery_status'] == 'CURRENT'


@pytest.mark.asyncio
async def test_do2_read_latency_does_not_serialize_imu_refresh():
    robot = Chassis()
    imu_times = []

    async def heading():
        await asyncio.sleep(.40)
        imu_times.append(time.monotonic())
        return 0.

    async def check():
        await asyncio.sleep(.45)
        return True

    robot.read_imu_heading_rad = heading
    robot.check_do2 = check
    result = await robot.run()
    assert result['dz_mm'] <= -19.5
    assert all(b - a < .75 for a, b in zip(imu_times, imu_times[1:]))
    assert sum(e[0] == 'stop' for e in robot.events) == 1


@pytest.mark.asyncio
async def test_failed_independent_charger_keeper_stops_the_stream():
    robot = Chassis(goal=-50.)
    calls = []

    async def keeper():
        calls.append(time.monotonic())
        if len(calls) >= 2:
            return {'start_verified': False}
        return {'start_verified': True}

    with pytest.raises(RuntimeError, match='CHARGER_START_UNCONFIRMED'):
        await robot.run(check_charger=keeper)
    assert len(calls) == 2
    assert robot.events[-1][0] == 'stop'
    assert robot.diagnostics['contact_charger_keeper_status'] == 'FAILED'


@pytest.mark.asyncio
async def test_cancel_waits_for_pending_charger_callback_cleanup_before_returning():
    robot = Chassis(goal=-50.)
    entered, drained = asyncio.Event(), asyncio.Event()

    async def keeper():
        entered.set()
        try:
            await asyncio.Event().wait()
        except asyncio.CancelledError:
            await asyncio.sleep(.05)
            drained.set()
            raise

    task = asyncio.create_task(robot.run(check_charger=keeper))
    await entered.wait()
    await robot.forward.wait()
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert drained.is_set()
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_goal_does_not_finish_while_a_later_do2_off_is_still_recovering():
    robot = Chassis()
    last_stopped_frame = [0.]
    stopped_reads = [0]
    recovery = {'start': None, 'end': None}
    original_publish = robot.publish_frame

    def camera_frames():
        now = time.monotonic()
        if robot.stopped.is_set():
            if now - last_stopped_frame[0] < .30:
                return
            last_stopped_frame[0] = now
        original_publish()

    async def check():
        now = time.monotonic()
        if robot.stopped.is_set():
            stopped_reads[0] += 1
            if stopped_reads[0] >= 2 and recovery['start'] is None:
                recovery['start'] = now
            if recovery['start'] is not None and now - recovery['start'] < .35:
                return False
            if recovery['start'] is not None and recovery['end'] is None:
                recovery['end'] = now
        return True

    robot.publish_frame = camera_frames
    robot.check_do2 = check
    await robot.run()
    assert recovery['start'] is not None and recovery['end'] is not None
    assert robot.diagnostics['do2_recovery_count'] >= 1
    assert robot.diagnostics['do2_recovery_status'] == 'ON_CONFIRMED'
    assert robot.diagnostics['post_stop_do2_confirmed']


@pytest.mark.asyncio
async def test_goal_waits_stopped_for_in_progress_charger_start_readback():
    robot = Chassis()
    release = asyncio.Event()
    calls = []

    async def keeper():
        calls.append(time.monotonic())
        await release.wait()
        return {'start_verified': True}

    task = asyncio.create_task(robot.run(check_charger=keeper))
    await asyncio.wait_for(robot.stopped.wait(), 2.)
    count = robot.count
    await asyncio.sleep(.12)
    assert not task.done() and robot.count == count
    assert robot.diagnostics['contact_charger_keeper_status'] == 'CHECKING'
    release.set()
    result = await task
    assert result['dz_mm'] <= -19.5
    assert robot.count == count and len(calls) == 1
    assert robot.diagnostics['post_stop_charger_start_confirmed']


@pytest.mark.asyncio
async def test_goal_cannot_hide_pending_charger_start_verification_failure():
    robot = Chassis()
    calls = []

    async def keeper():
        calls.append(time.monotonic())
        await robot.stopped.wait()
        await asyncio.sleep(.12)
        raise RuntimeError('START readback failed within original three-second window')

    with pytest.raises(RuntimeError, match='CHARGER_START_UNCONFIRMED'):
        await robot.run(check_charger=keeper)
    assert len(calls) == 1
    assert robot.diagnostics['contact_charger_keeper_status'] == 'FAILED'
    assert robot.events[-1][0] == 'stop'
