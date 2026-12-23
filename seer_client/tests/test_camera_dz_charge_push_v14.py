"""Fresh optical ΔZ controls post-charging travel even if SEER XY stays fixed."""
import asyncio
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
import seer_client.camera_charge_push as pushing
import seer_client.marker_charge_observer as camera
from seer_client.dock_charge import DockChargeError, run_dock_charge
from test_mode3_manual_charge_v10 import context


TARGET = {'z_m': .12, 'x_m': 0., 'y_m': 0., 'yaw_deg': 0., 'tag_id': 4}
DETECTION = SimpleNamespace(tag_id=4, angle_reliable=True, reprojection_error_px=2.33,
    corners_px=[[100., 100.], [200., 100.], [200., 200.], [100., 200.]])


def publish(c, state, action='test-dz'):
    return camera.publish_mode3_dz_frame(c, action_id=action,
        producer_id=c._mode3_dz_producer_id, target=TARGET,
        measurement={'x_m': 0., 'y_m': 0., 'z_m': TARGET['z_m'] + state.dz / 1000.,
                     'yaw_deg': 0., 'angle_reliable': True} if state.valid else None,
        detection=DETECTION, frame_shape=(480, 640))


def unit(monkeypatch, *, initial=-16., goal=-19.5, frozen=False):
    c = SimpleNamespace(_emergency=False, _blocked=False,
        _dock_charge_in_progress=True, _dock_charge_camera_aligned=True)
    s = SimpleNamespace(dz=initial, valid=True, positive=[], reads=0, clock=0.)
    camera.begin_mode3_dz_producer(c, action_id='test-dz', producer_id='p1',
        target=TARGET, marker_target_mode='marker_charge_creep')
    original_read = camera.read_mode3_dz_sample
    async def move(mm, speed, *, reference_yaw_rad, allow_charging, before_motion):
        assert allow_charging and reference_yaw_rad == .4
        if not before_motion():
            return {'distance_mm': 0.}
        s.positive.append((mm, speed))
        if not frozen: s.dz -= mm
        return {'distance_mm': mm}
    def read(*args, **kwargs):
        s.reads += 1
        publish(c, s)
        return original_read(*args, **kwargs)
    c.move_straight_imu_mm = move
    monkeypatch.setattr(camera, 'read_mode3_dz_sample', read)
    diagnostics = {'post_charge_push_commanded_mm': 0.}
    reports = []
    async def run(**overrides):
        params = dict(action_id='test-dz', target_dz_mm=goal, speed_mps=.02,
            reference_yaw_rad=.4, remaining=lambda: 100., check_do2=AsyncMock(return_value=True),
            diagnostics=diagnostics, publish=lambda *x: reports.append(x),
            timeout_error=lambda: RuntimeError('CONTACT_PUSH_TIMEOUT: test'))
        params.update(overrides)
        return await pushing.push_to_camera_dz(c, **params)
    return c, s, diagnostics, reports, run


@pytest.mark.asyncio
@pytest.mark.parametrize('initial,goal,speed', [(-16., -19.5, .02), (-15., -22., .006), (-20., -19.5, .02), (-19.5, -19.5, .001), (-1., 0., .02)])
async def test_camera_endpoint_is_absolute_signed_and_speed_configurable(monkeypatch, initial, goal, speed):
    c, s, d, reports, run = unit(monkeypatch, initial=initial, goal=goal)
    result = await run(speed_mps=speed)
    assert result['dz_mm'] <= goal
    assert d['post_charge_completion_basis'] == 'CAMERA_DZ'
    assert d['post_charge_dz_confirmation_count'] >= 2
    assert all(v == speed and 0 < mm <= speed * 100. for mm, v in s.positive)
    assert bool(s.positive) == (initial > goal)
    assert s.reads >= 3  # Two separate confirmations plus final post-DO2 read.


@pytest.mark.asyncio
async def test_fixed_seer_xy_or_old25mm_command_limit_cannot_end_camera_phase(monkeypatch):
    c, s, d, reports, run = unit(monkeypatch, initial=0., goal=-100., frozen=True)
    with pytest.raises(RuntimeError, match='CONTACT_PUSH_TIMEOUT'):
        await run(remaining=lambda: 16. - len(s.positive))
    assert d['post_charge_push_commanded_mm'] == 32.
    assert not any('SEATING_UNCONFIRMED' in str(r) for r in reports)


@pytest.mark.asyncio
async def test_repeated_same_frame_cannot_count_as_two_confirmations(monkeypatch):
    c, s, d, reports, run = unit(monkeypatch, initial=-20.)
    original = camera.read_mode3_dz_sample
    def duplicate(*args, **kwargs):
        s.clock += .6
        if s.reads == 0: return original(*args, **kwargs)
        return dict(c._mode3_dz_sample, age_s=0.)
    monkeypatch.setattr(camera, 'read_mode3_dz_sample', duplicate)
    monkeypatch.setattr(pushing, 'time', SimpleNamespace(monotonic=lambda: s.clock))
    with pytest.raises(RuntimeError, match='CONTACT_PUSH_CAMERA_DZ_FEEDBACK_UNAVAILABLE'):
        await run()
    assert not s.positive and d['post_charge_dz_confirmation_count'] == 1


@pytest.mark.asyncio
async def test_invalid_current_camera_frame_waits_stopped_then_fails_closed(monkeypatch):
    c, s, d, reports, run = unit(monkeypatch)
    s.valid = False
    original = camera.read_mode3_dz_sample
    def no_marker(*args, **kwargs):
        s.clock += .6
        return original(*args, **kwargs)
    monkeypatch.setattr(camera, 'read_mode3_dz_sample', no_marker)
    monkeypatch.setattr(pushing, 'time', SimpleNamespace(monotonic=lambda: s.clock))
    with pytest.raises(RuntimeError, match='CONTACT_PUSH_CAMERA_DZ_FEEDBACK_UNAVAILABLE'):
        await run()
    assert not s.positive


@pytest.mark.asyncio
async def test_goal_reached_during_imu_read_skips_positive_command(monkeypatch):
    c, s, d, reports, run = unit(monkeypatch)
    original = c.move_straight_imu_mm
    async def imu_then_goal(*args, **kwargs):
        s.dz = -19.6
        return await original(*args, **kwargs)
    c.move_straight_imu_mm = imu_then_goal
    await run()
    assert not s.positive


@pytest.mark.asyncio
@pytest.mark.parametrize('interlock', ['_emergency', '_blocked', 'do2'])
async def test_safety_and_do2_are_still_required(monkeypatch, interlock):
    c, s, d, reports, run = unit(monkeypatch)
    if interlock != 'do2': setattr(c, interlock, True)
    with pytest.raises(RuntimeError, match='SAFETY_STOP' if interlock != 'do2' else 'DO2_OFF'):
        await run(check_do2=AsyncMock(return_value=interlock != 'do2'))
    assert not s.positive


@pytest.mark.asyncio
async def test_unknown_motor_delivery_is_never_replayed(monkeypatch):
    c, s, d, reports, run = unit(monkeypatch)
    c.move_straight_imu_mm = AsyncMock(side_effect=TimeoutError('ACK lost'))
    with pytest.raises(RuntimeError, match='CAMERA_DZ_MOTION_UNCONFIRMED'):
        await run()
    assert c.move_straight_imu_mm.await_count == 1


def install_native_contact_stream(c, optical, *, speed=.02, charging_after=3,
                                  cancel_ready=None, goal_stopped=None, goal=-19.5,
                                  charging_by_count=None, after_positive=None):
    """Fake controller accepts a continuous stream; optical frames measure travel.

    API2010 renewal is deliberately separate from camera publishing. No move
    primitive or localization measurement may substitute for native driving.
    """
    commands = []
    async def native(*, vx_mps, vy_mps=0., w_rad_s=0., duration_ms=None, **kwargs):
        assert vy_mps == 0. and abs(w_rad_s) < .1
        previous_dz = optical.dz
        commands.append({'kind': 'native', 'vx': vx_mps, 'charging': c._charging,
                         'before_dz': previous_dz, 'duration_ms': duration_ms})
        c._vx, c._vy, c._w = vx_mps, vy_mps, w_rad_s
        if vx_mps > 0.:
            assert vx_mps == speed
            assert previous_dz > goal, 'positive motion after the optical endpoint'
            assert duration_ms is not None and duration_ms > 0
            optical.positive_count += 1
            optical.dz -= vx_mps * 20.  # 20 ms of native motion in millimetres.
            charge_update = (charging_by_count.get(optical.positive_count)
                             if charging_by_count is not None else
                             True if charging_after is not None and optical.positive_count >= charging_after else None)
            if charge_update is not None:
                c._charging = charge_update
                c._charging_status_seq += 1
                if charge_update:
                    c._charging_last_true_seq = c._charging_status_seq
            if cancel_ready is not None and optical.positive_count == 3:
                cancel_ready.set()
            if after_positive is not None:
                after_positive(optical.positive_count)
        elif goal_stopped is not None and optical.dz <= goal:
            goal_stopped.set()
        return {'ret_code': 0}
    async def wire(name, *args, **kwargs):
        commands.append({'kind': name, 'charging': c._charging, 'before_dz': optical.dz})
        if name == 'stop':
            c._vx = c._vy = c._w = 0.
            if goal_stopped is not None and optical.dz <= goal:
                goal_stopped.set()
        return {'ret_code': 0}
    c.control = SimpleNamespace(drive_native=AsyncMock(side_effect=native))
    c.send_command = AsyncMock(side_effect=wire)
    c.move_straight_imu_mm = AsyncMock(side_effect=AssertionError('finite ΔZ must not use stop/start pulses'))
    return commands


def assert_uninterrupted_native_stream(commands, *, speed, both_charging_states=True):
    indices = [i for i, entry in enumerate(commands)
               if entry['kind'] == 'native' and entry['vx'] > 0.]
    assert len(indices) >= 2
    active = commands[indices[0]:indices[-1] + 1]
    assert not any(e['kind'] == 'stop' or (e['kind'] == 'native' and e['vx'] == 0.) for e in active)
    positive = [commands[i] for i in indices]
    assert all(entry['vx'] == speed for entry in positive)
    if both_charging_states:
        assert any(not entry['charging'] for entry in positive)
        assert any(entry['charging'] for entry in positive)
    assert any(e['kind'] == 'stop' or (e['kind'] == 'native' and e['vx'] == 0.)
               for e in commands[indices[-1] + 1:])


def refresh_fake_charging_status(c):
    """Independent 50 Hz battery/status responses keep running after STOP."""
    now = time.monotonic()
    if now - getattr(c, '_fake_charging_sample_at', 0.) >= .02:
        c._fake_charging_sample_at = now
        c._charging_status_seq += 1
        if c._charging:
            c._charging_last_true_seq = c._charging_status_seq


@pytest.mark.asyncio
@pytest.mark.parametrize('outcome', ['success', 'flapping', 'cancel', 'invalid', 'charge_after_goal', 'no_charge', 'frozen_seq_current_true', 'latched_true_current_false', 'decelerating_stop', 'moving_stop', 'do2_transient', 'charger_restart'])
async def test_full_dock_continuously_reaches_dz_with_xy_frozen_and_maintains_charging(monkeypatch, outcome):
    c, manager, charger = context(monkeypatch, manual=True)
    s = SimpleNamespace(dz=-16., valid=outcome != 'invalid', positive_count=0, observer_closed=False)
    started = asyncio.Event()
    goal_stopped = asyncio.Event()
    c._x = c._y = 0.  # The old SEER XY completion condition would never pass.
    c.get_localization_info = AsyncMock(side_effect=AssertionError('finite ΔZ must not use SEER XY seating'))
    configured_speed = .012
    def transient_at_four(count):
        if count != 4:
            return
        if outcome == 'do2_transient':
            assert c._charging
            channel = next(item for item in c.io.cache.latest['DO'] if item['id'] == 2)
            channel['status'] = False
        elif outcome == 'charger_restart':
            assert c._charging
            charger.current = 0
    commands = install_native_contact_stream(c, s, speed=configured_speed,
        charging_after=None if outcome in {'charge_after_goal', 'no_charge'} else 3,
        cancel_ready=started if outcome == 'cancel' else None, goal_stopped=goal_stopped,
        charging_by_count=({3: True, 6: False, 9: True} if outcome == 'flapping' else
                           {3: True, 9: False} if outcome == 'latched_true_current_false' else None),
        after_positive=transient_at_four)
    original_do = c.io.set_do
    async def verify_cleanup_owner_release(pin, on):
        if int(pin) == 2 and not on:
            from seer_client.mode3_output_guard import should_block_do2_off
            assert not should_block_do2_off(c), 'cleanup must release its DO2 owner before sending OFF'
            if (2, True) in c.io.calls:
                assert c._mode3_camera_motion_owned is True, 'other navigation stays blocked during cleanup'
                assert c._dock_charge_in_progress is True
        return await original_do(pin, on)
    c.io.set_do = verify_cleanup_owner_release
    speed_samples, confirmations = {'before': [], 'after': []}, []
    if outcome in {'decelerating_stop', 'moving_stop'}:
        # Use the real API1005 parser/cache path, rather than a stand-in helper
        # that merely toggles a boolean. Preparation has normal stopped samples;
        # only the goal STOP is followed by physical deceleration feedback.
        from seer_client.status import SeerStatusService
        c.position_from_native = c.angle_from_native = float
        c.status_service = SeerStatusService(c)
        original_wire = c.send_command.side_effect
        async def speed_wire(name, *args, **kwargs):
            if name == 'query_speed':
                phase = 'after' if goal_stopped.is_set() else 'before'
                moving = phase == 'after' and (outcome == 'moving_stop' or len(speed_samples['after']) < 2)
                vx = .01 if moving else 0.
                speed_samples[phase].append(vx)
                return {'ret_code': 0, 'vx': vx, 'vy': 0., 'w': 0.}
            return await original_wire(name, *args, **kwargs)
        c.send_command.side_effect = speed_wire
        original_confirm = manager.confirm_camera_charge
        def confirm_only_after_stopped():
            assert outcome != 'moving_stop', 'moving AMR must never arm the charge keeper'
            assert speed_samples['after'] == [.01, .01, 0., 0.]
            assert c._vx == c._vy == c._w == c._speed == 0.
            confirmations.append(len(speed_samples['after']))
            original_confirm()
        manager.confirm_camera_charge = confirm_only_after_stopped
    async def observe(vehicle, **kwargs):
        action = kwargs['action_id']
        camera.begin_mode3_dz_producer(c, action_id=action, producer_id='integration',
            target=TARGET, marker_target_mode='marker_charge_creep')
        try:
            while True:
                publish(c, s, action=action)
                if outcome not in {'frozen_seq_current_true', 'latched_true_current_false'} or not goal_stopped.is_set():
                    refresh_fake_charging_status(c)
                await asyncio.sleep(.001)
        finally:
            if outcome in {'cancel', 'invalid', 'no_charge', 'moving_stop'}:
                assert c._mode3_camera_motion_owned is True
                assert c._dock_charge_in_progress is True
            s.observer_closed = True
    actual_start = camera.start_mode3_dz_observer
    def start(vehicle, action_id, **kwargs):
        return actual_start(vehicle, action_id, runner=observe)
    monkeypatch.setattr(camera, 'start_mode3_dz_observer', start)
    async def aligned(*args, **kwargs): return SimpleNamespace(success=True)
    task = None
    try:
        action = run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
            dock_runner=aligned, action_id='integration-action',
            post_charge_push_distance_mm=5., post_charge_target_dz_mm=-19.5,
            post_charge_push_speed_mps=configured_speed,
            charging_timeout_s=2.5 if outcome in {'no_charge', 'moving_stop'} else 4.)
        if outcome == 'cancel':
            task = asyncio.create_task(action)
            await asyncio.wait_for(started.wait(), 1.)
            task.cancel()
            with pytest.raises(asyncio.CancelledError): await task
        elif outcome == 'invalid':
            with pytest.raises(DockChargeError, match='CONTACT_PUSH_.*(?:TIMEOUT|FEEDBACK_UNAVAILABLE)'):
                await action
        elif outcome == 'no_charge':
            # This 2.5s overall deadline is shorter than START's 3s window.
            # Either concurrent monitor may notice the same expiry first.
            # An earlier START failure is still a failure of this test; all
            # endpoint, uninterrupted motion, stopped output and cleanup checks
            # below remain mandatory.
            with pytest.raises(DockChargeError, match='(?:CHARGING_TIMEOUT|MODE3_CHARGER_START_TIMEOUT)') as expired:
                await action
            if str(expired.value).startswith('MODE3_CHARGER_START_TIMEOUT'):
                assert c._dock_charge_status['contact_elapsed_s'] >= 2.4
        elif outcome == 'moving_stop':
            with pytest.raises(DockChargeError, match='CONTACT_PUSH_(?:STOP_UNVERIFIED|TIMEOUT)'):
                await action
        elif outcome == 'charge_after_goal':
            task = asyncio.create_task(action)
            await asyncio.wait_for(goal_stopped.wait(), 3.)
            assert not c._charging and s.dz <= -19.5
            # Goal completion with charging=false must wait stopped; charging
            # feedback later completes the same charging procedure.
            count = s.positive_count
            await asyncio.sleep(.04)
            assert not task.done() and s.positive_count == count
            c._charging = True
            c._charging_status_seq += 1
            c._charging_last_true_seq = c._charging_status_seq
            await task
        elif outcome == 'frozen_seq_current_true':
            task = asyncio.create_task(action)
            await asyncio.wait_for(goal_stopped.wait(), 3.)
            assert c._charging and s.dz <= -19.5
            count, frozen_seq = s.positive_count, c._charging_status_seq
            # v16 accepts currently charging after the optical endpoint and
            # physical stop. An already true signal needs no new seq/edge.
            await asyncio.wait_for(task, .75)
            assert c._charging_status_seq == frozen_seq
            assert s.positive_count == count
        elif outcome == 'latched_true_current_false':
            task = asyncio.create_task(action)
            await asyncio.wait_for(goal_stopped.wait(), 3.)
            assert not c._charging and s.dz <= -19.5
            assert c._dock_charge_status['charging_contact_seen']
            count, frozen_seq = s.positive_count, c._charging_status_seq
            past_true_seq = c._charging_last_true_seq
            await asyncio.sleep(.18)
            assert not task.done() and s.positive_count == count
            assert not manager._dock_charge_verified
            # Only the current value changes. Neither the response sequence nor
            # the historical true latch advances; the current True is enough.
            c._charging = True
            await asyncio.wait_for(task, .75)
            assert c._charging_status_seq == frozen_seq
            assert c._charging_last_true_seq == past_true_seq
            assert s.positive_count == count
        else:
            await action
        assert c._mode3_camera_motion_owned is False
        assert c._dock_charge_in_progress is False
        if outcome in {'cancel', 'invalid', 'no_charge', 'moving_stop'}:
            assert s.observer_closed
            if outcome in {'no_charge', 'moving_stop'}:
                assert s.dz <= -19.5 and s.positive_count > 3
                assert_uninterrupted_native_stream(commands, speed=configured_speed,
                    both_charging_states=outcome == 'moving_stop')
            else:
                assert s.positive_count == (3 if outcome == 'cancel' else 0)
            assert c.io.calls[-1] == (2, False)
            assert charger.calls[-1] == 'stop_charge'
            assert c._dock_charge_status['post_charge_push_completed'] == (outcome in {'no_charge', 'moving_stop'})
            if outcome == 'moving_stop':
                assert len(speed_samples['before']) >= 2 and not any(speed_samples['before'])
                assert len(speed_samples['after']) >= 2 and all(v == .01 for v in speed_samples['after'])
                assert not confirmations and not manager._dock_charge_verified
                assert c._dock_charge_status['operation'] == 'FINAL_STOP_VERIFY/API1005'
            return
        assert s.positive_count and s.dz <= -19.5
        assert_uninterrupted_native_stream(commands, speed=configured_speed,
            both_charging_states=outcome != 'charge_after_goal')
        if outcome == 'charge_after_goal':
            assert not any(entry.get('charging') for entry in commands if entry['kind'] == 'native' and entry['vx'] > 0.)
        elif outcome == 'flapping':
            states = [entry['charging'] for entry in commands if entry['kind'] == 'native' and entry['vx'] > 0.]
            first_true = states.index(True)
            assert False in states[first_true + 1:] and states[-1] is True
        assert c._dock_charge_status['post_charge_push_completed']
        assert c._dock_charge_status['post_charge_completion_basis'] == 'CAMERA_DZ'
        assert c._dock_charge_status['charging_confirmation_policy'] == 'CURRENT_CHARGING'
        assert c._dock_charge_status['charging_contact_seen']
        assert c._dock_charge_status['state'] == 'success'
        assert c.io.cache.latest['DO'][0]['status'] is True
        assert charger.calls == (['start_charge', 'start_charge'] if outcome == 'charger_restart' else ['start_charge'])
        assert charger.current == 2 and charger.manual
        if outcome == 'do2_transient':
            assert c.io.calls.count((2, True)) >= 2
        if outcome == 'charger_restart':
            assert c._dock_charge_status['charger_start_attempts'] == 2
        c.get_localization_info.assert_not_awaited()
        c.move_straight_imu_mm.assert_not_awaited()
        if outcome == 'decelerating_stop':
            assert len(speed_samples['before']) >= 2 and not any(speed_samples['before'])
            assert confirmations == [4]
            assert c._dock_charge_status['contact_final_stop_verified']
    finally:
        if task is not None and not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await camera.stop_mode3_dz_observer(c)


@pytest.mark.asyncio
@pytest.mark.parametrize('bad', [-100.1, .1, float('nan'), float('inf')])
async def test_invalid_endpoint_is_rejected_before_io(monkeypatch, bad):
    c, s, charger = context(monkeypatch)
    with pytest.raises(DockChargeError, match='post_charge_target_dz_mm'):
        await run_dock_charge(c, dock_mode='marker_charge_creep', post_charge_target_dz_mm=bad)
    assert c.io.calls == [] and charger.calls == []
