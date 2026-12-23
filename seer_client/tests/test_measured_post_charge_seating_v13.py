"""Physical-feedback seating regressions: ACK/request distance is never completion."""
import asyncio
import math
from types import SimpleNamespace

import pytest
from seer_client.dock_charge import DockChargeError, run_dock_charge
from mode3_test_helpers import legacy_distance_dock
run_dock_charge = legacy_distance_dock(run_dock_charge)
from test_mode3_manual_charge_v10 import context


def model(monkeypatch, *, dead_pulses=0, ratio=1., heading=0., lateral=0.):
    c, manager, charger = context(monkeypatch, manual=True)
    data = SimpleNamespace(pre=0, post=[], forward=0., lateral=0., reads=0,
                           post_actual=0., dead=dead_pulses)
    async def move(mm, speed, *, reference_yaw_rad, allow_charging=False):
        assert c.io.cache.latest['DO'][0]['status']
        if allow_charging:
            assert charger.manual and 'start_charge' in charger.calls
            data.post.append((mm, speed))
            if len(data.post) > data.dead:
                actual = mm * ratio
                data.forward += actual
                data.post_actual += actual
                data.lateral += lateral
        else:
            assert speed == .02
            data.pre += 1
            data.forward += mm
            if data.pre >= 3:
                c._charging = True
                c._charging_status_seq += 1
                c._charging_last_true_seq = c._charging_status_seq
        # ACK distance deliberately claims the whole request even on no movement.
        return {'distance_mm': mm}
    async def read():
        data.reads += 1
        return {'x': (data.forward * math.cos(heading) - data.lateral * math.sin(heading)) / 1000.,
                'y': (data.forward * math.sin(heading) + data.lateral * math.cos(heading)) / 1000.,
                'angle': heading, 'ret_code': 0}
    c.move_straight_imu_mm = move
    c.get_localization_info = read
    return c, manager, charger, data


async def run(c, *, target=2., speed=.02, timeout=1.):
    async def camera(*args, **kwargs):
        return SimpleNamespace(success=True)
    return await run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
        dock_runner=camera, post_charge_push_distance_mm=target,
        post_charge_push_speed_mps=speed, charging_timeout_s=timeout)


@pytest.mark.asyncio
async def test_ack_without_movement_does_not_finish_then_repeats_until_measured_target(monkeypatch):
    c, s, charger, d = model(monkeypatch, dead_pulses=2)
    await run(c)
    assert len(d.post) == 3  # Old implementation would count the first ACK as completed.
    assert d.post == [(2., .02)] * 3
    assert d.post_actual == pytest.approx(2.)
    status = c._dock_charge_status
    assert status['post_charge_push_commanded_mm'] == 6.
    assert status['post_charge_push_measured_mm'] == pytest.approx(2.)
    assert status['post_charge_push_completed'] and status['state'] == 'success'
    assert charger.calls == ['start_charge'] and charger.current == 2
    assert c.io.cache.latest['DO'][0]['status'] is True


@pytest.mark.asyncio
async def test_previous_release_cannot_claim_complete_from_ack_alone(monkeypatch):
    c, s, charger, d = model(monkeypatch, dead_pulses=2)
    async def camera(*args, **kwargs): return SimpleNamespace(success=True)
    # Use the existing v12 call signature so this same assertion reproduces
    # the old false success on an isolated copy of the delivered archive.
    await run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
        dock_runner=camera, post_charge_push_distance_mm=2., charging_timeout_s=1.)
    assert d.post_actual >= 2. - 1e-6, 'seating completed from ACK count without real distance'


@pytest.mark.asyncio
@pytest.mark.parametrize('target,speed', [(0., .02), (.25, .02), (2., .02), (3.2, .0075), (2., .001), (20., .02)])
async def test_configured_speed_and_fractional_distance_use_actual_feedback(monkeypatch, target, speed):
    c, s, charger, d = model(monkeypatch)
    await run(c, target=target, speed=speed)
    assert d.post_actual == pytest.approx(target)
    assert all(v == speed and 0 < mm <= speed * 100. + 1e-6 for mm, v in d.post)
    assert c._dock_charge_status['post_charge_push_measured_mm'] == pytest.approx(target)
    assert c._dock_charge_status['post_charge_push_speed_mps'] == speed
    assert c._dock_charge_status['post_charge_push_completed']


@pytest.mark.asyncio
async def test_partial_movement_keeps_driving_instead_of_counting_ack(monkeypatch):
    c, s, charger, d = model(monkeypatch, ratio=.5)
    await run(c)
    assert len(d.post) > 1
    assert d.post_actual >= 2. - 1e-6
    assert c._dock_charge_status['post_charge_push_commanded_mm'] > 2.


@pytest.mark.asyncio
async def test_forward_projection_uses_map_heading_not_imu_north_or_lateral_distance(monkeypatch):
    c, s, charger, d = model(monkeypatch, heading=math.pi / 2, lateral=.3)
    await run(c)
    assert c._dock_charge_status['post_charge_push_measured_mm'] == pytest.approx(2.)
    assert c._dock_charge_status['post_charge_push_lateral_mm'] == pytest.approx(.3)


@pytest.mark.asyncio
async def test_frozen_pose_is_bounded_and_cannot_report_completed(monkeypatch):
    c, s, charger, d = model(monkeypatch, dead_pulses=100)
    with pytest.raises(DockChargeError, match='CONTACT_PUSH_SEATING_UNCONFIRMED'):
        await run(c)
    assert len(d.post) == 5
    assert c._dock_charge_status['post_charge_push_measured_mm'] == 0.
    assert not c._dock_charge_status['post_charge_push_completed']
    assert c._dock_charge_status['state'] == 'failed'
    assert c.io.calls[-1] == (2, False)
    assert charger.calls == ['start_charge', 'stop_charge']


@pytest.mark.asyncio
async def test_lateral_motion_alone_is_not_forward_completion(monkeypatch):
    c, s, charger, d = model(monkeypatch, ratio=0., lateral=1.)
    with pytest.raises(DockChargeError, match='CONTACT_PUSH_SEATING_POSE_INVALID'):
        await run(c)
    assert not c._dock_charge_status['post_charge_push_completed']
    assert c.io.calls[-1] == (2, False)


@pytest.mark.asyncio
@pytest.mark.parametrize('bad', [{}, {'x': 0., 'y': 0.},
    {'x': 0., 'y': 0., 'angle': float('nan')}, {'x': 0., 'y': 0., 'angle': 0., 'ret_code': 1}])
async def test_invalid_live_pose_stops_before_seating_motion(monkeypatch, bad):
    c, s, charger, d = model(monkeypatch)
    async def read(): return bad
    c.get_localization_info = read
    with pytest.raises(DockChargeError, match='CONTACT_PUSH_SEATING_POSE_UNAVAILABLE'):
        await run(c)
    assert not d.post
    assert c.io.calls[-1] == (2, False)


@pytest.mark.asyncio
async def test_single_transient_pose_cannot_substitute_for_real_movement(monkeypatch):
    c, s, charger, d = model(monkeypatch, dead_pulses=1)
    original = c.get_localization_info
    async def read():
        response = await original()
        if d.reads == 2:
            response['x'] += .002  # Target reported once, then falls back to unchanged pose.
        return response
    c.get_localization_info = read
    await run(c)
    assert len(d.post) == 2 and d.post_actual == pytest.approx(2.)


@pytest.mark.asyncio
async def test_do2_loss_during_final_confirmation_prevents_success(monkeypatch):
    c, s, charger, d = model(monkeypatch)
    original = c.get_localization_info
    async def read():
        response = await original()
        if d.reads >= 3:
            c.io.cache.latest['DO'][0]['status'] = False
        return response
    c.get_localization_info = read
    with pytest.raises(DockChargeError, match='CONTACT_PUSH_DO2_OFF'):
        await run(c)
    assert len(d.post) == 1
    assert not c._dock_charge_status['post_charge_push_completed']


@pytest.mark.asyncio
async def test_cancel_during_seating_stops_and_releases_output(monkeypatch):
    c, s, charger, d = model(monkeypatch)
    original = c.move_straight_imu_mm
    started = asyncio.Event()
    async def move(*args, **kwargs):
        if kwargs.get('allow_charging'):
            started.set()
            await asyncio.Event().wait()
        return await original(*args, **kwargs)
    c.move_straight_imu_mm = move
    task = asyncio.create_task(run(c))
    await asyncio.wait_for(started.wait(), 1.)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert c.io.calls[-1] == (2, False)
    assert charger.calls[-1] == 'stop_charge'
    assert not c._dock_charge_status['post_charge_push_completed']
