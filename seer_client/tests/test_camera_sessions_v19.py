"""Camera handoff ownership tests; no device, lease file or socket is opened."""
import asyncio
from types import SimpleNamespace
from uuid import uuid4

import pytest

from seer_client.camera_sessions import (
    CameraSessionBusy, _SESSIONS, begin_camera_session, camera_session_key, end_camera_session,
)


@pytest.fixture
def camera_cfg():
    return {'type': 'realsense', 'serial': 'offline-' + uuid4().hex}


async def preview_owner(vehicle, cfg, entered, closing, release, *, live=False, end=True):
    token = await begin_camera_session(vehicle, cfg, live=live, action_id='old')
    entered.set()
    try:
        await asyncio.Event().wait()
    finally:
        closing.set()
        await release.wait()
        if end:
            end_camera_session(token)


async def drain(task, release):
    release.set()
    if not task.done() and not task.cancelling():
        task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass


@pytest.mark.asyncio
async def test_live_waits_for_actual_preview_cleanup_and_reserves_camera(camera_cfg):
    vehicle = SimpleNamespace(robot_ip='192.0.2.40')
    entered, closing, release = asyncio.Event(), asyncio.Event(), asyncio.Event()
    old = asyncio.create_task(preview_owner(vehicle, camera_cfg, entered, closing, release))
    await entered.wait()
    handoff = asyncio.create_task(begin_camera_session(vehicle, camera_cfg, live=True, action_id='live'))
    token = None
    try:
        await closing.wait()
        assert not handoff.done() and old.cancelling() == 1
        for live in (False, True):
            with pytest.raises(CameraSessionBusy, match='handoff cleanup pending'):
                await begin_camera_session(vehicle, camera_cfg, live=live, action_id='intruder')
        release.set()
        token = await handoff
        assert old.cancelled() and token.live and token.action_id == 'live'
        with pytest.raises(CameraSessionBusy, match='mode=LIVE'):
            await begin_camera_session(vehicle, camera_cfg, live=True, action_id='second-live')
    finally:
        await drain(old, release)
        end_camera_session(token)
    assert camera_session_key(camera_cfg) not in _SESSIONS


@pytest.mark.asyncio
@pytest.mark.parametrize('different_amr,old_live', [(True, False), (False, True)])
async def test_live_never_cancels_another_amr_or_any_live_owner(camera_cfg, different_amr, old_live):
    vehicle = SimpleNamespace(robot_ip='192.0.2.40')
    requester = SimpleNamespace(robot_ip='192.0.2.41') if different_amr else vehicle
    entered, closing, release = asyncio.Event(), asyncio.Event(), asyncio.Event()
    old = asyncio.create_task(preview_owner(vehicle, camera_cfg, entered, closing, release, live=old_live))
    await entered.wait()
    try:
        with pytest.raises(CameraSessionBusy):
            await begin_camera_session(requester, camera_cfg, live=True, action_id='new')
        assert not old.cancelling() and not closing.is_set()
    finally:
        await drain(old, release)


@pytest.mark.asyncio
@pytest.mark.parametrize('timeout', [False, True])
async def test_cancelled_or_timed_out_waiter_does_not_recancel_or_release_old_owner(camera_cfg, timeout):
    vehicle = SimpleNamespace(robot_ip='192.0.2.40')
    entered, closing, release = asyncio.Event(), asyncio.Event(), asyncio.Event()
    old = asyncio.create_task(preview_owner(vehicle, camera_cfg, entered, closing, release))
    await entered.wait()
    wait = asyncio.create_task(begin_camera_session(vehicle, camera_cfg, live=True,
                                                     action_id='wait', timeout_s=.05 if timeout else 2.))
    try:
        await closing.wait()
        if timeout:
            with pytest.raises(CameraSessionBusy, match='did not finish'):
                await wait
        else:
            wait.cancel()
            with pytest.raises(asyncio.CancelledError):
                await wait
        slot = _SESSIONS[camera_session_key(camera_cfg)]
        assert slot.owner.task is old and slot.pending is None
        assert old.cancelling() == 1 and not old.done()
        # A later LIVE may wait, but it must not cancel cleanup a second time.
        with pytest.raises(CameraSessionBusy, match='did not finish'):
            await begin_camera_session(vehicle, camera_cfg, live=True, action_id='retry', timeout_s=.02)
        assert old.cancelling() == 1 and not old.done()
    finally:
        await drain(old, release)


@pytest.mark.asyncio
async def test_terminal_task_without_explicit_end_stays_quarantined(camera_cfg):
    vehicle = SimpleNamespace(robot_ip='192.0.2.40')
    entered, closing, release = asyncio.Event(), asyncio.Event(), asyncio.Event()
    old = asyncio.create_task(preview_owner(vehicle, camera_cfg, entered, closing, release, end=False))
    await entered.wait()
    release.set()
    try:
        with pytest.raises(CameraSessionBusy, match='without confirmed camera cleanup'):
            await begin_camera_session(vehicle, camera_cfg, live=True, action_id='live')
        assert old.done()
        slot = _SESSIONS[camera_session_key(camera_cfg)]
        assert slot.owner.task is old and slot.pending is None
    finally:
        await drain(old, release)
        end_camera_session(_SESSIONS[camera_session_key(camera_cfg)].owner)


@pytest.mark.asyncio
async def test_same_robot_ip_alias_can_handoff_but_stale_end_cannot_release_new_owner(camera_cfg):
    first = SimpleNamespace(robot_ip='192.0.2.40')
    second = SimpleNamespace(robot_ip='192.0.2.40')
    entered, closing, release = asyncio.Event(), asyncio.Event(), asyncio.Event()
    old = asyncio.create_task(preview_owner(first, camera_cfg, entered, closing, release))
    await entered.wait()
    previous = _SESSIONS[camera_session_key(camera_cfg)].owner
    release.set()
    token = await begin_camera_session(second, camera_cfg, live=True, action_id='live')
    try:
        end_camera_session(previous)
        assert _SESSIONS[token.camera_key].owner is token
    finally:
        await drain(old, release)
        end_camera_session(token)


@pytest.mark.asyncio
async def test_different_physical_cameras_do_not_cancel_each_other(camera_cfg):
    first = await begin_camera_session(SimpleNamespace(robot_ip='192.0.2.40'), camera_cfg,
                                       live=False, action_id='first')
    second = await begin_camera_session(SimpleNamespace(robot_ip='192.0.2.41'),
        dict(camera_cfg, serial=camera_cfg['serial'] + '-other'), live=True, action_id='second')
    try:
        assert first.camera_key != second.camera_key
    finally:
        end_camera_session(first)
        end_camera_session(second)


def test_camera_key_matches_existing_lease_normalization():
    assert camera_session_key({'type': 'realsense', 'serial': ''}) == 'default'
    assert camera_session_key({'type': 'realsense', 'serial': ' a/b:42 '}) == 'a_b_42'
