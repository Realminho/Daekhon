"""Camera motion starts only after the approach task is cleared and settled."""
import asyncio
from types import SimpleNamespace

import pytest

from seer_client.mode3_handoff import prepare_mode3_camera_handoff
from seer_client.status import SeerStatusService


def robot(speeds, *, reject=None):
    events = []
    c = SimpleNamespace(_vx=0., _vy=0., _w=0., _speed=0.,
                        position_from_native=float, angle_from_native=float,
                        position_to_native=float, angle_to_native=float)
    async def send(name, **kw):
        events.append(name)
        if reject == name:
            return {'ret_code': 1}
        if name == 'query_speed':
            vx = speeds.pop(0) if len(speeds) > 1 else speeds[0]
            return {'vx': vx, 'vy': 0., 'w': 0.}
        return {'ret_code': 0}
    c.send_command = send
    c.status_service = SeerStatusService(c)
    return c, events


@pytest.mark.asyncio
async def test_far_approach_cancels_old_task_before_two_fresh_stopped_samples():
    c, events = robot([.02, .01, 0., 0.])
    result = await prepare_mode3_camera_handoff(c, navigation_used=True, guard=lambda: None)
    assert events == ['stop', 'cancel_task'] + ['query_speed'] * 4
    assert result == {'navigation_cleared': True, 'standstill_verified': True}
    assert c._speed == c._vx == 0.


@pytest.mark.asyncio
async def test_direct_camera_still_verifies_standstill_without_canceling_a_task():
    c, events = robot([0., 0.])
    await prepare_mode3_camera_handoff(c, navigation_used=False, guard=lambda: None)
    assert events == ['stop', 'query_speed', 'query_speed']


@pytest.mark.asyncio
@pytest.mark.parametrize('reject', ['stop', 'cancel_task'])
async def test_rejected_handoff_never_reaches_camera_permission(reject):
    c, events = robot([0.], reject=reject)
    with pytest.raises(RuntimeError, match='HANDOFF_FAILED'):
        await prepare_mode3_camera_handoff(c, navigation_used=True, guard=lambda: None)
    assert 'query_speed' not in events


@pytest.mark.asyncio
async def test_unsettled_velocity_cannot_start_camera_motion():
    c, events = robot([.01])
    with pytest.raises(RuntimeError, match='AMR_STOP_UNVERIFIED'):
        await prepare_mode3_camera_handoff(c, navigation_used=True, guard=lambda: None, timeout_s=.15)
    assert events[:2] == ['stop', 'cancel_task']
    assert 'query_speed' in events


@pytest.mark.asyncio
async def test_stop_request_during_handoff_prevents_later_requests():
    c, events = robot([0.])
    def guard():
        if 'stop' in events:
            raise RuntimeError('explicit Stop')
    with pytest.raises(RuntimeError, match='explicit Stop'):
        await prepare_mode3_camera_handoff(c, navigation_used=True, guard=guard)
    assert events == ['stop']
