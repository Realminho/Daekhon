"""No robot, charger or database: mode-3 DO2 owner and conflicting policies."""
import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.client import SeerClient
from seer_client.connection import SeerPortConnection
from seer_client.io import SeerIOService
from seer_client.navigation import SeerNavigationService
from seer_client.protocol import ApiPort
from seer_client.mode3_output_guard import (
    arm_mode3_output, release_mode3_output, mode3_output_owned,
    should_block_do2_off, mode3_output_diagnostic,
)
from test_cp_auto_charge_policy import setup


def active_client():
    # Exercise the real dispatch method without opening sockets or initializing
    # the application, recorder, config, status loop or hardware services.
    client = object.__new__(SeerClient)
    client.command_timeout = 1.0
    client._ports = {port: SimpleNamespace(request=AsyncMock(return_value={'ret_code': 0}))
                     for port in (ApiPort.STATE, ApiPort.CONTROL, ApiPort.TASK, ApiPort.OTHER)}
    client._dock_charge_in_progress = client._dock_charge_camera_aligned = True
    client._emergency = client._blocked = False
    client._pending_station = client._target_id = client._station = ''
    client.position_to_native = float
    client.angle_to_native = float
    return client


def test_lease_requires_pass_and_cannot_be_released_by_an_older_action():
    client = active_client()
    client._dock_charge_camera_aligned = False
    with pytest.raises(RuntimeError, match='NOT_READY'):
        arm_mode3_output(client, 'new')
    client._dock_charge_camera_aligned = True
    arm_mode3_output(client, 'new')
    assert mode3_output_owned(client) and should_block_do2_off(client)
    assert not release_mode3_output(client, 'old')
    assert mode3_output_owned(client)
    with pytest.raises(RuntimeError, match='ALREADY_OWNED'):
        arm_mode3_output(client, 'other')
    assert release_mode3_output(client, 'new')
    assert not mode3_output_owned(client)


@pytest.mark.asyncio
async def test_native_dispatch_suppresses_only_do2_off_and_records_no_fake_feedback():
    client = active_client()
    arm_mode3_output(client, 'dock')
    reply = await client.send_command('set_do', id=2, status=False)
    assert reply['ignored'] and reply['reason'] == 'MODE3_OUTPUT_OWNED'
    client._ports[ApiPort.OTHER].request.assert_not_awaited()
    assert mode3_output_diagnostic(client)['ignored_off_count'] == 1
    await client.send_command('set_do', id=2, status=True)
    await client.send_command('set_do', id=5, status=False)
    assert client._ports[ApiPort.OTHER].request.await_count == 2
    release_mode3_output(client, 'dock')
    reply = await client.send_command('set_do', id=2, status=False)
    assert reply.get('ignored') is None
    assert client._ports[ApiPort.OTHER].request.await_count == 3


@pytest.mark.asyncio
async def test_io_guard_preserves_current_output_cache(monkeypatch):
    monkeypatch.delenv('SEER_IO_CACHE_PATH', raising=False)
    client = active_client()
    io = SeerIOService(client)
    io.cache.update({'DO': [{'id': 2, 'status': True, 'valid': True}]})
    arm_mode3_output(client, 'dock')
    reply = await io.set_do(2, False)
    assert reply['ignored']
    assert io.cache.latest['DO'][0]['status'] is True
    client._ports[ApiPort.OTHER].request.assert_not_awaited()


@pytest.mark.asyncio
@pytest.mark.parametrize('safety', ['_emergency', '_blocked', '_mode3_output_stop_requested'])
async def test_safety_and_explicit_stop_flags_allow_real_do2_off(safety):
    client = active_client()
    arm_mode3_output(client, 'dock')
    setattr(client, safety, True)
    assert not should_block_do2_off(client)
    reply = await client.send_command('set_do', id=2, status=False)
    assert reply.get('ignored') is None
    client._ports[ApiPort.OTHER].request.assert_awaited_once()


@pytest.mark.asyncio
async def test_stop_and_task_cancel_remain_available_during_ownership():
    client = active_client()
    arm_mode3_output(client, 'dock')
    await client.send_command('stop')
    await SeerNavigationService(client).cancel()
    client._ports[ApiPort.CONTROL].request.assert_awaited_once()
    client._ports[ApiPort.TASK].request.assert_awaited_once()


@pytest.mark.asyncio
@pytest.mark.parametrize('phase', ['camera', 'contact'])
@pytest.mark.parametrize('kind', ['station', 'pose', 'route', 'free', 'translate', 'turn', 'resume'])
async def test_foreign_motion_cannot_compete_with_camera_or_contact_owner(phase, kind):
    client = active_client()
    client.auto_charge = SimpleNamespace(prepare_navigation_departure=AsyncMock())
    if phase == 'camera':
        client._mode3_camera_motion_owned = True
    else:
        arm_mode3_output(client, 'dock')
    nav = SeerNavigationService(client)
    with pytest.raises(RuntimeError, match='MODE3_OUTPUT_OWNED'):
        if kind == 'station': await nav.goto_station('LM8')
        elif kind == 'pose': await nav.goto_pose(2., 3., 0.)
        elif kind == 'route': await nav.goto_route(['LM1', 'LM8'])
        elif kind == 'free': await nav.free_nav(2., 3., 0.)
        elif kind == 'translate': await nav.translate(.1, .02)
        elif kind == 'turn': await nav.turn(.1, .02)
        else: await nav.resume()
    client.auto_charge.prepare_navigation_departure.assert_not_awaited()
    client._ports[ApiPort.TASK].request.assert_not_awaited()
    client._ports[ApiPort.CONTROL].request.assert_not_awaited()


@pytest.mark.asyncio
async def test_internal_approach_navigation_before_camera_ownership_is_allowed():
    client = active_client()
    client.auto_charge = SimpleNamespace(prepare_navigation_departure=AsyncMock())
    await SeerNavigationService(client).goto_station('LM1')
    client._ports[ApiPort.TASK].request.assert_awaited_once()


@pytest.mark.asyncio
async def test_high_soc_and_alarm_policies_are_deferred_until_owner_releases(monkeypatch):
    client, service, charger = setup(monkeypatch, manual=True, current=2.)
    client._dock_charge_in_progress = client._dock_charge_camera_aligned = True
    client._charging = True
    client._battery = 85
    service._charge_do_state = True
    arm_mode3_output(client, 'dock')
    await service.tick()
    await service._finish_high_soc_charge()  # Direct policy entry is guarded too.
    assert charger.calls == [] and client.io.calls == []
    assert service._charge_do_state is True
    assert service.last_charge_off == {}
    release_mode3_output(client, 'dock')
    client._dock_charge_in_progress = False
    await service.tick()
    assert (2, False) in client.io.calls
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert service.charger_departure_diagnostic['version'] == 'CP_DEPARTURE_V17'


@pytest.mark.asyncio
async def test_camera_motion_ownership_defers_background_policy_before_pass(monkeypatch):
    client, service, charger = setup(monkeypatch, manual=True, current=2.)
    client._dock_charge_in_progress = client._mode3_camera_motion_owned = True
    client._dock_charge_camera_aligned = False
    client._battery = 85
    service._charge_do_state = False
    await service.tick()
    await service._finish_high_soc_charge()
    assert not mode3_output_owned(client)  # Initial/alignment OFF remains legal.
    assert not should_block_do2_off(client)
    assert not client.io.calls and not charger.calls


@pytest.mark.asyncio
async def test_manager_suppression_does_not_change_cached_on_state(monkeypatch):
    client, service, _ = setup(monkeypatch)
    client._dock_charge_in_progress = client._dock_charge_camera_aligned = True
    service._charge_do_state = True
    arm_mode3_output(client, 'dock')
    reply = await service._set_do(2, False)
    assert reply['ignored'] and service._charge_do_state is True
    assert client.io.calls == []


@pytest.mark.asyncio
async def test_late_suppression_from_io_does_not_overwrite_manager_cache(monkeypatch):
    client, service, _ = setup(monkeypatch)
    service._charge_do_state = True
    client.io.set_do = AsyncMock(return_value={'ret_code': 0, 'ignored': True})
    response = await service._set_do(2, False)
    assert response['ignored'] and service._charge_do_state is True


@pytest.mark.asyncio
async def test_sql_departure_and_auto_mode_preparation_cannot_change_owned_charger(monkeypatch):
    client, service, charger = setup(monkeypatch, manual=True, current=2.)
    client._dock_charge_in_progress = client._dock_charge_camera_aligned = True
    arm_mode3_output(client, 'dock')
    for prepare in (service.prepare_external_departure,
                    service._prepare_departure_charger_automatic,
                    service._request_automatic_charger_mode):
        with pytest.raises(RuntimeError, match='MODE3_OUTPUT_OWNED'):
            await prepare()
    assert not service.external_departure_override
    assert not client.io.calls and not charger.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('waiting_at', ['lock', 'spacing', 'reconnect'])
async def test_off_queued_before_arm_is_blocked_at_actual_wire_delivery(waiting_at):
    client = active_client()
    conn = SeerPortConnection('192.0.2.5', ApiPort.OTHER)
    conn.is_connected = lambda: True
    conn._request_once = AsyncMock(return_value={'ret_code': 0})
    client._ports[ApiPort.OTHER] = conn
    waiting, proceed = asyncio.Event(), asyncio.Event()

    async def pending_stage():
        waiting.set()
        await proceed.wait()

    if waiting_at == 'lock':
        await conn._request_lock.acquire()
    elif waiting_at == 'spacing':
        conn._respect_request_interval = pending_stage
    else:
        connected = False
        conn.is_connected = lambda: connected
        async def recover():
            nonlocal connected
            await pending_stage()
            connected = True
        conn._recover_connection = recover

    task = asyncio.create_task(client.send_command('set_do', id=2, status=False))
    if waiting_at == 'lock':
        await asyncio.sleep(0)  # The request has passed dispatch and queued.
    else:
        await asyncio.wait_for(waiting.wait(), timeout=.5)
    arm_mode3_output(client, 'dock')
    if waiting_at == 'lock':
        conn._request_lock.release()
    else:
        proceed.set()
    reply = await asyncio.wait_for(task, timeout=.5)
    assert reply['ignored']
    assert mode3_output_diagnostic(client)['ignored_off_count'] == 1
    assert mode3_output_diagnostic(client)['last_ignored_off']['source'] == 'client.set_do/wire-preflight'
    conn._request_once.assert_not_awaited()
    assert conn._req_id == 0


@pytest.mark.asyncio
async def test_connection_preflight_runs_once_and_none_keeps_normal_delivery():
    from unittest.mock import Mock
    conn = SeerPortConnection('192.0.2.5', ApiPort.OTHER)
    conn.is_connected = lambda: True
    conn._request_once = AsyncMock(return_value={'ret_code': 0})
    permit = Mock(return_value=None)
    result = await conn.request(6001, {'id': 2, 'status': True}, before_send=permit)
    assert result == {'ret_code': 0}
    permit.assert_called_once_with()
    conn._request_once.assert_awaited_once()


@pytest.mark.asyncio
@pytest.mark.parametrize('waiting_at', ['lock', 'spacing', 'reconnect'])
@pytest.mark.parametrize('ownership', ['camera', 'contact'])
async def test_foreign_task_queued_before_ownership_cannot_arrive_late(waiting_at, ownership):
    client = active_client()
    client._status, client._pending_station = 'Stopped', 'old'
    client.auto_charge = SimpleNamespace(prepare_navigation_departure=AsyncMock())
    conn = SeerPortConnection('192.0.2.5', ApiPort.TASK)
    conn.is_connected = lambda: True
    conn._request_once = AsyncMock(return_value={'ret_code': 0})
    client._ports[ApiPort.TASK] = conn
    waiting, proceed = asyncio.Event(), asyncio.Event()
    async def pending_stage():
        waiting.set()
        await proceed.wait()
    if waiting_at == 'lock':
        await conn._request_lock.acquire()
    elif waiting_at == 'spacing':
        conn._respect_request_interval = pending_stage
    else:
        connected = False
        conn.is_connected = lambda: connected
        async def recover():
            nonlocal connected
            await pending_stage()
            connected = True
        conn._recover_connection = recover
    task = asyncio.create_task(SeerNavigationService(client).goto_station('LM8'))
    if waiting_at == 'lock':
        await asyncio.sleep(0)
    else:
        await asyncio.wait_for(waiting.wait(), timeout=.5)
    if ownership == 'camera':
        client._mode3_camera_motion_owned = True
    else:
        arm_mode3_output(client, 'dock')
    if waiting_at == 'lock':
        conn._request_lock.release()
    else:
        proceed.set()
    with pytest.raises(RuntimeError, match='MODE3_OUTPUT_OWNED'):
        await asyncio.wait_for(task, timeout=.5)
    conn._request_once.assert_not_awaited()
    assert client._status == 'Stopped' and client._pending_station == 'old'
    assert conn._req_id == 0


@pytest.mark.asyncio
@pytest.mark.parametrize('command,body', [
    ('goto_station', {'id': 'LM8'}),
    ('goto_pose', {'script_name': 'syspy/goPath.py', 'script_args': {}}),
    ('goto_route', {'move_task_list': []}),
    ('free_nav', {'id': 'SELF_POSITION', 'freeGo': {}}),
    ('translate', {'dist': .1, 'vx': .02}),
    ('turn', {'angle': .1, 'vw': .02}),
    ('resume_task', {}),
])
async def test_raw_positive_task_commands_cannot_bypass_service_guard(command, body):
    client = active_client()
    client._mode3_camera_motion_owned = True
    with pytest.raises(RuntimeError, match='MODE3_OUTPUT_OWNED'):
        await client.send_command(command, **body)
    client._ports[ApiPort.TASK].request.assert_not_awaited()


@pytest.mark.asyncio
async def test_task_pause_and_cancel_and_control_stop_remain_unblocked():
    client = active_client()
    client._mode3_camera_motion_owned = True
    await client.send_command('pause_task')
    await client.send_command('cancel_task')
    await client.send_command('stop')
    assert client._ports[ApiPort.TASK].request.await_count == 2
    client._ports[ApiPort.CONTROL].request.assert_awaited_once()

