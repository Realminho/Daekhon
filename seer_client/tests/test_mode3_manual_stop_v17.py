"""A manual STOP cancels the contact owner before its START keeper can repair it."""
import asyncio
import copy
import shutil
import subprocess
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

import seer_client.webui as ui_module
import seer_client.marker_charge_observer as camera
from seer_client.dock_charge import run_dock_charge
from test_mode3_manual_charge_v10 import context
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler
from test_camera_dz_charge_push_v14 import (
    TARGET, publish, install_native_contact_stream, refresh_fake_charging_status,
)


def post_stop(web):
    handler = Handler('/seer/charger/manual')
    web._dispatch_post(handler, {'csrf_token': web._csrf, 'key': 'seer:R1',
        'action': 'stop_charge', 'safety_confirmed': 'true'})
    return handler.response


def controller_state(monkeypatch, web, status):
    web._seer_member_bindings['seer:R1']['charger_ip'] = '192.0.2.41'
    monkeypatch.setitem(ui_module._SEER_MAP_VIEWS, 'seer:R1', {'controller_status_path': 'fake-status'})
    monkeypatch.setattr(ui_module, 'read_controller_status_cache', lambda path: status)
    monkeypatch.setitem(ui_module._SEER_CHARGER_MANUAL_AT, 'seer:R1', 0.)


@pytest.mark.parametrize('dock', [
    {'state': 'running', 'dock_mode': 'marker_charge_creep'},
    {'state': 'accepted', 'dock_mode': 'marker_charge_creep'},
    {'state': 'running', 'mode3_output_owner': {'active': True}},
])
def test_active_mode3_manual_stop_delegates_to_owner_without_direct_19106(monkeypatch, ui, dock):
    _app, web = ui
    controller_state(monkeypatch, web, {'dock_charge': dock})
    cancel = []
    monkeypatch.setattr(ui_module, '_sql_bridge_cancel_dock',
        lambda w, key: (cancel.append(key) or True, 'queued', 'mode3-stop-1'))
    monkeypatch.setattr(ui_module, '_charger_execute_sequence', lambda *a: pytest.fail('direct 19106 STOP raced keeper'))
    status, result = post_stop(web)
    assert status == 202 and result['ok'] and result['pending']
    assert cancel == ['seer:R1'] and result['cancel_action_id'] == 'mode3-stop-1'
    assert result['command_sent'] is False and result['sent'] is False
    assert result['acknowledged'] is False and result['verified'] is False
    assert result['stop_completed'] is False and result['response_stage'] == 'MODE3_STOP_REQUESTED'
    assert result['message'] == '카메라 3번 충전 중단 요청 전달 · 도킹 및 충전 정리 완료 확인 대기'


def test_cancel_transport_failure_reports_not_sent_and_never_falls_back_to_direct_stop(monkeypatch, ui):
    _app, web = ui
    controller_state(monkeypatch, web, {'dock_charge': {'state': 'running', 'dock_mode': 'marker_charge_creep'}})
    monkeypatch.setattr(ui_module, '_sql_bridge_cancel_dock', lambda *a: (False, 'Adapter offline', ''))
    monkeypatch.setattr(ui_module, '_charger_execute_sequence', lambda *a: pytest.fail('unsafe direct STOP fallback'))
    status, result = post_stop(web)
    assert status == 502 and not result['ok'] and not result['pending']
    assert result['response_stage'] == 'NOT_SENT' and not result['cancel_action_sent']
    assert not result['command_sent'] and not result['verified']
    assert 'Adapter offline' in result['message']


@pytest.mark.parametrize('dock', [None, {'state': 'running', 'dock_mode': 'marker'},
    {'state': 'success', 'dock_mode': 'marker_charge_creep', 'mode3_output_owner': {'active': True}}])
def test_ordinary_or_completed_charging_stop_keeps_original_direct_sequence(monkeypatch, ui, dock):
    _app, web = ui
    controller_state(monkeypatch, web, {'dock_charge': dock})
    calls = []
    monkeypatch.setattr(ui_module, '_sql_bridge_cancel_dock', lambda *a: pytest.fail('ordinary charge STOP delegated'))
    def execute(*args):
        calls.append(args)
        return {'sent': True, 'acknowledged': True, 'verified': True, 'message': 'STOP verified'}
    monkeypatch.setattr(ui_module, '_charger_execute_sequence', execute)
    status, result = post_stop(web)
    assert status == 200 and result['verified'] and result['command_sent']
    assert len(calls) == 1 and calls[0][3] == 'stop_charge'


def test_pending_stop_javascript_has_valid_syntax_and_explicit_pending_branch(tmp_path):
    source = ui_module._SEER_PRESERVE_FORM_INTERACTION_JS
    assert "data.pending&&data.response_stage==='MODE3_STOP_REQUESTED'" in source
    assert '실제 정지 확인 대기' in source
    node = shutil.which('node')
    if node:
        script = tmp_path / 'forms.js'
        script.write_text(source.removeprefix('<script>').removesuffix('</script>'), encoding='utf-8')
        # The shared constant may wrap its source in whitespace plus script tags.
        text = script.read_text(encoding='utf-8').strip()
        script.write_text(text.removeprefix('<script>').removesuffix('</script>'), encoding='utf-8')
        subprocess.run([node, '--check', str(script)], check=True, capture_output=True)


def adapter_for(vehicle):
    import seer_client.bridge as bridge
    bridge.install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    cfg = copy.deepcopy(get_config())
    bridge._disable_jibot_only_runtime_sources(cfg)
    adapter = Adapter(config=cfg)
    adapter._vehicle = vehicle
    adapter._update_instant_action_status = lambda *a, **kw: None
    adapter.order = None
    return adapter


def stop_action():
    return SimpleNamespace(action_id='operator-stop', action_type='seerCancelActiveAction', action_parameters=[])


@pytest.mark.asyncio
async def test_vda_order_restriction_still_rejects_before_setting_stop_flag(monkeypatch):
    vehicle = SimpleNamespace(_mode3_camera_motion_owned=True)
    adapter = adapter_for(vehicle)
    adapter.order = object()
    result = await adapter._action_registry.execute(stop_action(), adapter)
    assert result.status.value == 'FAILED' and 'cancelOrder' in result.description
    assert not getattr(vehicle, '_mode3_output_stop_requested', False)


@pytest.mark.asyncio
async def test_auto_task_cancelled_before_dock_entry_clears_stop_flag_after_drain(monkeypatch):
    import seer_client.bridge as bridge
    vehicle = SimpleNamespace(_dock_charge_in_progress=False, _mode3_camera_motion_owned=False,
        auto_charge=SimpleNamespace(), send_command=AsyncMock(return_value={'ret_code': 0}),
        control=SimpleNamespace(drive_native=AsyncMock(return_value={'ret_code': 0})))
    adapter = adapter_for(vehicle)
    monkeypatch.setattr(bridge, 'write_jack_status', lambda *a, **kw: None)
    entered = asyncio.Event()
    async def preparing():
        try:
            entered.set()
            await asyncio.Event().wait()
        finally:
            assert vehicle._mode3_output_stop_requested is True
    task = asyncio.create_task(preparing())
    vehicle.auto_charge._dock_charge_task = task
    await entered.wait()
    result = await adapter._action_registry.execute(stop_action(), adapter)
    assert result.status.value == 'FINISHED' and task.cancelled()
    assert vehicle._mode3_output_stop_requested is False


@pytest.mark.asyncio
@pytest.mark.parametrize('shared_alias', [False, True])
async def test_adapter_cancels_auto_owner_and_drains_late_start_before_cleanup_stop(monkeypatch, shared_alias):
    import seer_client.charger_app_manual as app
    import seer_client.bridge as bridge
    c, manager, charger = context(monkeypatch, manual=True)
    optical = SimpleNamespace(dz=-16., valid=True, positive_count=0)
    entered, release = threading.Event(), threading.Event()
    events = []
    original_send = charger.send
    def send(ip, action, **kwargs):
        events.append(action + '-begin')
        if action == 'start_charge' and charger.calls.count('start_charge') == 1:
            entered.set()
            assert release.wait(2.)
        result = original_send(ip, action, **kwargs)
        events.append(action + '-end')
        return result
    monkeypatch.setattr(app, 'send_charger_control', send)
    def interrupt(count):
        if count == 4: charger.current = 0.
    commands = install_native_contact_stream(c, optical, speed=.012, goal=-100., after_positive=interrupt)
    async def observe(vehicle, **kwargs):
        camera.begin_mode3_dz_producer(c, action_id=kwargs['action_id'], producer_id='manual-stop-test',
            target=TARGET, marker_target_mode='marker_charge_creep')
        while True:
            publish(c, optical, action=kwargs['action_id'])
            refresh_fake_charging_status(c)
            await asyncio.sleep(.001)
    actual_start = camera.start_mode3_dz_observer
    monkeypatch.setattr(camera, 'start_mode3_dz_observer',
        lambda vehicle, action_id, **kw: actual_start(vehicle, action_id, runner=observe))
    async def aligned(*args, **kwargs): return SimpleNamespace(success=True)
    adapter = adapter_for(c)
    monkeypatch.setattr(bridge, 'write_jack_status', lambda *a, **kw: None)
    owner = asyncio.create_task(run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
        dock_runner=aligned, action_id='auto-owner', post_charge_target_dz_mm=-100.,
        post_charge_push_speed_mps=.012, charging_timeout_s=5.))
    manager._dock_charge_task = owner
    if shared_alias:
        adapter._seer_camera_dock_task = owner
        adapter._seer_camera_dock_action_id = 'auto-owner'
        adapter._seer_camera_dock_live = True
    cancel = None
    try:
        for _ in range(200):
            if entered.is_set(): break
            await asyncio.sleep(.01)
        assert entered.is_set()
        cancel = asyncio.create_task(adapter._action_registry.execute(stop_action(), adapter))
        await asyncio.sleep(.04)
        assert c._mode3_output_stop_requested and not cancel.done()
        assert 'stop_charge' not in charger.calls
        count = optical.positive_count
        release.set()
        result = await asyncio.wait_for(cancel, 2.)
        assert result.status.value == 'FINISHED', result.description
        assert owner.cancelled() and owner.cancelling() == 1 and optical.positive_count == count
        assert charger.calls == ['start_charge', 'start_charge', 'stop_charge']
        assert events[-3:] == ['start_charge-end', 'stop_charge-begin', 'stop_charge-end']
        assert charger.current == 0. and c.io.calls[-1] == (2, False)
        assert not c._dock_charge_in_progress and not c._mode3_camera_motion_owned
        assert not c._mode3_output_stop_requested
    finally:
        release.set()
        for task in (cancel, owner):
            if task is not None and not task.done(): task.cancel()
        await asyncio.gather(*(task for task in (cancel, owner) if task is not None), return_exceptions=True)
        await camera.stop_mode3_dz_observer(c)
