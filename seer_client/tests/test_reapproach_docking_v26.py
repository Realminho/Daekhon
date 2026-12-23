"""Mode-6 optical threshold, one verified LM return and final optical docking."""
import asyncio
import copy
import json
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import reapproach_docking as six
from seer_client.dock_charge import run_dock_charge, DockChargeError
from seer_client.marker_target import target_path
from seer_client.auto_charge import AutoChargeConfig
from seer_client.sql_bridge import SqlBridgeConfig
from seer_client.webui import _normalize_auto_charge_settings
from test_post_charge_dz_ui_v14 import ui


def test_saved_delta_z_is_per_amr_and_default_50(tmp_path):
    assert six.load_settings(tmp_path, robot_ip='amr')['trigger_dz_mm'] == 50.
    six.save_settings(tmp_path, robot_ip='amr', trigger_dz_mm=42.5)
    assert six.load_settings(tmp_path, robot_ip='amr')['trigger_dz_mm'] == 42.5
    with pytest.raises(ValueError, match='SETTINGS_MISMATCH'):
        six.load_settings(tmp_path, robot_ip='other')
    assert target_path(tmp_path, dock_mode=six.MODE).parent.name == '06_marker_reapproach_fully_inserted'


@pytest.mark.parametrize('bad', [0, -.1, .9, 500.1, math.nan, math.inf, 'bad'])
def test_invalid_delta_z_never_corrupts_saved_value(tmp_path, bad):
    six.save_settings(tmp_path, robot_ip='amr', trigger_dz_mm=50.)
    before = (tmp_path / six.FILENAME).read_bytes()
    with pytest.raises((ValueError, TypeError)):
        six.save_settings(tmp_path, robot_ip='amr', trigger_dz_mm=bad)
    assert (tmp_path / six.FILENAME).read_bytes() == before


def test_trigger_uses_current_pnp_relative_to_fully_inserted_goal():
    t = dict(z_m=.12, z_tolerance_m=.001)
    assert not six.reached(t, dict(z_m=.171), 50.)
    assert six.reached(t, dict(z_m=.17), 50.)
    assert six.reached(t, dict(z_m=.169), 50.)
    assert not six.reached(t, dict(z_m=.118), 50.)
    assert not six.reached(t, dict(z_m=.16, display_held=True), 50.)
    assert not six.reached(t, dict(z_m=math.nan), 50.)


@pytest.mark.asyncio
async def test_real_live_loop_stops_at_positive_trigger_without_reaching_full_target(monkeypatch, tmp_path):
    import seer_client.docking_action as runtime
    from test_mode3_near_live_v18 import _run_near_live
    actual = runtime.run_camera_docking
    async def probe(vehicle, **kw):
        goal = copy.deepcopy(runtime.load_marker_target(None))
        kw.update(marker_target_mode=six.MODE, reapproach_probe=True,
            reapproach_plan=dict(version='REAPPROACH_V26', target=goal, trigger_dz_mm=50.))
        return await actual(vehicle, **kw)
    monkeypatch.setattr(runtime, 'run_camera_docking', probe)
    samples = [(0., 90.)] * 8 + [(0., 70.)] * 8 + [(0., 52.)] * 8 + [(0., 49.5)] * 16
    result, commands, telemetry, lifecycle = await _run_near_live(monkeypatch, tmp_path, samples)
    assert result.success and result.phase == six.PHASE, result.message
    assert any(c['vx_mps'] > 0. for _, c in commands)
    assert all(c['vx_mps'] == 0. for index, c in commands if index >= 24)
    assert any(row.get('reapproach_trigger_latched') for row in telemetry)
    assert not any(row.get('marker_target_gate', {}).get('ok') for row in telemetry)
    assert commands[-1][1]['vx_mps'] == 0.
    assert [k for k, _ in lifecycle][-2:] == ['close', 'release']


@pytest.mark.asyncio
async def test_exactly_one_return_after_probe_then_full_target_and_charge_no_extra_push(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    import seer_client.charger_app_manual as app
    c, manager, charger = context(monkeypatch)
    plan = dict(version='REAPPROACH_V26', target={}, trigger_dz_mm=42.5)
    monkeypatch.setattr(six, 'load_plan', lambda *a: plan)
    c._vda_node = 'PRE_DOCK'
    events = []
    async def goto(name):
        assert name == 'LM7' and not charger.calls
        assert (2, True) not in c.io.calls
        events.append('return')
        c._station = c._vda_node = name
    c.navigation.goto_station = goto
    c.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    async def camera(vehicle, **kw):
        assert kw['marker_target_mode'] == six.MODE
        assert kw['reapproach_plan']['trigger_dz_mm'] == 42.5
        if kw['reapproach_probe']:
            events.append('probe')
            assert c._mode3_camera_motion_owned
            return SimpleNamespace(success=True, phase=six.PHASE)
        events.append('final')
        assert events == ['probe', 'return', 'final']
        assert c._dock_charge_status['reapproach_return_verified']
        assert c._mode6_return_verified_action == 'six'
        assert charger.manual and 'start_charge' in charger.calls
        assert c.io.cache.latest['DO'][0]['status'] is True
        assert not c._dock_charge_camera_aligned  # Final alignment has not passed yet.
        return SimpleNamespace(success=True, phase='DOCKED')
    wire = charger.send
    def start(ip, action, **kw):
        if action == 'start_charge':
            assert events[-1] == 'return'  # Power/START precede the second camera approach.
            c._charging = True
        return wire(ip, action, **kw)
    monkeypatch.setattr(app, 'send_charger_control', start)
    await run_dock_charge(c, landmark='LM7', camera_only=True, dock_mode=six.MODE,
        post_charge_target_dz_mm=-99., action_id='six', dock_runner=camera, charging_timeout_s=5.)
    assert events == ['probe', 'return', 'final']
    assert not c.steps
    assert c._dock_charge_status['reapproach_return_count'] == 1
    assert c._dock_charge_status['reapproach_phase'] == 'COMPLETE'
    assert c._dock_charge_status['post_charge_completion_basis'] == 'REAPPROACH_FINAL_MARKER'
    assert c._dock_charge_status['state'] == 'success' and charger.manual
    assert c.io.cache.latest['DO'][0]['status'] is True


@pytest.mark.asyncio
async def test_probe_failure_never_navigates_or_asserts_do2(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, manager, charger = context(monkeypatch)
    monkeypatch.setattr(six, 'load_plan', lambda *a: dict(version='REAPPROACH_V26', trigger_dz_mm=50.))
    c.navigation.goto_station = AsyncMock()
    camera = AsyncMock(return_value=SimpleNamespace(success=False, phase='FAILED', message='no marker'))
    with pytest.raises(DockChargeError, match='MODE6_TRIGGER_APPROACH_FAILED'):
        await run_dock_charge(c, landmark='LM7', camera_only=True, dock_mode=six.MODE,
            action_id='six', dock_runner=camera)
    c.navigation.goto_station.assert_not_awaited()
    assert (2, True) not in c.io.calls and not charger.calls
    assert camera.await_count == 1


@pytest.mark.asyncio
async def test_controller_station_alone_does_not_confirm_return(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, _, _ = context(monkeypatch)
    c._station = 'LM7'
    c._vda_node = 'LM8'
    c.navigation.goto_station = AsyncMock()
    c.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    with pytest.raises(RuntimeError, match='MODE6_RETURN_UNCONFIRMED'):
        await six.return_to_entry(c, landmark='LM7', remaining=lambda: .01, guard=lambda: None,
            diagnostics={}, publish=lambda *a: None)


@pytest.mark.asyncio
async def test_actual_stop_feedback_is_required_before_and_after_return(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, _, _ = context(monkeypatch)
    events = []
    async def speed():
        events.append('API1005')
    async def goto(name):
        assert events == ['API1005', 'API1005']
        events.append('return')
        c._station = c._vda_node = name
    c.status_service = SimpleNamespace(get_speed=speed)
    c.navigation.goto_station = goto
    c.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    diagnostics = {}
    await six.return_to_entry(c, landmark='LM7', remaining=lambda: 5., guard=lambda: None,
        diagnostics=diagnostics, publish=lambda *a: None)
    assert events == ['API1005', 'API1005', 'return', 'API1005', 'API1005']
    assert diagnostics['reapproach_return_verified']


def test_mode6_selection_and_launch_persistence(monkeypatch, tmp_path):
    from seer_client.launch_config import save_launch_config, load_launch_config
    monkeypatch.setenv('SEER_DOCK_CHARGE_DOCK_MODE', six.MODE)
    assert AutoChargeConfig.from_env().dock_charge_mode == six.MODE
    assert _normalize_auto_charge_settings({'dock_charge_mode': six.MODE})['dock_charge_mode'] == six.MODE
    p = tmp_path / 'launch.json'
    save_launch_config(p, sql={'camera_dock_mode': six.MODE})
    assert SqlBridgeConfig.from_mapping(load_launch_config(p)['sql']).camera_dock_mode == six.MODE


def test_mode6_camera_forms_and_saved_trigger_apply_to_sql_auto_common_runtime(ui):
    from test_post_charge_speed_ui_v13 import Handler
    from pathlib import Path
    from seer_client.webui import _render_seer_auto_charge_page
    from web import render
    _, web = ui
    camera = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(camera)
    assert camera.response[0] == 200
    html = camera.response[1]
    assert html.count('value="marker_reapproach"') >= 3
    assert 'name="reapproach_trigger_dz_mm"' in html
    assert '6번 · ΔZ 접근' in _render_seer_auto_charge_page(web, render, {})
    handler = Handler('/seer/docking/reapproach-settings/save')
    web._dispatch_post(handler, dict(csrf_token=web._csrf, robot='seer:R1',
        reauth_password='safe-fleet-secret-123', reapproach_trigger_dz_mm='37.5'))
    assert handler.response[0] == 302 and 'msg=' in handler.response[1]
    binding = web._seer_member_bindings['seer:R1']
    assert six.load_settings(Path(binding['runtime_dir']), robot_ip=binding['vehicle_ip'])['trigger_dz_mm'] == 37.5


@pytest.mark.asyncio
@pytest.mark.parametrize('from_sql', [False, True])
async def test_real_action_handler_returns_to_configured_landmark_and_completes_once(monkeypatch, from_sql):
    from test_cp_auto_charge_policy import setup
    from test_sql_dock_landmark_v9 import adapter_for, action_for, sql_payload
    from seer_client.marker_charge_observer import stop_mode3_dz_observer
    import seer_client.charger_app_manual as charger_app
    c, manager, charger = setup(monkeypatch, enabled=False, manual=True)
    manager.config = replace(manager.config, dock_charge_landmark='LM7')
    manager.start = lambda: None
    c._station = c._vda_node = 'LM7'
    c._charging_status_seq = c._charging_last_true_seq = 0
    c.control = SimpleNamespace(drive_native=AsyncMock(return_value={'ret_code': 0}))
    c.send_command = AsyncMock(return_value={'ret_code': 0})
    c.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    events = []
    async def goto(name):
        assert name == 'LM7'
        events.append('return')
        c._station = c._vda_node = name
    c.navigation.goto_station = goto
    monkeypatch.setattr(six, 'load_plan', lambda *a: dict(version='REAPPROACH_V26', trigger_dz_mm=50.))
    async def camera(vehicle, **kw):
        if not kw['live']:
            await asyncio.Event().wait()
        assert kw['marker_target_mode'] == six.MODE
        if kw['reapproach_probe']:
            events.append('probe')
            return SimpleNamespace(success=True, phase=six.PHASE)
        events.append('final')
        assert c._dock_charge_status['reapproach_return_verified']
        return SimpleNamespace(success=True, phase='DOCKED')
    monkeypatch.setattr('seer_client.docking_action.run_camera_docking', camera)
    wire = charger.send
    def send(ip, action, **kw):
        response = wire(ip, action, **kw)
        if action == 'start_charge': c._charging = True
        return response
    monkeypatch.setattr(charger_app, 'send_charger_control', send)
    payload = sql_payload()
    next(p for p in payload['actionParameters'] if p['key'] == 'dock_mode')['value'] = six.MODE
    next(p for p in payload['actionParameters'] if p['key'] == 'approach_from_landmark')['value'] = from_sql
    try:
        result = await adapter_for(c)._action_registry.execute(action_for(payload), adapter_for(c))
        assert result.status.value == 'FINISHED', result.description
        assert events == ['probe', 'return', 'final']
        assert c._dock_charge_status['reapproach_return_count'] == 1
    finally:
        await stop_mode3_dz_observer(c)
