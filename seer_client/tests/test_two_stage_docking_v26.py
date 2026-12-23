"""Two taught mode-5 goals, actual LIVE output ceiling and shared integrations.

All devices, camera frames and charger wire calls are offline fakes.
"""
import asyncio
import copy
import json
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import two_stage_docking as five
from seer_client.marker_target import target_path, save_from_capture, save_tolerances
from seer_client.marker_creep import propose
from seer_client.dock_charge import run_dock_charge, DockChargeError
from seer_client.auto_charge import AutoChargeConfig
from seer_client.sql_bridge import SqlBridgeConfig
from seer_client.webui import _normalize_auto_charge_settings, _sql_bridge_send_dock
from seer_docking import VelocityCommand
from test_post_charge_dz_ui_v14 import ui


def pair(speed=.005):
    first = dict(robot_ip='192.0.2.40', tag_id=4, source='ARUCO_PNP',
        x_m=.01, y_m=0., z_m=.14, yaw_deg=0., marker_dictionary='DICT_4X4_50',
        camera_serial='', camera_mount={}, camera_rotation_deg=0, tag_size_m=.04,
        x_tolerance_m=.0015, z_tolerance_m=.001, yaw_tolerance_deg=1.,
        final_approach_speed_mps=.0005)
    return five.validate_pair(first, dict(first, z_m=.12), speed_cap_mps=speed)


def test_two_independent_folders_do_not_copy_any_existing_target(tmp_path):
    old = target_path(tmp_path, dock_mode='marker_charge_creep')
    old.write_text('{}', encoding='utf-8')
    first, second = [target_path(tmp_path, dock_mode=m) for m in five.TARGET_MODES]
    assert first.parent.name == '05_1_marker_before_pin'
    assert second.parent.name == '05_2_marker_fully_inserted'
    assert first != second != old and not first.exists() and not second.exists()
    assert old.read_text(encoding='utf-8') == '{}'


@pytest.mark.parametrize('key,value', [('robot_ip', 'other'), ('tag_id', 8),
    ('camera_rotation_deg', 180), ('camera_mount', {'xyz_m': [1, 0, 0]}),
    ('tag_size_m', .05), ('marker_dictionary', 'OTHER'), ('camera_serial', 'other')])
def test_mixed_robot_camera_or_marker_targets_are_rejected(key, value):
    p = pair()
    final = dict(p['final'], **{key: value})
    with pytest.raises(ValueError, match='TARGET_MISMATCH'):
        five.validate_pair(p['entry'], final)


@pytest.mark.parametrize('z', [.141, .14, .1395, .03])
def test_reversed_same_or_excessive_depth_goals_are_rejected(z):
    p = pair()
    with pytest.raises(ValueError, match='TARGET_ORDER'):
        five.validate_pair(p['entry'], dict(p['final'], z_m=z))


@pytest.mark.parametrize('speed', [.001, .0045, .020])
def test_second_ceiling_uses_do2_setting_independent_of_final_six_mm_setting(speed):
    p = pair(speed)
    assert p['speed_cap_mps'] == speed
    assert p['final']['final_approach_speed_mps'] == .0005
    assert five.limit_command(VelocityCommand(.1, .2), speed).v == speed
    assert five.limit_command(VelocityCommand(.1, .2), speed).omega == math.radians(1.)
    assert five.limit_command(VelocityCommand(-.1, 0.), speed).v == 0.
    assert five.limit_command(VelocityCommand(.1, .2), speed, ready=False) == VelocityCommand(0., 0.)


@pytest.mark.parametrize('speed', [0, -.01, .0005, .0201, math.nan, math.inf])
def test_invalid_second_speed_is_rejected(speed):
    with pytest.raises(ValueError, match='SPEED_INVALID'):
        pair(speed)


def test_first_stage_is_the_existing_three_algorithm():
    p = pair()
    for dz in [.001, .005, .012, .03, .07, .3]:
        for dx in [-.003, 0., .003]:
            for yaw in [-1.8, 0., 1.8]:
                pose = dict(x_m=.01 + dx, z_m=.14 + dz, yaw_deg=yaw, angle_reliable=True)
                assert propose(p['entry'], pose, marker_target_mode=five.ENTRY_MODE) == propose(
                    p['entry'], pose, marker_target_mode='marker_charge_creep')


def test_second_steering_is_the_same_algorithm_and_ignores_six_mm_speed():
    p = pair()
    for dz in [.001, .005, .012, .03, .07]:
        pose = dict(x_m=.012, z_m=.12 + dz, yaw_deg=.6, angle_reliable=True)
        a = propose(p['final'], pose, marker_target_mode=five.FINAL_MODE)
        b = propose(dict(p['final'], final_approach_speed_mps=.010), pose,
                    marker_target_mode='marker_charge_creep')
        assert a == b


def test_targets_and_tolerances_are_locked_during_both_stages():
    p = pair()
    five.require_stage_target(p, five.ENTRY_MODE, p['entry'])
    five.require_stage_target(p, five.FINAL_MODE, p['final'])
    for changed in [dict(p['final'], x_m=.013), dict(p['final'], z_tolerance_m=.009)]:
        with pytest.raises(ValueError, match='TARGET_CHANGED'):
            five.require_stage_target(p, five.FINAL_MODE, changed)
    with pytest.raises(ValueError, match='PLAN_REQUIRED'):
        five.require_stage_target(None, five.FINAL_MODE, p['final'])


def test_real_teach_and_plan_loader_require_both_targets_and_current_calibration(monkeypatch, tmp_path):
    import seer_client.docking_action as runtime
    cfg = json.loads(runtime.default_config_path().read_text(encoding='utf-8'))
    config_path = tmp_path / 'config.json'
    config_path.write_text(json.dumps(cfg), encoding='utf-8')
    monkeypatch.setattr(runtime, '_runtime_paths', lambda: (tmp_path / 'status.json', tmp_path / 'preview.jpg'))
    monkeypatch.setattr('seer_client.docking_profiles.load_effective_docking_config', lambda b, **kw: (b, None))
    vehicle = SimpleNamespace(robot_ip='192.0.2.40')
    for mode, z in [(five.ENTRY_MODE, .14), (five.FINAL_MODE, .12)]:
        cap = dict(stable=True, samples=18, x_m=.01, y_m=0., z_m=z, yaw_deg=0.,
                   spread_x_mm=.1, spread_z_mm=.1, spread_yaw_deg=.1)
        save_from_capture(target_path(tmp_path, dock_mode=mode), cap, robot_ip=vehicle.robot_ip,
            tag_id=cfg['tag_id'], marker_dictionary=cfg.get('marker_dictionary', 'DICT_4X4_50'),
            camera_mount=cfg.get('camera_mount', {}), camera_serial=str(cfg['camera'].get('serial', '') or ''),
            camera_rotation_deg=cfg['camera'].get('rotation_deg', 0), tag_size_m=cfg['tag_size_m'])
        if mode == five.ENTRY_MODE:
            with pytest.raises(ValueError, match='TARGETS_MISSING'):
                five.load_plan(vehicle, config_path, speed_cap_mps=.0045)
    save_tolerances(tmp_path, robot_ip=vehicle.robot_ip, x_tolerance_mm=1.2,
        z_tolerance_mm=.8, yaw_tolerance_deg=.7, final_approach_speed_mm_s=.5)
    plan = five.load_plan(vehicle, config_path, speed_cap_mps=.0045)
    assert plan['speed_cap_mps'] == .0045
    assert plan['entry']['x_tolerance_m'] == plan['final']['x_tolerance_m'] == .0012
    assert plan['entry']['final_approach_speed_mps'] == plan['final']['final_approach_speed_mps'] == .0005


@pytest.mark.asyncio
@pytest.mark.parametrize('speed', [.001, .0045, .020])
async def test_actual_second_camera_loop_caps_even_injected_fast_smoother_and_charging_true(monkeypatch, tmp_path, speed):
    import seer_client.docking_action as runtime
    from test_mode3_near_live_v18 import _run_near_live
    actual = runtime.run_camera_docking
    async def second(vehicle, **kw):
        goal = runtime.load_marker_target(None)
        goal['final_approach_speed_mps'] = .0005  # Must not cap the second phase.
        plan = dict(version=five.VERSION, entry=dict(goal, z_m=.14), final=copy.deepcopy(goal), speed_cap_mps=speed)
        vehicle._dock_charge_in_progress = vehicle._dock_charge_camera_aligned = True
        vehicle._charging = True  # Charging must not terminate camera alignment.
        vehicle._mode5_stage1_action = kw['action_id']
        vehicle._mode3_output_owner = dict(active=True, action_id=kw['action_id'])
        kw.update(marker_target_mode=five.FINAL_MODE, two_stage_plan=plan, two_stage_guard=lambda: True)
        return await actual(vehicle, **kw)
    monkeypatch.setattr(runtime, 'run_camera_docking', second)
    samples = [(0., 25.)] * 8 + [(0., 15.)] * 8 + [(0., 9.)] * 8 + [(0., 4.)] * 8 + [(0., 0.)] * 8
    result, commands, telemetry, lifecycle = await _run_near_live(
        monkeypatch, tmp_path, samples, inject_fast_smoother=True)
    assert result.success, result.message
    positive = [c['vx_mps'] for _, c in commands if c['vx_mps'] > 0]
    assert positive and max(positive) <= speed + 1e-12
    assert max(positive) > .0005
    assert all(c['vy_mps'] == 0. and abs(c['w_rad_s']) <= math.radians(1.) for _, c in commands)
    assert commands[-1][1]['vx_mps'] == 0.
    assert any(row.get('two_stage_phase') == 2 for row in telemetry)
    assert [event for event, _ in lifecycle][-2:] == ['close', 'release']


@pytest.mark.asyncio
async def test_second_live_cannot_start_without_first_pass_and_same_output_owner(monkeypatch):
    with pytest.raises(RuntimeError, match='STAGE1_REQUIRED'):
        five.require_final_owner(SimpleNamespace(), 'other')


@pytest.mark.asyncio
@pytest.mark.parametrize('missing', [True, False])
async def test_full_sequence_checks_both_goals_before_any_motion_or_output(monkeypatch, missing):
    from test_mode3_manual_charge_v10 import context
    c, manager, charger = context(monkeypatch)
    p = pair(.0045)
    speeds = []
    def load(*a, **kw):
        speeds.append(kw['speed_cap_mps'])
        if missing:
            raise ValueError('MODE5_TARGETS_MISSING: 2차 정답 없음')
        return p
    monkeypatch.setattr(five, 'load_plan', load)
    calls = []
    async def camera(vehicle, **kw):
        calls.append(kw['marker_target_mode'])
        if kw['marker_target_mode'] == five.ENTRY_MODE:
            assert not charger.calls and (2, True) not in c.io.calls
        else:
            assert c.io.cache.latest['DO'][0]['status'] is True
            assert charger.manual and 'start_charge' in charger.calls
            assert c._mode5_stage2_pending
            assert not c._dock_charge_status.get('two_stage_final_aligned')
            c._charging = True  # Early true remains current through completion.
            for _ in range(50):
                if kw['two_stage_guard'](): break
                await asyncio.sleep(.01)
            assert kw['two_stage_guard']()
            assert kw['two_stage_plan']['speed_cap_mps'] == .0045
        return SimpleNamespace(success=True, phase='DOCKED')
    if missing:
        with pytest.raises(ValueError, match='TARGETS_MISSING'):
            await run_dock_charge(c, camera_only=True, dock_mode=five.ENTRY_MODE,
                post_charge_push_speed_mps=.0045, action_id='five', dock_runner=camera)
        assert not calls and not c.io.calls and not charger.calls
    else:
        await run_dock_charge(c, camera_only=True, dock_mode=five.ENTRY_MODE,
            post_charge_push_speed_mps=.0045, post_charge_target_dz_mm=-99.,
            action_id='five', dock_runner=camera, charging_timeout_s=5.)
        assert calls == list(five.TARGET_MODES)
        assert c.steps == []  # No old negative-dZ/fixed-distance push after target 2.
        assert c._dock_charge_status['state'] == 'success'
        assert c._dock_charge_status['two_stage_phase'] == 'COMPLETE'
        assert c._dock_charge_status['post_charge_completion_basis'] == 'TWO_STAGE_FINAL_MARKER'
        assert c._dock_charge_status['contact_final_stop_verified']
        assert c.io.cache.latest['DO'][0]['status'] is True
        assert not c._mode5_stage2_pending
        assert 'automatic_mode' not in charger.calls
    assert speeds == [.0045]


@pytest.mark.asyncio
async def test_second_failure_cleans_output_and_charger_without_running_old_push(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, manager, charger = context(monkeypatch)
    monkeypatch.setattr(five, 'load_plan', lambda *a, **kw: pair(.001))
    async def camera(vehicle, **kw):
        if kw['marker_target_mode'] == five.FINAL_MODE:
            return SimpleNamespace(success=False, phase='FAILED', message='marker lost')
        return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError, match='MODE5_STAGE2_FAILED'):
        await run_dock_charge(c, camera_only=True, dock_mode=five.ENTRY_MODE,
            post_charge_push_speed_mps=.001, action_id='five', dock_runner=camera, charging_timeout_s=5.)
    assert not c.steps and not c._dock_charge_in_progress
    assert c.io.calls[-1] == (2, False) and charger.calls[-1] == 'stop_charge'
    assert not c._dock_charge_camera_aligned and not c._mode5_stage2_pending


@pytest.mark.asyncio
async def test_do5_is_not_docked_on_first_pass_or_early_charging(monkeypatch):
    from test_cp_auto_charge_policy import setup
    c, manager, _ = setup(monkeypatch, enabled=False)
    c._mode5_stage2_pending = True
    c._dock_charge_camera_aligned = c._charging = True
    await manager._update_docked_signal(at_cp=True, task_status=4, charging=True)
    assert c.io.calls[-1] == (5, False)


def test_mode5_auto_sql_independent_settings_and_launcher_persist(monkeypatch, tmp_path):
    from seer_client.launch_config import save_launch_config, load_launch_config
    monkeypatch.setenv('SEER_DOCK_CHARGE_DOCK_MODE', five.ENTRY_MODE)
    assert AutoChargeConfig.from_env().dock_charge_mode == five.ENTRY_MODE
    assert _normalize_auto_charge_settings({'dock_charge_mode': five.ENTRY_MODE})['dock_charge_mode'] == five.ENTRY_MODE
    path = tmp_path / 'launch.json'
    save_launch_config(path, sql={'camera_dock_mode': five.ENTRY_MODE})
    cfg = SqlBridgeConfig.from_mapping(load_launch_config(path)['sql'])
    assert cfg.camera_dock_mode == five.ENTRY_MODE
    sent = []
    def instant(action, parameters, **kw):
        sent.append(parameters)
        return {'actions': [{'actionId': 'five-sql'}]}
    web = SimpleNamespace(_specs={'amr': SimpleNamespace(manufacturer='seer')},
        _seer_sql_bridge=SimpleNamespace(config=cfg),
        _seer_vda_traces={'amr': SimpleNamespace(factory=SimpleNamespace(instant_action=instant))},
        _seer_vda_senders={'amr': SimpleNamespace(send_exact=lambda *a: (True, 'sent'), local_sender=None)})
    assert _sql_bridge_send_dock(web, 'amr')[0]
    assert sent == [{'dock_mode': five.ENTRY_MODE, 'approach_from_landmark': True,'sql_move_handoff':True}]
    assert _normalize_auto_charge_settings({'dock_charge_mode': 'marker_pin_insert'})['dock_charge_mode'] == 'marker_pin_insert'


def test_mode5_fleet_persists_and_reaches_adapter_command(tmp_path):
    from seer_client.fleet import SeerRobotConfig, save_seer_fleet, load_seer_fleet
    from test_post_charge_dz_ui_v14 import SeerFleetWebUiApplication
    robot = SeerRobotConfig(serial='R5', simulator=True, auto_start=False,
                            dock_charge_mode=five.ENTRY_MODE, post_charge_push_speed_mps=.0045)
    path = tmp_path / 'fleet.toml'
    save_seer_fleet(path, (robot,))
    restored = load_seer_fleet(path)[0]
    assert restored.dock_charge_mode == five.ENTRY_MODE
    app = SeerFleetWebUiApplication(robots=(restored,), username='seer', password='safe-secret-123',
        auto_start=False, runtime_root=tmp_path / 'runtime', ipc_root=tmp_path / 'ipc')
    args = list(app.members[0].adapter_command())
    assert args[args.index('--seer-dock-charge-dock-mode') + 1] == five.ENTRY_MODE


def test_camera_teach_preview_live_auto_and_sql_options_and_speed_forward(ui, monkeypatch):
    from test_post_charge_speed_ui_v13 import Handler
    from seer_client.webui import _render_seer_auto_charge_page
    from web import render
    _, web = ui
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert page.response[0] == 200
    html = page.response[1]
    assert html.count('value="marker_two_stage"') >= 3
    assert html.count('value="marker_two_stage_final"') >= 2
    assert '5번 2차 최대속도' in html
    assert '두 정답 1차→2차' in _render_seer_auto_charge_page(web, render, {})
    assert 'two_stage_final_aligned&&five.contact_final_stop_verified' in html
    captured = []
    monkeypatch.setattr(web, '_post_action', lambda handler, key, form: captured.append(form))
    for action, mode in [('seerCameraDock', five.ENTRY_MODE),
                         ('seerCameraDockPreview', five.ENTRY_MODE),
                         ('seerCameraDockPreview', five.FINAL_MODE)]:
        form = dict(robot='seer:R1', action_type=action, dock_mode=mode,
                    marker_target_mode=mode, confirm='on', post_charge_push_speed_mmps='1')
        web._dispatch_post(Handler('/seer/docking/action'), form)
    assert len(captured) == 3
    assert captured[0]['post_charge_push_speed_mps'] == .001
    assert captured[1]['marker_target_mode'] == five.ENTRY_MODE
    assert captured[2]['marker_target_mode'] == five.FINAL_MODE


@pytest.mark.asyncio
async def test_auto_charge_passes_mode5_and_do2_speed_to_same_shared_runner(monkeypatch):
    from test_cp_auto_charge_policy import setup
    c, manager, _ = setup(monkeypatch)
    c._vda_node = 'LM7'
    manager.config = replace(manager.config, dock_charge_mode=five.ENTRY_MODE, post_charge_push_speed_mps=.0045)
    manager._ensure_charger_automatic = AsyncMock()
    manager._robot_stopped = lambda: True
    manager._at_charge_cp = lambda: False
    monkeypatch.setattr('seer_client.vda_position.location', lambda c: object())
    runner = AsyncMock()
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    await manager._auto_dock_charge_sequence()
    assert runner.await_count == 1
    assert runner.await_args.kwargs['dock_mode'] == five.ENTRY_MODE
    assert runner.await_args.kwargs['post_charge_push_speed_mps'] == .0045


@pytest.mark.asyncio
@pytest.mark.parametrize('position,navigate', [('LM8', True), ('LM7', False)])
async def test_sql_actual_handler_navigates_if_needed_then_runs_both_mode5_goals(monkeypatch, position, navigate):
    from test_cp_auto_charge_policy import setup
    from test_sql_dock_landmark_v9 import adapter_for, action_for, sql_payload
    from seer_client.marker_charge_observer import stop_mode3_dz_observer
    c, manager, charger = setup(monkeypatch, enabled=False, manual=True)
    manager.config = replace(manager.config, dock_charge_landmark='LM7', post_charge_push_speed_mps=.001)
    manager.start = lambda: None
    c._station, c._vda_node = 'LM7', position
    c._map_nodes['LM7'] = (3., 2., 0.)
    c._charging_status_seq = c._charging_last_true_seq = 0
    c.control = SimpleNamespace(drive_native=AsyncMock(return_value={'ret_code': 0}))
    c.send_command = AsyncMock(return_value={'ret_code': 0})
    c.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    events = []
    async def goto(name):
        events.append('navigate')
        c._station = c._vda_node = name
    c.navigation.goto_station = goto
    monkeypatch.setattr(five, 'load_plan', lambda *a, **kw: pair(kw['speed_cap_mps']))
    async def camera(vehicle, **kw):
        if not kw.get('live'):
            await asyncio.Event().wait()  # Passive monitor, explicitly cancelled below.
        mode = kw['marker_target_mode']
        events.append(mode)
        if mode == five.FINAL_MODE:
            assert charger.manual and charger.current > 0
            assert c.io.cache.latest['DO'][0]['status'] is True
            for _ in range(100):
                if kw['two_stage_guard'](): break
                await asyncio.sleep(.01)
            assert kw['two_stage_guard']()
            c._charging = True
        return SimpleNamespace(success=True, phase='DOCKED')
    monkeypatch.setattr('seer_client.docking_action.run_camera_docking', camera)
    adapter = adapter_for(c)
    payload = sql_payload()
    next(p for p in payload['actionParameters'] if p['key'] == 'dock_mode')['value'] = five.ENTRY_MODE
    try:
        result = await adapter._action_registry.execute(action_for(payload), adapter)
        assert result.status.value == 'FINISHED', result.description
        assert events == (['navigate'] if navigate else []) + list(five.TARGET_MODES)
        assert c._dock_charge_status['two_stage_phase'] == 'COMPLETE'
        assert c._dock_charge_status['two_stage_second_speed_cap_mm_s'] == 1.
        assert c._mode3_dz_observer_target_mode == five.FINAL_MODE
    finally:
        await stop_mode3_dz_observer(c)


@pytest.mark.asyncio
async def test_second_phase_repairs_real_do2_off_and_charger_start_before_pass(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, manager, charger = context(monkeypatch)
    monkeypatch.setattr(five, 'load_plan', lambda *a, **kw: pair(.001))
    async def camera(vehicle, **kw):
        if kw['marker_target_mode'] == five.FINAL_MODE:
            c._charging = True
            c.io.cache.latest['DO'][0]['status'] = False
            charger.current = 0
            for _ in range(200):
                if (kw['two_stage_guard']() and c.io.calls.count((2, True)) >= 2
                        and charger.calls.count('start_charge') >= 2):
                    break
                await asyncio.sleep(.01)
            assert kw['two_stage_guard']()
            assert c.io.calls.count((2, True)) >= 2
            assert charger.calls.count('start_charge') >= 2
        return SimpleNamespace(success=True, phase='DOCKED')
    await run_dock_charge(c, camera_only=True, dock_mode=five.ENTRY_MODE,
        post_charge_push_speed_mps=.001, action_id='five', dock_runner=camera, charging_timeout_s=5.)
    assert c._dock_charge_status['state'] == 'success'
    assert 'automatic_mode' not in charger.calls


@pytest.mark.asyncio
async def test_cancel_during_second_stage_drains_feedback_then_releases_do2(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c, manager, charger = context(monkeypatch)
    monkeypatch.setattr(five, 'load_plan', lambda *a, **kw: pair(.001))
    second_entered = asyncio.Event()
    async def camera(vehicle, **kw):
        if kw['marker_target_mode'] == five.FINAL_MODE:
            second_entered.set()
            await asyncio.Event().wait()
        return SimpleNamespace(success=True)
    task = asyncio.create_task(run_dock_charge(c, camera_only=True, dock_mode=five.ENTRY_MODE,
        post_charge_push_speed_mps=.001, action_id='five', dock_runner=camera, charging_timeout_s=5.))
    await asyncio.wait_for(second_entered.wait(), 3.)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert c.io.calls[-1] == (2, False) and charger.calls[-1] == 'stop_charge'
    assert not c._dock_charge_in_progress and not c._mode5_stage2_pending
    assert not c._dock_charge_camera_aligned
    assert not any(t.get_name() == 'mode5-do2-charger-feedback' for t in asyncio.all_tasks() if t is not asyncio.current_task())
