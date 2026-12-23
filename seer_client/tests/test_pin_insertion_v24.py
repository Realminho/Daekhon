"""Bounded mode-4 camera insertion; no real devices or network operations."""
import asyncio
import math
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import continuous_contact as continuous
from seer_client.marker_charge_observer import begin_mode3_dz_producer, publish_mode3_dz_frame, read_mode3_dz_sample
from seer_client.pin_insertion import (PinInsertionAlignment, PinAlignmentError,
    alignment_fields, endpoint_aligned, validated_errors)
from seer_client.marker_target import target_path
from seer_client.auto_charge import AutoChargeConfig
from seer_client.sql_bridge import SqlBridgeConfig
from seer_client.webui import _normalize_auto_charge_settings, _sql_bridge_send_dock
from test_continuous_contact_v15 import Chassis
from test_post_charge_dz_ui_v14 import ui


def sample(seq, dx=.8, yaw=.4, **kw):
    return dict(valid=True, marker_target_mode='marker_pin_insert', producer_id='camera',
                seq=seq, dx_mm=dx, dyaw_deg=yaw, x_tolerance_mm=1.5, yaw_tolerance_deg=1., **kw)


@pytest.mark.parametrize('dx,yaw', [(0., 0.), (.2, .1), (-.2, -.1)])
def test_quiet_band_does_not_produce_side_to_side_corrections(dx, yaw):
    servo = PinInsertionAlignment()
    for seq in range(1, 120):
        command = servo.update(sample(seq, dx=dx, yaw=yaw), seq / 30)
        assert command in (None, 0.)


@pytest.mark.parametrize('dx,yaw,sign', [(1.2, .8, -1), (-1.2, -.8, 1), (1., 0., -1), (0., .8, -1)])
def test_same_camera_polarity_small_turn_and_slew_limits(dx, yaw, sign):
    servo = PinInsertionAlignment()
    previous = 0.
    for seq in range(1, 90):
        result = servo.update(sample(seq, dx=dx, yaw=yaw), seq / 30.)
        if result is None:
            continue
        degrees = math.degrees(result)
        assert 0 < sign * degrees <= .2
        assert abs(degrees - previous) <= .3 / 30 + 1e-8
        previous = degrees


def test_repeated_frame_cannot_satisfy_acquisition_or_ramp_steering():
    servo = PinInsertionAlignment()
    for at in range(20):
        assert servo.update(sample(1), at / 100.) is None
    assert servo.update(sample(2), .21) is None
    value = servo.update(sample(3), .24)
    for at in range(25, 30):
        assert servo.update(sample(3), at / 100.) == value


def test_pause_resets_turn_and_requires_current_frames_again():
    servo = PinInsertionAlignment()
    for seq in range(1, 25):
        servo.update(sample(seq), seq / 30)
    assert servo.turn_deg_s < 0
    servo.pause()
    assert servo.turn_deg_s == 0
    assert servo.update(sample(25), 1.) is None


def test_pre_pin_must_be_aligned_before_any_insertion_command():
    with pytest.raises(PinAlignmentError, match='ENTRY_NOT_ALIGNED'):
        PinInsertionAlignment().update(sample(1, dx=1.6), 0.)


@pytest.mark.parametrize('changes', [{'dx_mm': math.nan}, {'dyaw_deg': math.inf},
    {'marker_target_mode': 'marker_charge_creep'}, {'valid': False}, {'dx_mm': 3.01}, {'dyaw_deg': 2.01}])
def test_invalid_or_outside_corridor_pose_is_not_motion_evidence(changes):
    value = sample(1)
    value.update(changes)
    with pytest.raises(PinAlignmentError):
        validated_errors(value)


def test_persistent_divergence_stops_without_accumulating_a_stronger_push():
    servo = PinInsertionAlignment()
    for seq in range(1, 20):
        servo.update(sample(seq, dx=0., yaw=0.), seq / 30.)
    with pytest.raises(PinAlignmentError, match='DIVERGING'):
        for seq in range(20, 120):
            servo.update(sample(seq, dx=1.2, yaw=.9), seq / 30.)


def test_target_errors_keep_taught_x_angle_beyond_original_z_and_wrap_angle():
    target = dict(x_m=.017, z_m=.15, yaw_deg=179.)
    result = alignment_fields(target, dict(x_m=.0177, z_m=.13, yaw_deg=-180.))
    assert result['dx_mm'] == pytest.approx(.7)
    assert result['dyaw_deg'] == pytest.approx(1.)
    assert endpoint_aligned(sample(1, dx=.7, yaw=.9))
    assert not endpoint_aligned(sample(1, dx=1.6, yaw=.9))


def test_four_has_separate_goal_without_copying_three(tmp_path):
    three = target_path(tmp_path, dock_mode='marker_charge_creep')
    three.write_text('{}', encoding='utf-8')
    four = target_path(tmp_path, dock_mode='marker_pin_insert')
    assert four.parent.name == '04_marker_guided_pin_insertion'
    assert four != three and not four.exists()
    assert three.read_text(encoding='utf-8') == '{}'


@pytest.mark.parametrize('mode', ['marker_charge_creep', 'marker_pin_insert'])
def test_auto_and_sql_modes_persist_and_select_independently(monkeypatch, mode):
    monkeypatch.setenv('SEER_DOCK_CHARGE_DOCK_MODE', mode)
    assert AutoChargeConfig.from_env().dock_charge_mode == mode
    assert _normalize_auto_charge_settings({'dock_charge_mode': mode})['dock_charge_mode'] == mode
    cfg = SqlBridgeConfig.from_mapping({'server': 'localhost', 'camera_dock_mode': mode})
    assert cfg.persisted()['camera_dock_mode'] == mode
    sent = []
    def instant(action_type, parameters, **kw):
        sent.append(parameters)
        return {'actions': [{'actionId': 'sql-four'}]}
    web = SimpleNamespace(_specs={'amr': SimpleNamespace(manufacturer='seer')},
        _seer_sql_bridge=SimpleNamespace(config=cfg),
        _seer_vda_traces={'amr': SimpleNamespace(factory=SimpleNamespace(instant_action=instant))},
        _seer_vda_senders={'amr': SimpleNamespace(send_exact=lambda *a: (True, 'sent'), local_sender=None)})
    assert _sql_bridge_send_dock(web, 'amr')[0]
    assert sent == [{'dock_mode': mode, 'approach_from_landmark': True,'sql_move_handoff':True}]


class PinChassis(Chassis):
    def __init__(self, **kwargs):
        self.dx, self.marker_yaw = .8, .4
        super().__init__(speed=.02, **kwargs)

    def publish_frame(self):
        if getattr(self, '_mode3_dz_sample', {}).get('marker_target_mode') != 'marker_pin_insert':
            begin_mode3_dz_producer(self, action_id='dock', producer_id='camera', target=self.target,
                                    marker_target_mode='marker_pin_insert')
        publish_mode3_dz_frame(self, action_id='dock', producer_id='camera', target=self.target,
            measurement={'x_m': self.dx / 1000, 'y_m': 0., 'z_m': .12 + self.dz / 1000,
                         'yaw_deg': self.marker_yaw, 'angle_reliable': True},
            detection=self.detection, frame_shape=(240, 320, 3))

    async def drive_native(self, **kwargs):
        turn = math.degrees(kwargs['w_rad_s'])
        # A declared existing steering polarity model: observations follow
        # the small command. This does not claim hardware motor calibration.
        self.dx += 1.5 * turn * .10
        self.marker_yaw += turn * .10
        return await super().drive_native(**kwargs)

    async def run(self):
        end = time.monotonic() + 4.5
        frames = asyncio.create_task(self.frames())
        try:
            return await continuous.run_continuous_contact(self, action_id='dock', baseline_seq=0,
                target_dz_mm=self.goal, speed_mps=self.speed, reference_yaw_rad=0.,
                remaining=lambda: end - time.monotonic(), check_do2=self.check_do2,
                diagnostics=self.diagnostics, publish=lambda *a: None, align_to_marker=True,
                timeout_error=lambda: RuntimeError('CONTACT_PUSH_TIMEOUT: test'))
        finally:
            frames.cancel()
            try:
                await frames
            except asyncio.CancelledError:
                pass


@pytest.mark.asyncio
async def test_mode4_continuous_insertion_corrects_x_yaw_without_stopping_at_charging():
    robot = PinChassis()
    result = await robot.run()
    commands = [e[2] for e in robot.events if e[0] == 'forward']
    assert result['dz_mm'] <= robot.goal
    assert commands and all(c['vx_mps'] == .005 and c['vy_mps'] == 0. for c in commands)
    assert all(-.2 <= math.degrees(c['w_rad_s']) < 0. for c in commands)
    assert abs(robot.dx) < .8 and abs(robot.marker_yaw) < .4
    kinds = [e[0] for e in robot.events]
    assert kinds.count('stop') == 1 and kinds.index('charging_true') < kinds.index('stop')
    assert robot.diagnostics['pin_alignment_version'] == 'PIN_INSERT_V24'
    assert robot.diagnostics['charging_transition_kept_stream']


@pytest.mark.asyncio
async def test_mode3_still_uses_twenty_mm_speed_with_no_camera_turn_servo():
    robot = Chassis()
    await robot.run()
    assert not robot.diagnostics.get('pin_alignment_enabled')
    assert all(e[2]['vx_mps'] == .02 and e[2]['w_rad_s'] == 0. for e in robot.events if e[0] == 'forward')


@pytest.mark.asyncio
async def test_mode4_at_depth_but_misaligned_stays_stopped_and_never_pushes_beyond_goal():
    robot = PinChassis()
    robot.dz, robot.dx = -20., 1.7
    robot.publish_frame()
    with pytest.raises(PinAlignmentError, match='ENDPOINT_MISALIGNED'):
        await robot.run()
    assert robot.count == 0 and robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_mode4_emergency_keeps_existing_immediate_stop():
    robot = PinChassis(mode='emergency')
    with pytest.raises(RuntimeError, match='SAFETY_STOP'):
        await robot.run()
    assert robot.count == 2 and robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_auto_charge_passes_saved_mode4_to_shared_docking_flow(monkeypatch):
    from test_cp_auto_charge_policy import setup
    client, service, _ = setup(monkeypatch)
    client._vda_node = 'LM7'
    service.config = replace(service.config, dock_charge_mode='marker_pin_insert')
    service._ensure_charger_automatic = AsyncMock()
    service._robot_stopped = lambda: True
    service._at_charge_cp = lambda: False
    monkeypatch.setattr('seer_client.vda_position.location', lambda c: object())
    runner = AsyncMock()
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    await service._auto_dock_charge_sequence()
    assert runner.await_count == 1
    assert runner.await_args.kwargs['dock_mode'] == 'marker_pin_insert'


def test_mode4_camera_forms_and_action_forwarding(ui, monkeypatch):
    from web import render
    from seer_client.webui import _render_seer_auto_charge_page
    from test_post_charge_speed_ui_v13 import Handler
    app, web = ui
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert page.response[0] == 200
    assert page.response[1].count('value="marker_pin_insert"') >= 3  # teach, preview, LIVE
    assert '4번 · 핀 삽입 보정' in page.response[1]
    assert 'name="dock_charge_mode"' in _render_seer_auto_charge_page(web, render, {})
    calls = []
    monkeypatch.setattr(web, '_post_action', lambda handler, key, form: calls.append(form))
    handler = Handler('/seer/docking/action')
    web._dispatch_post(handler, {'robot': 'seer:R1', 'action_type': 'seerCameraDock',
        'dock_mode': 'marker_pin_insert', 'confirm': 'on', 'post_charge_target_dz_mm': '-20',
        'post_charge_push_speed_mmps': '4.5'})
    assert len(calls) == 1
    assert calls[0]['dock_mode'] == 'marker_pin_insert'
    assert calls[0]['post_charge_target_dz_mm'] == -20.
    assert calls[0]['post_charge_push_speed_mps'] == .0045


@pytest.mark.asyncio
@pytest.mark.parametrize('position,navigate', [('LM8', True), ('LM7', False)])
async def test_sql_mode4_actual_handler_approaches_then_passes_and_guides_insertion(monkeypatch, position, navigate):
    from test_cp_auto_charge_policy import setup
    from test_sql_dock_landmark_v9 import adapter_for, action_for, sql_payload
    from test_camera_dz_charge_push_v14 import (install_native_contact_stream,
        assert_uninterrupted_native_stream, refresh_fake_charging_status, TARGET, publish)
    from seer_client.marker_charge_observer import stop_mode3_dz_observer
    client, manager, charger = setup(monkeypatch, enabled=False, manual=True)
    manager.config = replace(manager.config, dock_charge_landmark='LM7')
    manager.start = lambda: None
    client._station, client._vda_node = 'LM7', position
    client._map_nodes['LM7'] = (3., 2., 0.)
    client.read_imu_heading_rad = AsyncMock(return_value=0.)
    client._charging_status_seq = client._charging_last_true_seq = 0
    client.wait_navigation_terminal = AsyncMock(return_value={'task_status': 4, 'target_id': 'LM7'})
    events = []
    async def goto(name):
        events.append('navigate')
        client._station = client._vda_node = name
    client.navigation.goto_station = goto
    optical = SimpleNamespace(dz=-18.8, valid=True, positive_count=0)
    commands = install_native_contact_stream(client, optical, speed=.005, charging_after=3)
    async def camera(vehicle, **kw):
        assert kw['marker_target_mode'] == 'marker_pin_insert'
        if kw.get('live'):
            events.append('camera')
            return SimpleNamespace(success=True)
        begin_mode3_dz_producer(client, action_id=kw['action_id'], producer_id='mode4-sql',
                                target=TARGET, marker_target_mode='marker_pin_insert')
        while True:
            publish(client, optical, action=kw['action_id'])
            refresh_fake_charging_status(client)
            await asyncio.sleep(.01)
    monkeypatch.setattr('seer_client.docking_action.run_camera_docking', camera)
    adapter = adapter_for(client)
    payload = sql_payload()
    next(p for p in payload['actionParameters'] if p['key'] == 'dock_mode')['value'] = 'marker_pin_insert'
    try:
        result = await adapter._action_registry.execute(action_for(payload), adapter)
        assert result.status.value == 'FINISHED', result.description
        assert events == (['navigate'] if navigate else []) + ['camera']
        assert client._dock_charge_status['dock_mode'] == 'marker_pin_insert'
        assert client._dock_charge_status['pin_alignment_enabled']
        assert_uninterrupted_native_stream(commands, speed=.005)
        assert optical.dz <= -19.5 and charger.manual
    finally:
        await stop_mode3_dz_observer(client)


def test_four_first_alignment_proposals_are_identical_to_three():
    from seer_client.marker_creep import propose
    target = dict(x_m=.017, z_m=.15, yaw_deg=-2.7)
    for dz in [.001, .004, .006, .012, .030, .1, .3]:
        for dx in [-.002, 0., .002]:
            for dyaw in [-1.7, 0., 1.7]:
                pose = dict(x_m=target['x_m'] + dx, z_m=target['z_m'] + dz,
                            yaw_deg=target['yaw_deg'] + dyaw, angle_reliable=True)
                assert propose(target, pose, marker_target_mode='marker_pin_insert') == propose(
                    target, pose, marker_target_mode='marker_charge_creep')


def test_sql_mode_four_survives_launcher_save_reload_and_bridge_reconstruction(tmp_path):
    from seer_client.launch_config import save_launch_config, load_launch_config
    path = tmp_path / 'launch.json'
    save_launch_config(path, sql={'camera_dock_mode': 'marker_pin_insert'})
    saved = load_launch_config(path)
    assert saved['sql']['camera_dock_mode'] == 'marker_pin_insert'
    reconstructed = SqlBridgeConfig.from_mapping(saved['sql'])
    assert reconstructed.camera_dock_mode == 'marker_pin_insert'


def test_fleet_mode_four_roundtrips_and_reaches_adapter_cli(tmp_path, monkeypatch):
    from seer_client.fleet import SeerRobotConfig, save_seer_fleet, load_seer_fleet
    from test_post_charge_dz_ui_v14 import SeerFleetWebUiApplication
    robot = SeerRobotConfig(serial='R4', simulator=True, auto_start=False, dock_charge_mode='marker_pin_insert')
    path = tmp_path / 'robots.toml'
    save_seer_fleet(path, (robot,))
    assert load_seer_fleet(path)[0].dock_charge_mode == 'marker_pin_insert'
