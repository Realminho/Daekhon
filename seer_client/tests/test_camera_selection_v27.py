"""Per-mode preview/teaching, refresh persistence, live immutability and handoff."""
import asyncio
import json
import re
import time
from concurrent.futures import ThreadPoolExecutor
from html.parser import HTMLParser
from pathlib import Path
from types import SimpleNamespace

import pytest

from seer_client.camera_mode_selection import (
    LIVE_MODES, FILENAME, PreviewSelection, fresh_age, load_selection, save_selection)
from seer_client.marker_target import MODE_FOLDERS, target_path, load_target
from seer_client.runtime_mailbox import atomic_write_json
from seer_client.docking_action import preview_telemetry_path
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler

MODES = list(MODE_FOLDERS)


class Selects(HTMLParser):
    def __init__(self, html):
        super().__init__(); self.active = None; self.selected = {}; self.feed(html)
    def handle_starttag(self, tag, attributes):
        a = dict(attributes)
        if tag == 'select': self.active = a.get('id')
        if tag == 'option' and self.active and 'selected' in a: self.selected[self.active] = a.get('value')
    def handle_endtag(self, tag):
        if tag == 'select': self.active = None


@pytest.mark.parametrize('mode', MODES)
def test_choice_mailbox_preserves_preview_save_and_independent_live_mode(tmp_path, mode):
    save_selection(tmp_path, robot_ip='amr', live_dock_mode='marker_two_stage')
    watcher = PreviewSelection(tmp_path, robot_ip='amr')
    data = save_selection(tmp_path, robot_ip='amr', preview_target_mode=mode)
    assert watcher.poll() == mode and watcher.poll() is None
    assert load_selection(tmp_path, robot_ip='amr')['live_dock_mode'] == 'marker_two_stage'
    save_selection(tmp_path, robot_ip='amr', live_dock_mode='marker_reapproach')
    assert watcher.poll() is None  # LIVE dropdown cannot switch the preview goal.
    assert load_selection(tmp_path, robot_ip='amr')['preview_revision'] == data['preview_revision']


def test_delayed_preview_start_still_observes_newer_ui_choice(tmp_path):
    first = save_selection(tmp_path, robot_ip='amr', preview_target_mode='marker_charge_creep')
    save_selection(tmp_path, robot_ip='amr', preview_target_mode='marker_reapproach')
    watcher = PreviewSelection(tmp_path, robot_ip='amr', initial_revision=first['preview_revision'])
    assert watcher.poll() == 'marker_reapproach'
    assert PreviewSelection(tmp_path, robot_ip='amr').poll() is None  # Direct SDK mode stays authoritative.


def test_concurrent_partial_settings_do_not_lose_the_other_control(tmp_path):
    with ThreadPoolExecutor(2) as pool:
        a = pool.submit(save_selection, tmp_path, robot_ip='amr', preview_target_mode='marker_two_stage_final')
        b = pool.submit(save_selection, tmp_path, robot_ip='amr', live_dock_mode='marker_reapproach')
        a.result(); b.result()
    data = load_selection(tmp_path, robot_ip='amr')
    assert data['preview_target_mode'] == 'marker_two_stage_final'
    assert data['live_dock_mode'] == 'marker_reapproach'
    with pytest.raises(ValueError): load_selection(tmp_path, robot_ip='other')


@pytest.mark.parametrize('age,ok', [(0, True), (0., True), (.01, True), (1.5, True),
    (None, False), ('', False), (-.1, False), (1.51, False), (float('nan'), False), (float('inf'), False)])
def test_freshness_accepts_zero_without_accepting_invalid_ages(age, ok):
    assert fresh_age(age) is ok


@pytest.mark.parametrize('mode', MODES)
def test_real_ui_selection_endpoint_and_refresh_keep_both_target_controls(ui, mode):
    _, web = ui
    post = Handler('/seer/docking/mode-selection')
    web._dispatch_post(post, dict(csrf_token=web._csrf, robot='seer:R1',
        preview_target_mode=mode, live_dock_mode='marker_two_stage'))
    assert post.response[0] == 200 and post.response[1]['ok']
    for _ in range(2):
        page = Handler('/camera?robot=seer%3AR1&refresh=1')
        web._dispatch_get(page)
        selected = Selects(page.response[1]).selected
        assert selected['dock-preview-target-mode'] == selected['dock-save-target-mode'] == mode
        assert selected['dock-live-mode'] == 'marker_two_stage'


@pytest.mark.parametrize('mode', LIVE_MODES)
def test_action_submission_persists_live_selection_on_next_render(ui, monkeypatch, mode):
    _, web = ui
    sent = []
    monkeypatch.setattr(web, '_post_action', lambda h, k, form: sent.append(form))
    web._dispatch_post(Handler('/seer/docking/action'), dict(robot='seer:R1',
        action_type='seerCameraDock', dock_mode=mode, confirm='on'))
    assert sent and sent[0]['dock_mode'] == mode
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert Selects(page.response[1]).selected['dock-live-mode'] == mode


@pytest.mark.parametrize('mode', MODES)
def test_preview_submission_remembers_mode_and_supplies_safe_replacement_revision(ui, monkeypatch, mode):
    _, web = ui
    sent = []
    monkeypatch.setattr(web, '_post_action', lambda h, k, form: sent.append(form))
    web._dispatch_post(Handler('/seer/docking/action'), dict(robot='seer:R1',
        action_type='seerCameraDockPreview', marker_target_mode=mode))
    assert sent[0]['marker_target_mode'] == mode and sent[0]['replace_preview'] is True
    assert sent[0]['preview_selection_revision']
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert Selects(page.response[1]).selected['dock-preview-target-mode'] == mode


def write_preview(web, mode, *, frame_mode=None, age=0., held=False, revision=None, frame_revision=None):
    binding = web._seer_member_bindings['seer:R1']
    runtime = Path(binding['runtime_dir']); runtime.mkdir(parents=True, exist_ok=True)
    index = MODES.index(mode)
    capture = dict(stable=True, samples=20, x_m=.01 + index*.001, y_m=0., z_m=.2 + index*.01,
        yaw_deg=index*.1, spread_x_mm=.2, spread_z_mm=.3, spread_yaw_deg=.1)
    status = dict(schema=1, status='running', phase='PREVIEW', run_mode='PREVIEW',
        session_id='preview-session', updated_at=time.time()-age, marker_target_mode=mode,
        marker_target_frame_valid=True, tag_display_held=held, marker_target_capture=capture,
        preview_selection_revision=revision)
    atomic_write_json(runtime / 'seer-docking-status.json', status)
    frame = dict(status, marker_target_mode=frame_mode or mode,
                 preview_selection_revision=revision if frame_revision is None else frame_revision)
    atomic_write_json(preview_telemetry_path(runtime / 'seer-docking-preview.jpg'), frame)
    return runtime, binding['vehicle_ip'], capture


def test_ajax_teaching_updates_only_requested_saved_row_and_json(ui):
    _, web = ui
    runtime, ip, _ = write_preview(web, 'marker_charge_creep')
    paths = {mode: target_path(runtime, dock_mode=mode) for mode in ('marker', 'marker_charge_creep')}
    for mode, expected_z in [('marker_charge_creep', '210.00'), ('marker', '200.00')]:
        other = next(other for other in paths if other != mode)
        previous = paths[other].read_bytes() if paths[other].exists() else None
        revision = save_selection(runtime, robot_ip=ip, preview_target_mode=mode)['preview_revision']
        _, _, capture = write_preview(web, mode, revision=revision)
        post = Handler('/seer/docking/marker-target/save')
        post.headers = {'Accept': 'application/json'}
        web._dispatch_post(post, dict(robot='seer:R1', csrf_token=web._csrf,
            reauth_password='safe-fleet-secret-123', marker_target_mode=mode,
            preview_session_id='preview-session', preview_selection_revision=revision))
        code, result = post.response
        assert code == 200 and result['ok'] and result['mode'] == mode, post.response
        assert f'Z={expected_z}mm' in result['saved_text']
        assert paths[mode].parent.name in result['saved_text']
        assert load_target(paths[mode], robot_ip=ip, tag_id=4)['z_m'] == capture['z_m']
        assert (paths[other].read_bytes() if paths[other].exists() else None) == previous
        assert load_selection(runtime, robot_ip=ip)['preview_revision'] == revision
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert re.search(r'id="dock-marker-saved-marker">2번.*Z=200\.00mm', page.response[1])
    assert re.search(r'id="dock-marker-saved-marker_charge_creep">3번.*Z=210\.00mm', page.response[1])


@pytest.mark.parametrize('stale', ['frame', 'request', 'new-selection'])
def test_ajax_save_rejects_stale_revision_even_with_same_mode(ui, stale):
    _, web = ui
    mode = 'marker'
    runtime, ip, _ = write_preview(web, mode)
    prior = save_selection(runtime, robot_ip=ip, preview_target_mode=mode)['preview_revision']
    current = save_selection(runtime, robot_ip=ip, preview_target_mode=mode)['preview_revision']
    write_preview(web, mode, revision=prior if stale == 'new-selection' else current,
                  frame_revision=prior if stale == 'frame' else None)
    post = Handler('/seer/docking/marker-target/save')
    post.headers = {'Accept': 'application/json'}
    web._dispatch_post(post, dict(robot='seer:R1', csrf_token=web._csrf,
        reauth_password='safe-fleet-secret-123', marker_target_mode=mode,
        preview_session_id='preview-session', preview_selection_revision=current if stale == 'frame' else prior))
    assert post.response[0] == 409 and not post.response[1]['ok'], post.response
    assert not target_path(runtime, dock_mode=mode).exists()


@pytest.mark.parametrize('mode', MODES)
def test_real_save_route_writes_only_selected_mode_and_keeps_it_on_refresh(ui, mode):
    _, web = ui
    runtime, ip, capture = write_preview(web, mode)
    post = Handler('/seer/docking/marker-target/save')
    web._dispatch_post(post, dict(robot='seer:R1', csrf_token=web._csrf,
        reauth_password='safe-fleet-secret-123', marker_target_mode=mode))
    assert post.response[0] == 302 and 'msg=' in post.response[1], post.response
    target = load_target(target_path(runtime, dock_mode=mode), robot_ip=ip, tag_id=4)
    assert target['x_m'] == capture['x_m'] and target['z_m'] == capture['z_m']
    assert all(not target_path(runtime, dock_mode=other).exists() for other in MODES if other != mode)
    page = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(page)
    assert Selects(page.response[1]).selected['dock-save-target-mode'] == mode


def test_zero_second_frame_can_be_saved_by_real_handler(ui, monkeypatch):
    _, web = ui
    clock = time.time()
    monkeypatch.setattr(time, 'time', lambda: clock)
    runtime, ip, _ = write_preview(web, 'marker_pin_insert')
    post = Handler('/seer/docking/marker-target/save')
    web._dispatch_post(post, dict(robot='seer:R1', csrf_token=web._csrf,
        reauth_password='safe-fleet-secret-123', marker_target_mode='marker_pin_insert'))
    assert 'msg=' in post.response[1], post.response
    assert target_path(runtime, dock_mode='marker_pin_insert').is_file()


@pytest.mark.parametrize('reason', ['mode-mismatch', 'late-jpeg', 'stale', 'held', 'live'])
def test_save_never_uses_other_mode_old_frame_or_live_target(ui, reason):
    _, web = ui
    runtime, _, _ = write_preview(web, 'marker_charge_creep',
        frame_mode='marker' if reason == 'late-jpeg' else None,
        age=2. if reason == 'stale' else 0., held=reason == 'held')
    if reason == 'live':
        status = json.loads((runtime / 'seer-docking-status.json').read_text(encoding='utf-8'))
        status.update(run_mode='MARKER_LIVE')
        atomic_write_json(runtime / 'seer-docking-status.json', status)
        atomic_write_json(preview_telemetry_path(runtime / 'seer-docking-preview.jpg'), status)
    post = Handler('/seer/docking/marker-target/save')
    mode = 'marker_pin_insert' if reason == 'mode-mismatch' else 'marker_charge_creep'
    web._dispatch_post(post, dict(robot='seer:R1', csrf_token=web._csrf,
        reauth_password='safe-fleet-secret-123', marker_target_mode=mode))
    assert 'err=' in post.response[1], post.response
    assert not target_path(runtime, dock_mode=mode).exists()


@pytest.mark.asyncio
async def test_explicit_preview_restart_awaits_old_camera_cleanup(monkeypatch):
    from test_camera_bridge_handoff_v19 import adapter_for, drain
    from seer_client import docking_action as camera
    adapter = adapter_for(SimpleNamespace(control=object()))
    entered, closing, release, closed = [asyncio.Event() for _ in range(4)]
    async def owner():
        entered.set()
        try: await asyncio.Event().wait()
        finally:
            closing.set(); await release.wait(); closed.set()
            adapter._seer_camera_dock_action_id = ''; adapter._seer_camera_dock_task = None
    old = asyncio.create_task(owner())
    adapter._seer_camera_dock_task = old; adapter._seer_camera_dock_action_id = 'old'
    adapter._seer_camera_dock_live = False; adapter._seer_active_instant_tasks = {}
    await entered.wait()
    async def run(vehicle, **kw):
        assert closed.is_set() and old.done()
        assert kw['marker_target_mode'] == 'marker_reapproach'
        assert kw['preview_selection_revision'] == 'selected-revision'
        return SimpleNamespace(success=True, phase='PREVIEW', message='preview replaced')
    monkeypatch.setattr(camera, 'run_camera_docking', run)
    action = SimpleNamespace(action_id='new', action_type='seerCameraDockPreview', action_parameters=[
        SimpleNamespace(key=k, value=v) for k, v in dict(marker_target_mode='marker_reapproach',
            replace_preview=True, preview_selection_revision='selected-revision').items()])
    pending = asyncio.create_task(adapter._action_registry.execute(action, adapter))
    try:
        await asyncio.wait_for(closing.wait(), .8)
        assert not pending.done()
        release.set()
        result = await pending
        assert result.status.value == 'FINISHED', result.description
    finally:
        await drain(old, release)
        if not pending.done(): pending.cancel(); await asyncio.gather(pending, return_exceptions=True)


@pytest.mark.asyncio
async def test_real_preview_loop_switches_all_six_references_without_reopening_camera(monkeypatch, tmp_path):
    """Exercise actual frame processing, reference reload and capture reset."""
    import numpy as np
    import seer_client.docking_action as runtime
    cfg = json.loads(runtime.default_config_path().read_text(encoding='utf-8'))
    cfg['recording'] = {'enabled': False}
    cfg['camera'].update(type='offline', web_preview_fps=30.)
    cfg['camera']['depth'] = {'enabled': False, 'required_for_live': False}
    cfg.setdefault('pose_fusion', {}).setdefault('imu', {})['enabled'] = False
    config = tmp_path / 'cfg.json'; config.write_text(json.dumps(cfg), encoding='utf-8')
    monkeypatch.setattr(runtime, '_runtime_paths', lambda: (tmp_path/'status.json', tmp_path/'preview.jpg'))
    monkeypatch.setattr(runtime, 'load_effective_docking_config', lambda base, **kw: (base, None))
    monkeypatch.setattr(runtime, '_camera_display_metrics', lambda *a, **kw: {})
    target = dict(x_m=.01, y_m=0., z_m=.12, yaw_deg=0., tag_id=4,
                  x_tolerance_m=.0015, z_tolerance_m=.001, yaw_tolerance_deg=1.)
    def load(path, **kw):
        mode = next(m for m, folder in MODE_FOLDERS.items() if path.parent.name == folder)
        return dict(target, x_m=.01+MODES.index(mode)*.005)
    monkeypatch.setattr(runtime, 'load_marker_target', load)
    lifecycle, frames = [], []
    first = save_selection(tmp_path, robot_ip='192.0.2.40', preview_target_mode=MODES[0])
    class Lease:
        path = tmp_path/'lease'
        def acquire(self, **kw): lifecycle.append('acquire')
        def release(self): lifecycle.append('release')
    monkeypatch.setattr(runtime.CameraLease, 'for_camera', lambda *a, **kw: Lease())
    class Source:
        has_depth = False
        camera_matrix = np.array([[300.,0.,160.],[0.,300.,120.],[0.,0.,1.]])
        distortion = np.zeros(5)
        def read(self):
            time.sleep(.025)
            return SimpleNamespace(color_bgr=np.zeros((240,320,3),dtype=np.uint8),
                                   depth_m=None,timestamp_s=time.monotonic())
        def close(self): lifecycle.append('close')
    monkeypatch.setattr(runtime, 'create_camera_source', lambda *a, **kw: (lifecycle.append('open') or Source()))
    class Detector:
        def __init__(self,*a,**kw): pass
        def reset_tracking(self): pass
        def detect(self,frame):
            pose=np.diag([1.,-1.,-1.,1.]); pose[:3,3]=[.02,0.,.2]
            return runtime.TagDetection(tag_id=4,t_camera_marker=pose,
                corners_px=np.array([[100.,60.],[220.,60.],[220.,180.],[100.,180.]]),
                reprojection_error_px=.2,marker_pitch_deg=0.,marker_pitch_raw_deg=0.,
                marker_side_px=120.,angle_reliable=True)
    monkeypatch.setattr(runtime, 'SquareMarkerPoseDetector', Detector)
    class Recorder:
        def __init__(self,*a,**kw): pass
        def status_fields(self): return {}
        def log_telemetry(self,sample): pass
        def finish(self,**kw): pass
    monkeypatch.setattr(runtime, 'DockingSessionRecorder', Recorder)
    switched = set()
    def render(*a,**kw):
        fields=dict(kw['telemetry']); frames.append(fields)
        mode=fields['marker_target_mode']; capture=fields['marker_target_capture'] or {}
        if capture.get('stable') and mode not in switched and mode!=MODES[-1]:
            switched.add(mode)
            save_selection(tmp_path,robot_ip='192.0.2.40',preview_target_mode=MODES[MODES.index(mode)+1])
        return {'completed_monotonic':time.monotonic(),'duration_ms':0.}
    monkeypatch.setattr(runtime, '_render_and_write_preview', render)
    async def no_motion(**kw): raise AssertionError('PREVIEW must not drive')
    vehicle=SimpleNamespace(robot_ip='192.0.2.40',control=SimpleNamespace(drive_native=no_motion),
                            _emergency=False,_blocked=False)
    await asyncio.wait_for(runtime.run_camera_docking(vehicle,live=False,dock_mode='classic',
        marker_target_mode=MODES[0],preview_selection_revision=first['preview_revision'],
        config_path=config,action_id='offline-preview-selection',max_runtime_s=8.),10.)
    observed=list(dict.fromkeys(f['marker_target_mode'] for f in frames))
    assert observed==MODES
    from seer_docking.vision import MARKER_BORDER_POSE_MODEL
    for fields in frames:
        if fields['marker_target_mode'] in MODES[:2]:
            assert fields['marker_pose_model'] == MARKER_BORDER_POSE_MODEL
            if fields['marker_target_capture']:
                assert fields['marker_target_capture']['camera_pose_model'] == MARKER_BORDER_POSE_MODEL
        else:
            assert fields['marker_pose_model'] == 'SUBPIX'
    for mode in MODES:
        rows=[f for f in frames if f['marker_target_mode']==mode]
        assert rows[0]['marker_target_saved']['x_m']==pytest.approx(.01+MODES.index(mode)*.005)
        assert not (rows[0]['marker_target_capture'] or {}).get('stable')
        assert any((f['marker_target_capture'] or {}).get('stable') for f in rows)
    assert lifecycle==['acquire','open','close','release']


@pytest.mark.asyncio
async def test_live_loop_never_reads_preview_selection_even_when_ui_changes(monkeypatch,tmp_path):
    from test_mode3_near_live_v18 import _run_near_live
    import seer_client.camera_mode_selection as choices
    def forbidden(*a,**kw):
        raise AssertionError('LIVE reference must not follow changing PREVIEW preferences')
    save_selection(tmp_path,robot_ip='192.0.2.40',preview_target_mode='marker_reapproach')
    monkeypatch.setattr(choices,'load_selection',forbidden)
    result, commands, _, _ = await _run_near_live(monkeypatch,tmp_path,[(0.,5.)]*8+[(0.,0.)]*10)
    assert result.success, result.message
    assert commands and commands[-1][1]['vx_mps']==0.
