"""Run the real camera LIVE command loop against an offline optical source."""
import asyncio
import json
import math
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import numpy as np
import pytest


async def _run_near_live(monkeypatch, tmp_path, samples, *, inject_fast_smoother=False,
                         pending_fast=False, fail_near_stop=False, near_stop_delay=.08,
                         target_mode='marker_charge_creep', yaw_tolerance=1., camera_pose_model=None):
    import seer_client.docking_action as runtime

    cfg = json.loads(runtime.default_config_path().read_text(encoding='utf-8'))
    cfg['recording'] = {'enabled': False}
    cfg['camera'].update(type='offline', web_preview_fps=1.)
    cfg['camera']['depth'] = {'enabled': False, 'required_for_live': False}
    cfg.setdefault('pose_fusion', {}).setdefault('imu', {})['enabled'] = False
    cfg['seer'].update(motion_command_hz=10., motion_ack_timeout_s=(.75 if pending_fast else .28),
                       motion_ack_state_confirm_extension_s=(1. if pending_fast else .4))
    config_path = tmp_path / 'config.json'
    config_path.write_text(json.dumps(cfg), encoding='utf-8')
    monkeypatch.setattr(runtime, '_runtime_paths', lambda: (tmp_path / 'status.json', tmp_path / 'preview.jpg'))
    monkeypatch.setattr(runtime, 'load_effective_docking_config', lambda base, **kwargs: (base, None))
    target = dict(x_m=.01, y_m=0., z_m=.12, yaw_deg=0., tag_id=4,
                  x_tolerance_m=.0015, z_tolerance_m=.001, yaw_tolerance_deg=yaw_tolerance,
                  final_approach_speed_mps=.005,
                  marker_dictionary=cfg.get('marker_dictionary', 'DICT_4X4_50'),
                  camera_mount=dict(cfg.get('camera_mount', {})),
                  camera_rotation_deg=cfg['camera'].get('rotation_deg', 0),
                  camera_serial=str(cfg['camera'].get('serial', '') or ''),
                  tag_size_m=cfg['tag_size_m'])
    if camera_pose_model:
        target['camera_pose_model'] = camera_pose_model
    def load_target(path, **kwargs):
        if target_mode == 'marker':
            from seer_client.marker_target import MODE_FOLDERS
            assert path.parent.name == MODE_FOLDERS['marker']
        return target

    monkeypatch.setattr(runtime, 'load_marker_target', load_target)
    monkeypatch.setattr(runtime, '_live_control_preflight', AsyncMock(return_value=({}, {}, '')))
    monkeypatch.setattr(runtime, '_vehicle_safety', lambda *args, **kwargs: (True, 'offline safe'))
    monkeypatch.setattr(runtime, '_camera_display_metrics', lambda *args, **kwargs: {})

    telemetry, commands, lifecycle = [], [], []

    class Recorder:
        def __init__(self, *args, **kwargs):
            pass
        def status_fields(self):
            return {}
        def log_telemetry(self, sample):
            telemetry.append(dict(sample))
        def finish(self, **kwargs):
            lifecycle.append(('finish', kwargs))

    monkeypatch.setattr(runtime, 'DockingSessionRecorder', Recorder)
    monkeypatch.setattr(runtime, '_render_and_write_preview', lambda *args, **kwargs: {
        'completed_monotonic': time.monotonic(), 'duration_ms': 0.})

    class Lease:
        path = tmp_path / 'lease'
        def acquire(self, **kwargs):
            lifecycle.append(('acquire', None))
        def release(self):
            lifecycle.append(('release', None))

    monkeypatch.setattr(runtime.CameraLease, 'for_camera', lambda *args, **kwargs: Lease())

    class Source:
        has_depth = False
        camera_matrix = np.array([[300., 0., 160.], [0., 300., 120.], [0., 0., 1.]])
        distortion = np.zeros(5)
        index = -1
        def read(self):
            time.sleep(.025)
            self.index += 1
            if self.index >= len(samples):
                raise RuntimeError('OFFLINE_FRAMES_EXHAUSTED')
            vehicle._marker_pose_velocity_at = time.monotonic()
            return SimpleNamespace(color_bgr=np.zeros((240, 320, 3), dtype=np.uint8),
                                   depth_m=None, timestamp_s=time.monotonic())
        def close(self):
            lifecycle.append(('close', None))

    source = Source()
    monkeypatch.setattr(runtime, 'create_camera_source', lambda *args, **kwargs: source)

    class Detector:
        def __init__(self, *args, **kwargs):
            lifecycle.append(('border_line_refinement', kwargs['border_line_refinement']))
        def detect(self, frame):
            sample = samples[source.index]
            if sample is None:
                return None
            dx_mm, dz_mm, *yaw = sample
            angle = math.radians(yaw[0]) if yaw else 0.
            c, s = math.cos(angle), math.sin(angle)
            pose = np.array([[c, 0., s, 0.], [0., -1., 0., 0.], [s, 0., -c, 0.], [0., 0., 0., 1.]])
            pose[:3, 3] = [.01 + dx_mm / 1000., 0., .12 + dz_mm / 1000.]
            return runtime.TagDetection(
                tag_id=4, t_camera_marker=pose,
                corners_px=np.array([[100., 60.], [220., 60.], [220., 180.], [100., 180.]]),
                reprojection_error_px=.2, marker_pitch_deg=0., marker_pitch_raw_deg=0.,
                marker_side_px=120., angle_reliable=True)

    monkeypatch.setattr(runtime, 'SquareMarkerPoseDetector', Detector)

    class Control:
        async def drive_native(self, **kwargs):
            commands.append((source.index, dict(kwargs)))
            lifecycle.append(('drive', kwargs.get('vx_mps', 0.)))
            vehicle._vx = kwargs.get('vx_mps', 0.)
            vehicle._w = kwargs.get('w_rad_s', 0.)
            if pending_fast and kwargs.get('vx_mps', 0.) > .001875 + 1e-12:
                lifecycle.append(('fast_pending', source.index))
                try:
                    await asyncio.Event().wait()
                finally:
                    lifecycle.append(('fast_cancelled', source.index))
            await asyncio.sleep(0)
            return {'ret_code': 0}

    vehicle = SimpleNamespace(robot_ip='192.0.2.40', control=Control(), _vx=0., _w=0.,
                              _emergency=False, _blocked=False)

    async def stop(*args, **kwargs):
        if kwargs.get('verify_response'):
            lifecycle.append(('near_stop_begin', source.index))
            await asyncio.sleep(near_stop_delay)
            if fail_near_stop:
                lifecycle.append(('near_stop_failed', source.index))
                return 'stop transport failed: API2000 and zero ACK rejected'
            lifecycle.append(('near_stop_done', source.index))
        lifecycle.append(('stop', source.index))
        vehicle._vx = vehicle._w = 0.
        return 'API 2000 open-loop stop confirmed'

    monkeypatch.setattr(runtime, '_safe_stop', stop)
    if inject_fast_smoother:
        original = runtime.LiveVelocitySmoother

        class FastSmoother(original):
            def apply(self, target_command, dt):
                result = super().apply(target_command, dt)
                if target_command.v > 0.:
                    self.current_v = .005
                    return runtime.VelocityCommand(.005, result.omega)
                return result

        monkeypatch.setattr(runtime, 'LiveVelocitySmoother', FastSmoother)
    result = await asyncio.wait_for(runtime.run_camera_docking(
        vehicle, live=True, dock_mode='marker', marker_target_mode=target_mode,
        action_id='offline-near-live', config_path=config_path, max_runtime_s=5.), 6.)
    return result, commands, telemetry, lifecycle


@pytest.mark.asyncio
@pytest.mark.parametrize('target_mode', ['marker', 'marker_charge_creep'])
async def test_live_ignores_yaw_spikes_but_steers_during_forward_crawl(monkeypatch, tmp_path, target_mode):
    samples = ([(.3, 5.002, -.13)] * 8 + [(.3, 5.002, -.47)] + [(.3, 5.002, -.13)] * 10
               + [(.487, 5.002, -.44)] * 20 + [(.487, 5.002, -.15)] * 12 + [(.487, .89, -.15)] * 25)
    result, commands, _, _ = await _run_near_live(
        monkeypatch, tmp_path, samples, target_mode=target_mode, yaw_tolerance=.2)
    assert result.success, result.message
    early_crawl = [cmd for index, cmd in commands if index < 19 and cmd['vx_mps'] > 0.]
    assert early_crawl and all(cmd['w_rad_s'] == 0. for cmd in early_crawl)
    turns = [cmd for index, cmd in commands if 24 <= index < 39 and cmd['w_rad_s'] > 0.]
    assert turns and all(0. < cmd['vx_mps'] <= .001875 for cmd in turns)
    assert any(cmd['w_rad_s'] == pytest.approx(math.radians(.18 * .44)) for cmd in turns)
    assert commands[-1][1]['vx_mps'] == commands[-1][1]['w_rad_s'] == 0.


@pytest.mark.asyncio
@pytest.mark.parametrize('new_reference', [False, True])
async def test_tight_live_keeps_heading_then_accepts_stable_stationary_median(monkeypatch, tmp_path, new_reference):
    from seer_docking.vision import MARKER_BORDER_POSE_MODEL

    noisy = [(0.5, 8., angle) for angle in (-.34, -.21, -.39, -.24, -.36)] * 7
    stopped = [(0.5, .85, -.12)] * 35
    stopped[9] = (0.5, .85, -.29)
    result, commands, telemetry, lifecycle = await _run_near_live(
        monkeypatch, tmp_path, noisy + stopped, yaw_tolerance=.2,
        camera_pose_model=MARKER_BORDER_POSE_MODEL if new_reference else None)
    assert result.success, result.message
    assert ('border_line_refinement', new_reference) in lifecycle
    assert any(row.get('phase') == 'CAMERA_FINAL_POSE_VERIFY' for row in telemetry)
    assert any(cmd['vx_mps'] > 0 for _, cmd in commands)
    assert all(cmd['w_rad_s'] == 0. for _, cmd in commands)
    assert 'dYaw=-0.120deg' in result.message


@pytest.mark.asyncio
async def test_tight_live_rejects_sustained_angle_outside_tolerance_at_depth(monkeypatch, tmp_path):
    approach = [(0.3, 6., -.08)] * 15
    stopped = [(0.3, .85, -.28)] * 35
    result, commands, telemetry, _ = await _run_near_live(
        monkeypatch, tmp_path, approach + stopped, yaw_tolerance=.2)
    assert not result.success and 'FINAL_POSE_OUT_OF_TOLERANCE: dyaw_deg' in result.message
    assert any(row.get('phase') == 'CAMERA_FINAL_POSE_VERIFY' for row in telemetry)
    assert all(cmd['w_rad_s'] == 0. for _, cmd in commands)


@pytest.mark.asyncio
@pytest.mark.parametrize('inject_fast_smoother', [False, True])
@pytest.mark.parametrize('target_mode', ['marker', 'marker_charge_creep'])
async def test_near_live_final_alignment_never_transmits_above_crawl_and_stops_on_pass(
        monkeypatch, tmp_path, inject_fast_smoother, target_mode):
    # Previously, aligning X inside the final 6mm could release the 5mm/s
    # operator speed after the 1.875mm/s near crawl.
    samples = [(2., 9.)] * 8 + [(0., 5.)] * 8 + [(0., 3.)] * 6 + [(0., 0.)] * 8
    result, commands, telemetry, lifecycle = await _run_near_live(
        monkeypatch, tmp_path, samples, inject_fast_smoother=inject_fast_smoother, target_mode=target_mode)
    assert result.success, result.message
    positive = [command['vx_mps'] for _, command in commands if command['vx_mps'] > 0.]
    assert positive and max(positive) <= .001875 + 1e-12
    assert any(command['vx_mps'] == 0. for _, command in commands)
    assert commands[-1][1]['vx_mps'] == 0.
    assert any(row.get('marker_near_speed_latched') for row in telemetry)
    assert [kind for kind, _ in lifecycle].count('stop') >= 1
    assert [kind for kind, _ in lifecycle][-2:] == ['close', 'release']


@pytest.mark.asyncio
async def test_near_live_latch_survives_missing_frames_and_depth_jitter_reacquisition(monkeypatch, tmp_path):
    # Reacquisition is slightly farther than the latch threshold. The LIVE
    # action must retain its old near cap rather than restart a fast approach.
    samples = [(2., 9.)] * 8 + [None] * 3 + [(0., 14.)] * 8
    for dz in (12., 10., 8., 6., 4., 2., 0.):
        samples.extend([(0., dz)] * 6)
    result, commands, telemetry, lifecycle = await _run_near_live(monkeypatch, tmp_path, samples)
    assert result.success, result.message
    resumed = [command['vx_mps'] for index, command in commands if index >= 11 and command['vx_mps'] > 0.]
    assert resumed and max(resumed) <= .001875 + 1e-12
    assert any(row.get('marker_display_held') for row in telemetry)
    control_rows = [row for row in telemetry if row.get('marker_near_speed_guard_version')]
    first_latched = next(index for index, row in enumerate(control_rows) if row['marker_near_speed_latched'])
    assert all(row['marker_near_speed_latched'] for row in control_rows[first_latched:])
    assert commands[-1][1]['vx_mps'] == 0.


@pytest.mark.asyncio
@pytest.mark.parametrize('fail_near_stop', [False, True])
async def test_pending_fast_command_is_stopped_before_any_near_crawl_resumes(
        monkeypatch, tmp_path, fail_near_stop):
    samples = [(0., 15.)] * 8 + [(0., 13.)] * 6 + [(0., 11.)] * 8
    for dz in (9., 7., 5., 3., 0.):
        samples.extend([(0., dz)] * 6)
    result, commands, telemetry, lifecycle = await _run_near_live(
        monkeypatch, tmp_path, samples, pending_fast=True, fail_near_stop=fail_near_stop)
    events = [kind for kind, _ in lifecycle]
    assert 'fast_pending' in events and 'fast_cancelled' in events
    begin = events.index('near_stop_begin')
    if fail_near_stop:
        assert not result.success and 'near approach stop failed' in result.message
        assert not any(kind == 'drive' and value > 0. for kind, value in lifecycle[begin:])
    else:
        assert result.success, result.message
        done = events.index('near_stop_done')
        assert not any(kind == 'drive' and value > 0. for kind, value in lifecycle[begin:done])
        resumed = [value for kind, value in lifecycle[done:] if kind == 'drive' and value > 0.]
        assert resumed and max(resumed) <= .001875 + 1e-12
        assert commands[-1][1]['vx_mps'] == 0.


@pytest.mark.asyncio
@pytest.mark.parametrize('bad_ack', [None, {}, {'ret_code': None}, {'ret_code': False},
                                     {'ret_code': 1}, {'ret_code': '0'}])
async def test_verified_near_stop_rejects_missing_or_nonzero_ack(bad_ack):
    import seer_client.docking_action as runtime

    vehicle = SimpleNamespace(command_timeout=.25, send_command=AsyncMock(return_value=bad_ack),
                              control=SimpleNamespace(drive_native=AsyncMock(return_value=bad_ack)))
    result = await runtime._safe_stop(vehicle, verify_response=True)
    assert result.startswith('stop transport failed:'), result
    assert vehicle.send_command.await_count == vehicle.control.drive_native.await_count == 1


@pytest.mark.asyncio
async def test_missing_frames_cannot_replace_pending_verified_near_stop_and_hide_failure(monkeypatch, tmp_path):
    samples = ([(0., 15.)] * 8 + [(0., 13.)] * 6 + [(0., 11.)] * 6
               + [None] * 12 + [(0., 9.)] * 20 + [(0., 0.)] * 8)
    result, commands, telemetry, lifecycle = await _run_near_live(
        monkeypatch, tmp_path, samples, pending_fast=True, fail_near_stop=True,
        near_stop_delay=.6)
    assert not result.success and 'near approach stop failed' in result.message
    events = [kind for kind, _ in lifecycle]
    assert events.count('near_stop_begin') == events.count('near_stop_failed') == 1
    begin = events.index('near_stop_begin')
    assert not any(kind == 'drive' and value > 0. for kind, value in lifecycle[begin:])
    # The camera action must finish with its owned stop already drained.
    # A replaced/orphaned stop must not later write another zero after return.
    completed_lifecycle = list(lifecycle)
    await asyncio.sleep(.1)
    assert lifecycle == completed_lifecycle
