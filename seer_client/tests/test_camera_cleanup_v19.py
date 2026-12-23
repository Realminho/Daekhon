"""Camera ownership survives cancelled blocking workers; fake devices only."""
import asyncio
import errno
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import numpy as np
import pytest


class _ThreadPhase:
    def __init__(self, name, events, *, blocked=False):
        self.name = name
        self.events = events
        self.entered = threading.Event()
        self.released = threading.Event()
        self.finished = threading.Event()
        if not blocked:
            self.released.set()

    def wait(self):
        self.events.append(self.name + '_begin')
        self.entered.set()
        try:
            if not self.released.wait(3.):
                raise AssertionError('offline test gate timed out: ' + self.name)
        finally:
            self.events.append(self.name + '_end')
            self.finished.set()


async def _entered(phase):
    deadline = asyncio.get_running_loop().time() + 2.
    while not phase.entered.is_set():
        if asyncio.get_running_loop().time() >= deadline:
            pytest.fail('camera phase did not start: ' + phase.name)
        await asyncio.sleep(.005)


async def _cancel_twice(task):
    task.cancel()
    await asyncio.sleep(.025)
    task.cancel()
    await asyncio.sleep(.025)


async def _drain_test_task(case):
    # Always release fake thread gates, including when an assertion fails.
    # No test may leave an executor worker behind in the next test.
    for phase in case.phases.values():
        phase.released.set()
    if not case.task.done():
        case.task.cancel()
    try:
        await asyncio.wait_for(asyncio.shield(case.task), 2.)
    except (asyncio.CancelledError, Exception):
        pass


def _start_camera_case(monkeypatch, tmp_path, *, blocked='', open_error=False,
                       read_returns_frame=False, finish_error=False, close_error=False,
                       live=False, recording_enabled=False):
    import seer_client.docking_action as runtime
    import seer_client.camera_sessions as sessions

    # A deliberately failed physical close must retain its in-process owner.
    # Isolate that registry so this test cannot poison later camera tests.
    session_registry = {}
    monkeypatch.setattr(sessions, '_SESSIONS', session_registry)

    cfg = json.loads(runtime.default_config_path().read_text(encoding='utf-8'))
    cfg['recording'] = {'enabled': recording_enabled}
    cfg['camera'].update(type='offline', web_preview_fps=1.,
                         serial='offline-cleanup-' + tmp_path.name)
    cfg['camera']['depth'] = {'enabled': False, 'required_for_live': False}
    cfg.setdefault('pose_fusion', {}).setdefault('imu', {})['enabled'] = False
    cfg.setdefault('pose_fusion', {}).setdefault('lidar', {})['enabled'] = False
    config_path = tmp_path / 'config.json'
    config_path.write_text(json.dumps(cfg), encoding='utf-8')
    monkeypatch.setattr(runtime, '_runtime_paths', lambda: (tmp_path / 'status.json', tmp_path / 'preview.jpg'))
    monkeypatch.setattr(runtime, 'load_effective_docking_config', lambda base, **kwargs: (base, None))
    target = dict(x_m=.01, y_m=0., z_m=.12, yaw_deg=0., tag_id=4,
                  x_tolerance_m=.0015, z_tolerance_m=.001, yaw_tolerance_deg=1.,
                  marker_dictionary=cfg.get('marker_dictionary', 'DICT_4X4_50'),
                  camera_mount=dict(cfg.get('camera_mount', {})),
                  camera_rotation_deg=cfg['camera'].get('rotation_deg', 0),
                  camera_serial=str(cfg['camera'].get('serial', '') or ''),
                  tag_size_m=cfg['tag_size_m'])
    monkeypatch.setattr(runtime, 'load_marker_target', lambda *args, **kwargs: target)
    preflight = AsyncMock(return_value=({}, {}, ''))
    stop = AsyncMock(return_value='API 2000 open-loop stop confirmed')
    monkeypatch.setattr(runtime, '_live_control_preflight', preflight)
    monkeypatch.setattr(runtime, '_safe_stop', stop)
    events = []
    phases = {name: _ThreadPhase(name, events, blocked=name == blocked)
              for name in ('open', 'read', 'finish', 'close')}
    counts = dict(open=0, read=0, finish=0, close=0, release=0, detect=0, recorder=0)

    class Recorder:
        def __init__(self, *args, **kwargs):
            counts['recorder'] += 1
            self.serial = counts['recorder']
        def status_fields(self):
            return {'offline_recorder_serial': self.serial}
        def log_telemetry(self, sample):
            pass
        def finish(self, **kwargs):
            counts['finish'] += 1
            phases['finish'].wait()
            if finish_error:
                raise RuntimeError('OFFLINE_RECORDER_FAILED')

    class Lease:
        path = tmp_path / 'lease'
        def acquire(self, **kwargs):
            events.append('acquire')
        def release(self):
            counts['release'] += 1
            events.append('release')

    class Source:
        has_depth = False
        camera_matrix = np.array([[300., 0., 160.], [0., 300., 120.], [0., 0., 1.]])
        distortion = np.zeros(5)
        def read(self):
            counts['read'] += 1
            phases['read'].wait()
            if read_returns_frame:
                return SimpleNamespace(color_bgr=np.zeros((240, 320, 3), dtype=np.uint8),
                                       depth_m=None, timestamp_s=time.monotonic())
            raise RuntimeError('OFFLINE_READ_ENDED')
        def close(self):
            counts['close'] += 1
            # Closing a source while its read worker is still alive can make
            # RealSense retain the physical device even after lease removal.
            assert not phases['read'].entered.is_set() or phases['read'].finished.is_set()
            phases['close'].wait()
            if close_error:
                raise RuntimeError('OFFLINE_CLOSE_FAILED')

    source = Source()

    def open_source(*args, **kwargs):
        counts['open'] += 1
        phases['open'].wait()
        if open_error:
            raise RuntimeError('OFFLINE_OPEN_FAILED')
        events.append('source_returned')
        return source

    class Detector:
        def __init__(self, *args, **kwargs):
            pass
        def detect(self, frame):
            counts['detect'] += 1
            return None

    if not recording_enabled:
        monkeypatch.setattr(runtime, 'DockingSessionRecorder', Recorder)
    monkeypatch.setattr(runtime.CameraLease, 'for_camera', lambda *args, **kwargs: Lease())
    monkeypatch.setattr(runtime, 'create_camera_source', open_source)
    monkeypatch.setattr(runtime, 'SquareMarkerPoseDetector', Detector)
    monkeypatch.setattr(runtime, '_render_and_write_preview', lambda *args, **kwargs: {})
    vehicle = SimpleNamespace(robot_ip='192.0.2.40', control=SimpleNamespace(drive_native=AsyncMock()))
    task = asyncio.create_task(runtime.run_camera_docking(
        vehicle, live=live, dock_mode='marker', marker_target_mode='marker_charge_creep',
        postdock_monitor=not live, action_id='offline-camera-cleanup', config_path=config_path))
    return SimpleNamespace(task=task, phases=phases, events=events, counts=counts,
                           vehicle=vehicle, preflight=preflight, stop=stop,
                           session_registry=session_registry, status_path=tmp_path / 'status.json',
                           preview_path=tmp_path / 'preview.jpg', config_path=config_path,
                           target=target, runtime=runtime)


def _assert_passive_and_released(case, *, opened=True):
    assert case.counts['release'] == 1
    assert case.counts['close'] == int(opened)
    if opened:
        assert case.events.index('close_end') < case.events.index('release')
    assert not case.preflight.await_count and not case.stop.await_count
    assert not case.vehicle.control.drive_native.await_count
    assert not case.session_registry


@pytest.mark.asyncio
@pytest.mark.parametrize('open_error', [False, True])
async def test_cancelled_open_is_drained_before_lease_release_even_after_second_cancel(
        monkeypatch, tmp_path, open_error):
    case = _start_camera_case(monkeypatch, tmp_path, blocked='open', open_error=open_error)
    try:
        await _entered(case.phases['open'])
        await _cancel_twice(case.task)
        assert not case.task.done()
        assert case.counts['close'] == case.counts['release'] == 0
        case.phases['open'].released.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(asyncio.shield(case.task), 2.)
        _assert_passive_and_released(case, opened=not open_error)
        assert case.events.index('open_end') < case.events.index('release')
        assert not case.counts['read']
        snapshot = list(case.events)
        await asyncio.sleep(.025)
        assert case.events == snapshot
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
@pytest.mark.parametrize('read_returns_frame', [False, True])
async def test_cancelled_read_finishes_before_close_and_discards_late_frame(
        monkeypatch, tmp_path, read_returns_frame):
    case = _start_camera_case(monkeypatch, tmp_path, blocked='read', read_returns_frame=read_returns_frame)
    try:
        await _entered(case.phases['read'])
        await _cancel_twice(case.task)
        assert not case.task.done()
        assert case.counts['close'] == case.counts['release'] == 0
        case.phases['read'].released.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(asyncio.shield(case.task), 2.)
        _assert_passive_and_released(case)
        assert case.events.index('read_end') < case.events.index('close_begin')
        assert case.counts['read'] == 1 and not case.counts['detect']
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
async def test_double_cancel_during_recorder_finish_cannot_skip_camera_cleanup(monkeypatch, tmp_path):
    case = _start_camera_case(monkeypatch, tmp_path, blocked='finish')
    try:
        await _entered(case.phases['finish'])
        await _cancel_twice(case.task)
        case.phases['finish'].released.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(asyncio.shield(case.task), 2.)
        _assert_passive_and_released(case)
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
async def test_double_cancel_during_close_keeps_lease_until_real_close_finishes(monkeypatch, tmp_path):
    case = _start_camera_case(monkeypatch, tmp_path, blocked='close')
    try:
        await _entered(case.phases['close'])
        await _cancel_twice(case.task)
        assert not case.task.done()
        assert case.counts['close'] == 1 and case.counts['release'] == 0
        case.phases['close'].released.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(asyncio.shield(case.task), 2.)
        _assert_passive_and_released(case)
        snapshot = list(case.events)
        await asyncio.sleep(.025)
        assert case.events == snapshot
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
async def test_recorder_exception_still_closes_camera_and_releases_ownership(monkeypatch, tmp_path):
    case = _start_camera_case(monkeypatch, tmp_path, finish_error=True)
    try:
        result = await asyncio.wait_for(asyncio.shield(case.task), 2.)
        assert not result.success and 'OFFLINE_READ_ENDED' in result.message
        _assert_passive_and_released(case)
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
@pytest.mark.parametrize('daily_only', [True, False], ids=['fallback', 'both-paths-unavailable'])
async def test_mode3_live_starts_even_if_dated_recording_path_is_too_long(monkeypatch, tmp_path, daily_only):
    original_mkdir = Path.mkdir

    def limited_mkdir(path, *args, **kwargs):
        if (archive in path.parents and path.name.endswith('_marker_live_' + session_id)
                and (not daily_only or path.parent != archive)):
            raise OSError(errno.ENAMETOOLONG, 'recording path too long', str(path))
        return original_mkdir(path, *args, **kwargs)

    session_id = '1234567890ab'
    archive = tmp_path / 'seer-docking-recordings'
    from seer_client import docking_action
    monkeypatch.setattr(docking_action, 'uuid', SimpleNamespace(uuid4=lambda: SimpleNamespace(hex=session_id)))
    monkeypatch.setattr(Path, 'mkdir', limited_mkdir)
    case = _start_camera_case(monkeypatch, tmp_path, live=True, recording_enabled=True)
    try:
        result = await asyncio.wait_for(asyncio.shield(case.task), 2.)
        assert not result.success and 'OFFLINE_READ_ENDED' in result.message
        assert case.counts['open'] == case.counts['close'] == case.counts['release'] == 1
        assert not case.session_registry
        status = json.loads(case.status_path.read_text(encoding='utf-8'))
        assert status['recording_active'] is False
        assert 'recording path too long' in status['recording_error']
        if daily_only:
            assert '기존 위치에 기록' in status['recording_error']
            assert (archive / status['recording_session'] / 'telemetry.csv').is_file()
        else:
            assert '도킹 기록 폴더 생성 실패' in status['recording_error']
        case.vehicle.control.drive_native.assert_not_awaited()
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
async def test_unconfirmed_physical_close_retains_lease_and_session_and_reports_failure(monkeypatch, tmp_path):
    case = _start_camera_case(monkeypatch, tmp_path, close_error=True)
    try:
        with pytest.raises(RuntimeError, match='CAMERA_CLOSE_FAILED.*OFFLINE_CLOSE_FAILED'):
            await asyncio.wait_for(asyncio.shield(case.task), 2.)
        assert case.counts['close'] == 1 and case.counts['release'] == 0
        assert len(case.session_registry) == 1
        owner = next(iter(case.session_registry.values())).owner
        assert owner is not None and owner.task is case.task and not owner.ended
        assert 'OFFLINE_CLOSE_FAILED' in case.status_path.read_text(encoding='utf-8')
        assert not case.preflight.await_count and not case.stop.await_count
        assert not case.vehicle.control.drive_native.await_count
    finally:
        await _drain_test_task(case)


@pytest.mark.asyncio
@pytest.mark.parametrize('request_kind', ['second_live', 'preview', 'live_during_contact'])
async def test_rejected_camera_request_preserves_owner_frame_producer_and_running_observer(
        monkeypatch, tmp_path, request_kind):
    from seer_client.marker_charge_observer import publish_mode3_dz_frame

    case = _start_camera_case(monkeypatch, tmp_path, blocked='read', live=request_kind == 'second_live')
    try:
        await _entered(case.phases['read'])
        if request_kind != 'second_live':
            # This is the same owner alias used by the real passive observer.
            # A refused new request must not cancel it before session admission.
            case.vehicle._mode3_dz_observer_task = case.task
            case.vehicle._mode3_dz_observer_action_id = 'offline-camera-cleanup'
        if request_kind == 'live_during_contact':
            case.vehicle._dock_charge_in_progress = True
            case.vehicle._dock_charge_status = dict(
                state='running', dock_mode='marker_charge_creep', action_id='offline-camera-cleanup')
        producer_id = case.vehicle._mode3_dz_producer_id
        published = publish_mode3_dz_frame(
            case.vehicle, action_id='offline-camera-cleanup', producer_id=producer_id,
            target=case.target,
            measurement=dict(x_m=.01, y_m=0., z_m=.13, yaw_deg=0., angle_reliable=True),
            detection=SimpleNamespace(
                corners_px=[[30., 30.], [90., 30.], [90., 90.], [30., 90.]],
                angle_reliable=True, reprojection_error_px=.2, tag_id=4),
            frame_shape=(240, 320, 3))
        assert published and published['valid']
        original_sample = dict(case.vehicle._mode3_dz_sample)
        case.preview_path.write_bytes(b'EXISTING_OWNER_CAMERA_FRAME')
        original_status = case.status_path.read_bytes()
        old_counts = dict(case.counts)
        old_stop_count = case.stop.await_count
        old_preflight_count = case.preflight.await_count
        if request_kind == 'preview':
            kwargs = dict(live=False, dock_mode='classic', marker_target_mode='marker')
        else:
            kwargs = dict(live=True, dock_mode='marker', marker_target_mode='marker_charge_creep')
        try:
            result = await case.runtime.run_camera_docking(
                case.vehicle, action_id='refused-new-camera', config_path=case.config_path, **kwargs)
        except case.runtime.CameraBusyError as exc:
            assert 'CAMERA_BUSY' in str(exc)
        else:
            assert not result.success and 'CAMERA_BUSY' in result.message
        assert not case.task.done() and not case.task.cancelling()
        assert case.vehicle._mode3_dz_producer_id == producer_id
        assert case.vehicle._mode3_dz_sample == original_sample
        assert case.preview_path.read_bytes() == b'EXISTING_OWNER_CAMERA_FRAME'
        assert case.status_path.read_bytes() == original_status
        assert case.stop.await_count == old_stop_count
        assert case.preflight.await_count == old_preflight_count
        assert not case.vehicle.control.drive_native.await_count
        assert {key: case.counts[key] for key in ('open', 'read', 'close', 'release')} == {
            key: old_counts[key] for key in ('open', 'read', 'close', 'release')}
        if request_kind != 'second_live':
            assert case.vehicle._mode3_dz_observer_task is case.task
    finally:
        await _drain_test_task(case)
