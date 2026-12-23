import csv
from pathlib import Path
import time
from types import SimpleNamespace
from urllib.parse import urlencode

import numpy as np
import pytest

from seer_client.final_marker_pose import (
    MarkerPoseWindow, collect_at_alignment_stop, frame_errors, write_report,
)
from seer_docking.camera_source import RealSenseCameraSource, RotatedCameraSource
from test_daily_logs_v60 import RecordingHandler, web_ui


TARGET = dict(x_m=.020, z_m=.125, yaw_deg=179.8, x_tolerance_m=.0015,
              z_tolerance_m=.001, yaw_tolerance_deg=1.)


def frame(dx, theta, *, reliable=True):
    return frame_errors(TARGET, dict(x_m=TARGET['x_m'] + dx/1000., z_m=.105,
                                    yaw_deg=TARGET['yaw_deg']+theta, angle_reliable=reliable))


def test_final_pose_uses_median_and_records_an_isolated_spike():
    window = MarkerPoseWindow()
    for index in range(10):
        window.add(index*.04, frame(9., 11.) if index == 7 else frame(.4+(index%2)*.1, .5))
    report = window.report('marker_charge_creep')
    assert report['quality'] == 'STABLE'
    assert report['dx_mm'] == .45 and report['dyaw_deg'] == .5 and report['dz_mm'] == -20.
    assert report['dx_mm_trimmed_span'] == .1
    assert report['dx_mm_raw_max_minus_min'] == 8.6


def test_oscillation_or_rejected_frames_are_not_reported_as_certain():
    window = MarkerPoseWindow()
    for index in range(12):
        window.add(index*.04, frame(-2., -3.) if index%2 else frame(2., 3.))
    report = window.report('marker_charge_creep')
    assert report['quality'] == 'UNSTABLE'
    assert 'dx_mm' not in report and report['dyaw_deg_trimmed_span'] == 6.

    window.frames.clear()
    for index in range(12):
        window.add(index*.04, frame(.2, .1, reliable=index < 8))
    report = window.report('marker')
    assert report['reason'] == 'TOO_MANY_REJECTED_PNP_FRAMES' and 'dyaw_deg' not in report


@pytest.mark.parametrize('angles,expected', [
    ([.16, .18, .17, .19, .16, .18, .29, .17, .18], 'STABLE'),
    ([.2004] * 9, 'OUT_OF_TOLERANCE'),
    ([-.17, .19] * 5, 'UNSTABLE'),
])
def test_tight_completion_checks_stationary_median_before_rounding(angles, expected):
    target = dict(TARGET, yaw_tolerance_deg=.2)
    window = MarkerPoseWindow()
    for index, angle in enumerate(angles):
        window.add(index * .035, frame_errors(target, dict(
            x_m=target['x_m'] + .00025, z_m=target['z_m'] + .0008,
            yaw_deg=target['yaw_deg'] + angle, angle_reliable=True)))
    report = window.report('marker', require_alignment=True)
    assert report['quality'] == expected
    assert ('dyaw_deg' in report) == (expected == 'STABLE')


@pytest.mark.asyncio
async def test_only_fresh_alignment_frames_are_used_for_the_single_result_row(tmp_path):
    stop_at = time.monotonic() - .001
    vehicle = SimpleNamespace(_marker_pose_velocity_at=time.monotonic(), _vx=0., _vy=0., _w=0., _speed=0.,
                              _charging=False)
    polls = 0
    frame_number = -1

    def poll_pose():
        nonlocal polls, frame_number
        polls += 1
        now = time.monotonic()
        vehicle._marker_pose_velocity_at = now
        if polls == 1:
            return stop_at-.1, frame(100.,100.)
        next_number = int((now-stop_at)/.032)
        if next_number <= frame_number:
            return None
        frame_number = next_number
        return now, frame(.38, -.43)

    report = await collect_at_alignment_stop(vehicle, 'marker_charge_creep', sample=poll_pose,
        can_measure=lambda: True, stop_at=stop_at, duration_s=.75)
    write_report(tmp_path, report)
    with (tmp_path/'final_pose.csv').open(encoding='utf-8-sig', newline='') as stream:
        alignment, = csv.DictReader(stream)
    assert alignment['stage'] == 'CAMERA_ALIGNMENT_STOP' and alignment['quality'] == 'STABLE'
    assert alignment['window_source'] == 'AFTER_ALIGNMENT_STOP'
    assert alignment['dx_mm'] == '0.38' and alignment['dyaw_deg'] == '-0.43'
    assert alignment['dx_mm_raw_max_minus_min'] == '0.0'


@pytest.mark.asyncio
async def test_alignment_capture_rechecks_actual_stop_after_each_camera_read():
    stop_at = time.monotonic() - .001
    vehicle = SimpleNamespace(_marker_pose_velocity_at=time.monotonic(), _vx=0., _vy=0., _w=0., _speed=0.)

    def moving_pose():
        vehicle._vx = .02
        return time.monotonic(), frame(.25, .3)

    report = await collect_at_alignment_stop(vehicle, 'marker_charge_creep', sample=moving_pose,
        can_measure=lambda: True, stop_at=stop_at, duration_s=.3)
    assert report['reason'] == 'STOP_OR_SAFETY_STATE_CHANGED' and 'dx_mm' not in report


def test_realsense_color_poll_skips_duplicate_and_uses_same_rotation():
    fake = RealSenseCameraSource.__new__(RealSenseCameraSource)
    fake.camera_matrix = np.eye(3)
    fake.distortion = np.zeros(5)
    fake.color_format = 'rgb8'
    fake._last_color_frame_number = 10
    data = np.array([[[1,2,3],[4,5,6]]], dtype=np.uint8)

    def frames(number):
        color = SimpleNamespace(get_frame_number=lambda: number, get_data=lambda: data)
        return SimpleNamespace(get_color_frame=lambda: color)

    pending = iter((None, frames(10), frames(11)))
    fake._pipeline = SimpleNamespace(poll_for_frames=lambda: next(pending))
    rotated = RotatedCameraSource(fake, width=2, height=1, rotation_deg=180)
    assert rotated.poll_color_frame() is None
    assert rotated.poll_color_frame() is None
    fresh = rotated.poll_color_frame()
    np.testing.assert_array_equal(fresh.color_bgr, [[[6,5,4],[3,2,1]]])


def test_webui_exposes_final_pose_csv_for_existing_session(web_ui):
    _, web = web_ui
    runtime_dir = Path(web._seer_member_bindings['seer:R1']['runtime_dir'])
    name = '20261201-091000_marker_live_1234abcdef12'
    session = runtime_dir/'seer-docking-recordings'/'2026-12-01'/name
    session.mkdir(parents=True)
    write_report(session, MarkerPoseWindow().report('marker_charge_creep'))
    handler = RecordingHandler('/seer/docking/recordings.json?'+urlencode(dict(robot='seer:R1')))
    web._dispatch_get(handler)
    assert handler.response[1]['entries'][0]['final_pose_exists']
    handler = RecordingHandler('/seer/docking/recording/file?'+urlencode(
        dict(robot='seer:R1', session=name, name='final_pose.csv')))
    web._dispatch_get(handler)
    assert handler.status == 200 and b'TOO_FEW_FRESH_STRICT_PNP_FRAMES' in handler.wfile.getvalue()
