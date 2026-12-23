"""Regression: taught marker LIVE must generate the same persistent recordings as classic LIVE."""
import csv
import json
import time
from pathlib import Path

import numpy as np
import pytest

from seer_client.docking_action import DockingSessionRecorder, _RECORD_CSV_FIELDS


def _make(tmp_path, run_mode="MARKER_LIVE", **recording_config):
    return DockingSessionRecorder(
        tmp_path, session_id="abcdef12345678901234", started_at=time.time(),
        robot_ip="192.0.2.24", action_id="dock-charge-test",
        run_mode=run_mode,
        config={"enabled": True, "live_only": True, "video_fps": 25, **recording_config},
    )


def test_marker_live_starts_recorder_and_logs_errors(tmp_path):
    r = _make(tmp_path)
    assert r.enabled is True
    assert r.status_fields()["recording_active"]
    r.log_telemetry({
        "status": "running", "phase": "MARKER_FORWARD_CREEP",
        "marker_target_saved": {"x_m": -0.001, "z_m": 0.1504, "yaw_deg": 0.93},
        "marker_target_gate": {
            "dx_mm": 1.8, "dz_mm": 12.5, "dyaw_deg": 0.8,
            "x_tolerance_mm": 1.5, "z_tolerance_mm": 1.0,
            "yaw_tolerance_deg": 1.0, "ok": False, "reason": "X/Z/yaw mismatch",
        },
        "marker_cam_x_m": 0.0008, "marker_cam_z_m": 0.1629,
        "marker_axis_yaw_deg": 1.73,
        "marker_tracking_quality": "STRICT_PNP",
        "marker_pnp_rejection_reason": "NONE",
        "marker_safety_gate_reason": "COMMAND_PRESENT",
        "marker_proposal_reason": "FORWARD_CREEP",
        "marker_tracking_frame_valid": True,
        "marker_target_frame_valid": True,
        "target_v_mps": 0.005, "sent_v_mps": 0.005,
        "seer_vx_mps": 0.0,
        "motion_transmitted": True,
    })
    r.finish(status="failed", phase="MARKER_LOST", message="stop")
    assert r.csv_path is not None
    with r.csv_path.open(encoding="utf-8-sig", newline="") as f:
        data = list(csv.DictReader(f))
    assert len(data) == 1
    row = data[0]
    assert row["dock_mode"] == "marker"
    assert row["run_mode"] == "MARKER_LIVE"
    assert row["marker_dx_mm"] == "1.8"
    assert row["marker_dz_mm"] == "12.5"
    assert row["marker_dyaw_deg"] == "0.8"
    assert row["marker_target_z_m"] == "0.1504"
    assert row["marker_target_ok"] == "0"
    assert row["marker_safety_gate_reason"] == "COMMAND_PRESENT"
    assert row["sent_v_mps"] == "0.005"
    assert row["seer_vx_mps"] == "0.0"
    meta = json.loads(r.meta_path.read_text(encoding="utf-8"))
    assert meta["dock_mode"] == "marker"
    assert meta["telemetry_rows"] == 1


def test_marker_live_video_contains_frame(tmp_path):
    r = _make(tmp_path)
    r.submit_frame(np.zeros((120, 240, 3), dtype=np.uint8), {
        "marker_dx_mm": 1.5, "marker_dz_mm": 6.0,
        "marker_dyaw_deg": 0.8, "marker_tracking_quality": "STRICT_PNP",
        "marker_safety_gate_reason": "COMMAND_PRESENT",
        "phase": "MARKER_FORWARD_CREEP", "tag_visible": True,
    })
    r.finish(status="finished", phase="DOCKED", message="ok")
    assert r.video_frames == 1, r.video_error or r.worker_error
    assert r.video_path.stat().st_size > 100


def test_live_only_excludes_preview_but_keeps_classic(tmp_path):
    r = _make(tmp_path, "PREVIEW")
    assert not r.enabled
    classic = _make(tmp_path, "LIVE")
    assert classic.enabled
    classic.finish(status="finished", phase="DOCKED", message="ok")


@pytest.mark.parametrize('config', [{}, {'retain_sessions': 20}], ids=['default', 'legacy-config'])
def test_new_dock_recording_keeps_all_existing_sessions(tmp_path, config):
    existing = []
    for index in range(25):
        session = tmp_path / f'old_live_{index:02d}'
        session.mkdir()
        telemetry = session / 'telemetry.csv'
        telemetry.write_text(f'index\n{index}\n', encoding='utf-8')
        existing.append((telemetry, index))

    recorder = _make(tmp_path, **config)
    recorder.finish(status='finished', phase='DOCKED', message='ok')

    assert len(list(tmp_path.iterdir())) == 26
    assert recorder.meta_path.is_file()
    for telemetry, index in existing:
        assert telemetry.read_text(encoding='utf-8') == f'index\n{index}\n'


def test_marker_reason_columns_present():
    for column in (
        "dock_mode", "marker_dx_mm", "marker_dz_mm", "marker_dyaw_deg",
        "marker_target_x_m", "marker_target_z_m", "marker_target_yaw_deg",
        "marker_pnp_rejection_reason", "marker_proposal_reason",
        "marker_safety_gate_reason", "seer_vx_mps", "sent_v_mps",
        "motion_tx_deferred", "motion_io_pending", "last_motion_error",
    ):
        assert column in _RECORD_CSV_FIELDS
