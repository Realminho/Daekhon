"""Camera-ΔZ sample freshness/ownership tests; no camera or robot is opened."""
import asyncio
import json
import math
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.marker_charge_observer import (
    Mode3DzSampleError, begin_mode3_dz_producer, invalidate_mode3_dz_sample,
    publish_mode3_dz_frame, read_mode3_dz_sample,
    start_mode3_dz_observer, stop_mode3_dz_observer,
)


TARGET = {"x_m": 0.01, "y_m": 0.0, "z_m": 0.120, "yaw_deg": 0.0, "tag_id": 4}


def setup():
    vehicle = SimpleNamespace(control=SimpleNamespace(drive_native=AsyncMock()))
    begin_mode3_dz_producer(vehicle, action_id="dock", producer_id="camera",
                            target=TARGET, marker_target_mode="marker_charge_creep")
    return vehicle


def publish(vehicle, *, measurement=None, detection=None, target=None, age=0.0):
    if measurement is None:
        measurement = {"x_m": 0.02, "y_m": 0.0, "z_m": 0.1005, "yaw_deg": 1.0,
                       "angle_reliable": True, "target_gate": {"ok": False}}
    if detection is None:
        detection = SimpleNamespace(corners_px=[[30, 30], [90, 30], [90, 90], [30, 90]],
                                    angle_reliable=True, reprojection_error_px=2.33, tag_id=4)
    return publish_mode3_dz_frame(vehicle, action_id="dock", producer_id="camera",
                                  target=TARGET if target is None else target,
                                  measurement=measurement, detection=detection,
                                  frame_shape=(240, 320, 3), updated_at_mono=time.monotonic() - age)


def test_current_raw_delta_does_not_require_old_pass_alignment():
    vehicle = setup()
    publish(vehicle)
    result = read_mode3_dz_sample(vehicle, "dock")
    assert result["valid"]
    assert result["dz_mm"] == pytest.approx(-19.5)
    assert result["producer_id"] == "camera"
    assert result["target_identity"]
    assert result["seq"] == 1
    publish(vehicle)
    assert read_mode3_dz_sample(vehicle, "dock")["seq"] == 2
    assert not vehicle.control.drive_native.await_count


@pytest.mark.parametrize("change, reason", [
    ({"display_held": True}, "HELD_DISPLAY_FORBIDDEN"),
    ({"z_m": math.nan}, "PNP_NONFINITE"),
    ({"x_m": math.inf}, "PNP_NONFINITE"),
    ({"angle_reliable": False}, "PNP_ANGLE_UNRELIABLE"),
    ({"z_m": 0.02}, "PNP_DEPTH_INVALID"),
])
def test_invalid_current_frame_replaces_last_valid_frame(change, reason):
    vehicle = setup()
    publish(vehicle)
    measurement = {"x_m": 0.02, "y_m": 0.0, "z_m": 0.1005, "yaw_deg": 1.,
                   "angle_reliable": True, **change}
    publish(vehicle, measurement=measurement)
    with pytest.raises(Mode3DzSampleError, match=reason):
        read_mode3_dz_sample(vehicle, "dock")
    assert vehicle._mode3_dz_sample["dz_mm"] is None


@pytest.mark.parametrize("corners", [
    [], [[30, 30], [90, 30], [30, 90]],
    [[30, 30], [90, 90], [90, 30], [30, 90]],  # crossing polygon
    [[-1, 30], [90, 30], [90, 90], [30, 90]],
    [[30, 30], [90, 30], [90, 30], [30, 90]],
    [[30, 30], [90, 30], [90, math.nan], [30, 90]],
])
def test_four_finite_convex_in_frame_corners_are_required(corners):
    vehicle = setup()
    detection = SimpleNamespace(corners_px=corners, angle_reliable=True,
                                reprojection_error_px=1., tag_id=4)
    publish(vehicle, detection=detection)
    with pytest.raises(Mode3DzSampleError, match="ROI_INVALID"):
        read_mode3_dz_sample(vehicle, "dock")


@pytest.mark.parametrize("reprojection", [3.0001, math.nan, math.inf, -1.])
def test_reprojection_above_three_pixels_is_not_control_evidence(reprojection):
    vehicle = setup()
    detection = SimpleNamespace(corners_px=[[30, 30], [90, 30], [90, 90], [30, 90]],
                                angle_reliable=True, reprojection_error_px=reprojection, tag_id=4)
    publish(vehicle, detection=detection)
    with pytest.raises(Mode3DzSampleError, match="PNP_NONFINITE|PNP_REPROJECTION_REJECTED"):
        read_mode3_dz_sample(vehicle, "dock")


def test_missing_marker_invalidates_held_ui_pose():
    vehicle = setup()
    publish(vehicle)
    publish_mode3_dz_frame(vehicle, action_id="dock", producer_id="camera", target=TARGET,
                           measurement=None, detection=None, frame_shape=(240, 320, 3))
    with pytest.raises(Mode3DzSampleError, match="MARKER_MISSING"):
        read_mode3_dz_sample(vehicle, "dock")


def test_no_disk_or_display_fallback_for_missing_or_stale_sample():
    vehicle = SimpleNamespace(_dock_charge_status={"marker_dz_mm": -20.})
    with pytest.raises(Mode3DzSampleError, match="UNAVAILABLE"):
        read_mode3_dz_sample(vehicle, "dock")
    vehicle = setup()
    publish(vehicle, age=0.6)
    with pytest.raises(Mode3DzSampleError, match="STALE"):
        read_mode3_dz_sample(vehicle, "dock", max_age_s=0.5)


def test_wrong_action_or_producer_can_never_reuse_previous_sample():
    vehicle = setup()
    publish(vehicle)
    with pytest.raises(Mode3DzSampleError, match="WRONG_ACTION"):
        read_mode3_dz_sample(vehicle, "next-dock")
    vehicle._mode3_dz_producer_id = "new-camera"
    with pytest.raises(Mode3DzSampleError, match="WRONG_PRODUCER"):
        read_mode3_dz_sample(vehicle, "dock")


def test_replacement_producer_cannot_be_overwritten_or_invalidated_by_old_finally():
    vehicle = setup()
    begin_mode3_dz_producer(vehicle, action_id="dock", producer_id="new-camera",
                            target=TARGET, marker_target_mode="marker_charge_creep")
    assert publish(vehicle) is None
    invalidate_mode3_dz_sample(vehicle, action_id="dock", producer_id="camera")
    assert vehicle._mode3_dz_sample["producer_id"] == "new-camera"
    assert vehicle._mode3_dz_sample["reason"] == "STARTING"


def test_saved_target_identity_stays_locked_for_the_observer_session():
    vehicle = setup()
    publish(vehicle, target=dict(TARGET, z_m=0.13))
    with pytest.raises(Mode3DzSampleError, match="TARGET_CHANGED_OR_MISSING"):
        read_mode3_dz_sample(vehicle, "dock")


@pytest.mark.asyncio
async def test_observer_is_idempotent_passive_and_cleans_up_on_stop():
    vehicle = setup()
    entered, closed = asyncio.Event(), asyncio.Event()
    calls = []

    async def camera_runner(received, **kwargs):
        assert received is vehicle
        calls.append(kwargs)
        entered.set()
        try:
            await asyncio.Event().wait()
        finally:
            closed.set()

    task = start_mode3_dz_observer(vehicle, "dock", runner=camera_runner)
    assert task is start_mode3_dz_observer(vehicle, "dock", runner=camera_runner)
    with pytest.raises(Mode3DzSampleError, match="OBSERVER_BUSY"):
        start_mode3_dz_observer(vehicle, "other", runner=camera_runner)
    await entered.wait()
    assert calls == [dict(live=False, dock_mode="marker", marker_target_mode="marker_charge_creep",
                          postdock_monitor=True, action_id="dock")]
    await stop_mode3_dz_observer(vehicle, "other")
    assert not task.done()
    await stop_mode3_dz_observer(vehicle)
    assert task.done() and closed.is_set()
    assert vehicle._mode3_dz_observer_task is None
    assert not vehicle.control.drive_native.await_count
    with pytest.raises(Mode3DzSampleError, match="INVALID"):
        read_mode3_dz_sample(vehicle, "dock")


@pytest.mark.asyncio
async def test_failed_observer_invalidates_sample_and_can_restart():
    vehicle = setup()

    async def failing_camera(*args, **kwargs):
        raise RuntimeError("camera failed")

    task = start_mode3_dz_observer(vehicle, "dock", runner=failing_camera)
    with pytest.raises(RuntimeError, match="camera failed"):
        await task
    with pytest.raises(Mode3DzSampleError, match="INVALID"):
        read_mode3_dz_sample(vehicle, "dock")
    replacement = start_mode3_dz_observer(vehicle, "dock", runner=failing_camera)
    assert replacement is not task
    await stop_mode3_dz_observer(vehicle)


@pytest.mark.asyncio
async def test_start_invalidates_last_run_before_background_task_can_execute():
    vehicle = setup()
    publish(vehicle)

    async def camera(*args, **kwargs):
        await asyncio.Event().wait()

    start_mode3_dz_observer(vehicle, "dock", runner=camera)
    with pytest.raises(Mode3DzSampleError, match="INVALID"):
        read_mode3_dz_sample(vehicle, "dock")
    await stop_mode3_dz_observer(vehicle)


@pytest.mark.asyncio
@pytest.mark.parametrize("failure", ["busy", "probe"])
async def test_real_passive_camera_failure_releases_lease_without_motion_or_stop(monkeypatch, tmp_path, failure):
    import seer_client.docking_action as runtime
    cfg = json.loads(runtime.default_config_path().read_text(encoding="utf-8"))
    cfg["recording"] = {"enabled": False}
    config_path = tmp_path / "config.json"
    config_path.write_text(json.dumps(cfg), encoding="utf-8")
    monkeypatch.setattr(runtime, "_runtime_paths", lambda: (tmp_path / "status.json", tmp_path / "preview.jpg"))
    target = dict(TARGET, marker_dictionary=cfg.get("marker_dictionary", "DICT_4X4_50"),
                  camera_mount=dict(cfg.get("camera_mount", {})),
                  camera_rotation_deg=cfg["camera"].get("rotation_deg", 0),
                  camera_serial=str(cfg["camera"].get("serial", "") or ""),
                  tag_size_m=cfg["tag_size_m"], z_tolerance_m=0.001)
    monkeypatch.setattr(runtime, "load_marker_target", lambda *args, **kwargs: target)
    preflight, stop = AsyncMock(), AsyncMock()
    monkeypatch.setattr(runtime, "_live_control_preflight", preflight)
    monkeypatch.setattr(runtime, "_safe_stop", stop)
    released = []

    class Lease:
        path = tmp_path / "lease"
        def acquire(self, **kwargs):
            if failure == "busy":
                raise runtime.CameraBusyError("OTHER_CAMERA_OWNER")
        def release(self):
            released.append(True)

    monkeypatch.setattr(runtime.CameraLease, "for_camera", lambda *args, **kwargs: Lease())
    monkeypatch.setattr(runtime, "probe_realsense_camera_quick",
                        lambda *args, **kwargs: {"ok": False, "code": "NO_CAMERA", "message": "offline"})
    vehicle = SimpleNamespace(robot_ip="192.0.2.40", control=SimpleNamespace(drive_native=AsyncMock()))
    result = await runtime.run_camera_docking(
        vehicle, live=False, dock_mode="marker", marker_target_mode="marker_charge_creep",
        postdock_monitor=True, action_id="dock", config_path=config_path,
    )
    assert not result.success
    assert released == [True]
    assert not preflight.await_count and not stop.await_count
    assert not vehicle.control.drive_native.await_count
    with pytest.raises(Mode3DzSampleError, match="CAMERA_PRODUCER_STOPPED"):
        read_mode3_dz_sample(vehicle, "dock")


@pytest.mark.asyncio
async def test_new_live_waits_for_previous_observer_cleanup_before_preflight(monkeypatch, tmp_path):
    import seer_client.docking_action as runtime
    vehicle = SimpleNamespace(robot_ip="192.0.2.40")
    entered, closed = asyncio.Event(), asyncio.Event()

    async def observer(*args, **kwargs):
        entered.set()
        try:
            await asyncio.Event().wait()
        finally:
            await asyncio.sleep(0)
            closed.set()

    old = start_mode3_dz_observer(vehicle, "old-dock", runner=observer)
    await entered.wait()
    cfg = json.loads(runtime.default_config_path().read_text(encoding="utf-8"))
    cfg["recording"] = {"enabled": False}
    config_path = tmp_path / "config.json"
    config_path.write_text(json.dumps(cfg), encoding="utf-8")
    monkeypatch.setattr(runtime, "_runtime_paths", lambda: (tmp_path / "status.json", tmp_path / "preview.jpg"))

    async def preflight(*args):
        assert closed.is_set() and old.done()
        raise RuntimeError("STOP_BEFORE_HARDWARE")

    monkeypatch.setattr(runtime, "_live_control_preflight", preflight)
    monkeypatch.setattr(runtime, "_safe_stop", AsyncMock(return_value="STOP confirmed"))
    result = await runtime.run_camera_docking(vehicle, live=True, config_path=config_path)
    assert not result.success and "STOP_BEFORE_HARDWARE" in result.message
    assert old.done() and closed.is_set()
    assert vehicle._mode3_dz_observer_expected_target_identity == ""


@pytest.mark.asyncio
@pytest.mark.parametrize("changed", [False, True])
async def test_saved_target_cannot_change_between_live_pass_and_observer_open(monkeypatch, tmp_path, changed):
    import seer_client.docking_action as runtime
    cfg = json.loads(runtime.default_config_path().read_text(encoding="utf-8"))
    cfg["recording"] = {"enabled": False}
    config_path = tmp_path / "config.json"
    config_path.write_text(json.dumps(cfg), encoding="utf-8")
    monkeypatch.setattr(runtime, "_runtime_paths", lambda: (tmp_path / "status.json", tmp_path / "preview.jpg"))
    target = dict(TARGET, marker_dictionary=cfg.get("marker_dictionary", "DICT_4X4_50"),
                  camera_mount=dict(cfg.get("camera_mount", {})),
                  camera_rotation_deg=cfg["camera"].get("rotation_deg", 0),
                  camera_serial=str(cfg["camera"].get("serial", "") or ""),
                  tag_size_m=cfg["tag_size_m"], z_tolerance_m=0.001)
    current_target = dict(target, z_m=0.121) if changed else target
    monkeypatch.setattr(runtime, "load_marker_target", lambda *args, **kwargs: current_target)
    lease_calls = []

    def forbid_real_lease(*args, **kwargs):
        lease_calls.append(True)
        raise RuntimeError("OFFLINE_LEASE_NOT_OPENED")

    monkeypatch.setattr(runtime.CameraLease, "for_camera", forbid_real_lease)
    stop = AsyncMock()
    monkeypatch.setattr(runtime, "_safe_stop", stop)
    vehicle = SimpleNamespace(robot_ip="192.0.2.40", control=SimpleNamespace(drive_native=AsyncMock()))
    begin_mode3_dz_producer(vehicle, action_id="dock", producer_id="live-camera",
                            target=target, marker_target_mode="marker_charge_creep")
    invalidate_mode3_dz_sample(vehicle, action_id="dock", producer_id="live-camera",
                               reason="CAMERA_PRODUCER_STOPPED")
    task = start_mode3_dz_observer(vehicle, "dock", config_path=config_path)
    if changed:
        with pytest.raises(Mode3DzSampleError, match="CAMERA_DZ_TARGET_CHANGED"):
            await task
        assert not lease_calls
        with pytest.raises(Mode3DzSampleError, match="CAMERA_DZ_TARGET_CHANGED"):
            read_mode3_dz_sample(vehicle, "dock")
    else:
        result = await task
        assert not result.success and "OFFLINE_LEASE_NOT_OPENED" in result.message
        assert lease_calls == [True]
    assert not stop.await_count and not vehicle.control.drive_native.await_count
