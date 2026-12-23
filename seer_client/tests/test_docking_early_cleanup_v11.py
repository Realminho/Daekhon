"""Preserve preflight/camera-open causes instead of uninitialized-task cleanup errors."""
import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
import seer_client.docking_action as runtime


@pytest.mark.asyncio
@pytest.mark.parametrize("failure", ["preflight", "cancel", "busy", "probe"])
async def test_early_abort_preserves_original_cause_and_releases_resources(monkeypatch, tmp_path, failure):
    cfg = json.loads(runtime.default_config_path().read_text(encoding="utf-8"))
    cfg["recording"] = {"enabled": False}
    config_path = tmp_path / "config.json"
    config_path.write_text(json.dumps(cfg), encoding="utf-8")
    monkeypatch.setattr(runtime, "_runtime_paths", lambda: (tmp_path / "status.json", tmp_path / "preview.jpg"))
    stop = AsyncMock(return_value="STOP confirmed")
    monkeypatch.setattr(runtime, "_safe_stop", stop)
    preflight = AsyncMock(return_value=({}, {}, ""))
    if failure == "preflight":
        preflight.side_effect = RuntimeError("CONTROL_LINK_UNAVAILABLE")
    elif failure == "cancel":
        preflight.side_effect = asyncio.CancelledError()
    monkeypatch.setattr(runtime, "_live_control_preflight", preflight)
    released = []
    class Lease:
        path = tmp_path / "lease"
        def acquire(self, **kw):
            if failure == "busy":
                raise runtime.CameraBusyError("CAMERA_OTHER_OWNER")
        def release(self):
            released.append(True)
    monkeypatch.setattr(runtime.CameraLease, "for_camera", lambda *a, **kw: Lease())
    monkeypatch.setattr(runtime, "probe_realsense_camera_quick",
                        lambda *a, **kw: {"ok": False, "code": "DEVICE_MISSING", "message": "NO_CAMERA"})
    vehicle = SimpleNamespace(robot_ip="192.0.2.40")
    if failure == "cancel":
        with pytest.raises(asyncio.CancelledError):
            await runtime.run_camera_docking(vehicle, live=True, config_path=config_path)
    else:
        result = await runtime.run_camera_docking(vehicle, live=True, config_path=config_path)
        expected = {"preflight": "CONTROL_LINK_UNAVAILABLE", "busy": "CAMERA_OTHER_OWNER", "probe": "NO_CAMERA"}
        assert not result.success and expected[failure] in result.message
        assert "motion_io_task" not in result.message and "visual_stop_task" not in result.message
    stop.assert_awaited_once()
    assert released == ([] if failure in {"preflight", "cancel"} else [True])

