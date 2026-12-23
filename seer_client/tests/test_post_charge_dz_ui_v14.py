"""Camera3 target ΔZ UI/settings/actions preserve negative endpoint semantics."""
import copy
import asyncio
import json
import re
import shutil
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.fleet import SeerRobotConfig
from seer_client.recipe_builder import build_recipe_hcl, managed_recipe_definition
from seer_client.webui import (
    SeerFleetWebUiApplication,
    _normalize_auto_charge_settings,
    _post_charge_target_dz_from_form,
    _render_seer_auto_charge_page,
)
from test_post_charge_speed_ui_v13 import Handler


@pytest.fixture
def ui(monkeypatch, tmp_path):
    monkeypatch.setattr("seer_client.dropin_control.reserve_local_ports", lambda count: (45672,))
    robot = SeerRobotConfig(serial="R1", vehicle_ip="127.0.0.1", simulator=True, auto_start=False,
                           post_charge_target_dz_mm=-18.3, post_charge_push_distance_mm=4.,
                           post_charge_push_speed_mps=.012)
    app = SeerFleetWebUiApplication(
        robots=(robot,), username="seer", password="safe-fleet-secret-123", port=0,
        auto_start=False, runtime_root=tmp_path / "runtime", ipc_root=tmp_path / "ipc")
    web = app.build_webui()
    try:
        yield app, web
    finally:
        web._server.server_close()


@pytest.mark.parametrize("target", [-100., -19.5, -.5, 0.])
def test_target_form_preserves_negative_endpoint(target):
    assert _post_charge_target_dz_from_form({"post_charge_target_dz_mm": str(target)}) == target


@pytest.mark.parametrize("target", ["-100.1", ".01", "nan", "inf", "", "abc"])
def test_invalid_target_rejected(target):
    with pytest.raises(ValueError):
        _post_charge_target_dz_from_form({"post_charge_target_dz_mm": target})


def test_new_target_defaults_and_legacy_values_do_not_change_it():
    settings = _normalize_auto_charge_settings({"post_charge_push_distance_mm": 7.2})
    assert settings["post_charge_target_dz_mm"] == -19.5
    assert settings["post_charge_push_distance_mm"] == 7.2
    assert _post_charge_target_dz_from_form({}) == -19.5


def test_saved_target_reaches_cli_and_visible_forms(ui):
    from web import render
    app, web = ui
    member = app.members[0]
    args = list(member.adapter_command())
    assert float(args[args.index("--seer-post-charge-target-dz-mm") + 1]) == -18.3
    assert web._seer_member_bindings["seer:R1"]["post_charge_target_dz_mm"] == -18.3
    autocharge = _render_seer_auto_charge_page(web, render, {})
    camera = Handler("/camera?robot=seer%3AR1")
    web._dispatch_get(camera)
    assert camera.response[0] == 200
    for html in (autocharge, camera.response[1]):
        assert re.search(r'name="post_charge_target_dz_mm"[^>]*value="-18.3"', html)
        assert 'DO2 ON 후 정지 목표 ΔZ (mm)' in html
        assert 'charging 신호와 관계없이' in html
        assert '목표 ΔZ 도달과 AMR 정지를 확인한 뒤 현재 charging=true이면 완료합니다' in html
        assert '새 충전 신호를 다시 요구하지 않습니다' in html
        assert '기존 이동을 마무리하고 AMR의 실제 정지를 확인한 뒤' in html
        assert '일반 자동 OFF와 충전기 자동모드 전환을 보류합니다' in html
        assert '다시 ON하고 최대 3초 동안 실출력을 확인합니다' in html
        assert '재시작을 요청하고 최대 3초 동안 실상태를 확인합니다' in html
        assert '중지·취소·비상정지·BLOCKED는 그대로 적용됩니다' in html
        assert '첫 charging 후 목표 ΔZ까지 전진' not in html
        assert '19.5mm 추가 이동 뜻 아님' in html
        assert not re.search(r'type="number" name="post_charge_push_distance_mm"', html)
        assert re.search(r'name="post_charge_push_speed_mmps"[^>]*value="12"', html)


def test_camera_route_forwards_target_with_speed(ui, monkeypatch):
    _app, web = ui
    calls = []
    monkeypatch.setattr(web, "_post_action", lambda handler, key, form: calls.append(form))
    handler = Handler("/seer/docking/action")
    web._dispatch_post(handler, {"robot": "seer:R1", "action_type": "seerCameraDock",
                                "dock_mode": "marker_charge_creep", "confirm": "on",
                                "post_charge_target_dz_mm": "-19.5",
                                "post_charge_push_speed_mmps": "17.5"})
    assert len(calls) == 1, handler.response
    assert calls[0]["post_charge_target_dz_mm"] == -19.5
    assert calls[0]["post_charge_push_speed_mps"] == .0175


def test_invalid_camera_target_never_dispatches(ui, monkeypatch):
    _app, web = ui
    monkeypatch.setattr(web, "_post_action", lambda *a: pytest.fail("invalid action dispatched"))
    handler = Handler("/seer/docking/action")
    web._dispatch_post(handler, {"robot": "seer:R1", "action_type": "seerCameraDock",
                                "dock_mode": "marker_charge_creep", "post_charge_target_dz_mm": "1"})
    assert handler.response[0] == 302 and "err=" in handler.response[1]


def test_autocharge_save_forwards_target(ui):
    _app, web = ui
    captured = []
    web._seer_auto_charge_appliers["seer:R1"] = lambda settings: (captured.append(settings) or True, "saved")
    form = {"csrf_token": web._csrf, "key": "seer:R1", "charge_cp": "CP1",
            "low_soc": "70", "high_soc": "80", "charge_do": "2", "docked_signal_do": "5",
            "poll_interval_sec": ".5", "dock_confirm_count": "3", "reconnect_delay_sec": "3",
            "dock_position_tolerance_mm": "3", "dock_angle_tolerance_deg": ".3",
            "dock_release_position_tolerance_mm": "15", "dock_release_angle_tolerance_deg": "1",
            "post_push_distance_mm": "20", "post_push_speed_mps": ".05",
            "post_charge_push_distance_mm": "4", "post_charge_target_dz_mm": "-18.3",
            "post_charge_push_speed_mmps": "12"}
    handler = Handler("/seer/auto-charge")
    web._dispatch_post(handler, form)
    assert handler.response[0] == 302 and "msg=" in handler.response[1]
    assert captured[0]["post_charge_target_dz_mm"] == -18.3
    assert captured[0]["post_charge_push_distance_mm"] == 4.


def test_recipe_target_roundtrip_and_range_validation():
    data = {"name": "targetRecipe", "label": "Charge", "blocks": [{"kind": "dock_charge", "values": {
        "post_charge_target_dz_mm": -19.5, "post_charge_push_speed_mps": .013}, "variables": {}}]}
    hcl, _ = build_recipe_hcl(json.dumps(data))
    saved = managed_recipe_definition(hcl, "targetRecipe")
    assert float(saved["blocks"][0]["values"]["post_charge_target_dz_mm"]) == -19.5
    data["blocks"][0]["values"]["post_charge_target_dz_mm"] = .1
    with pytest.raises(ValueError):
        build_recipe_hcl(json.dumps(data))


@pytest.mark.asyncio
@pytest.mark.parametrize("action_type", ["seerCameraDock", "seerDockCharge"])
@pytest.mark.parametrize("override,expected", [(None, -18.3), (-19.5, -19.5)])
async def test_bridge_forwards_configured_or_action_target(monkeypatch, action_type, override, expected):
    from seer_client.bridge import install_into_adapter_main, _disable_jibot_only_runtime_sources
    install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus
    config = copy.deepcopy(get_config())
    _disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    adapter._vehicle = SimpleNamespace(control=SimpleNamespace(), auto_charge=SimpleNamespace(config=SimpleNamespace(
        post_charge_target_dz_mm=-18.3, post_charge_push_speed_mps=.012, post_charge_push_distance_mm=4., charge_do=2)))
    adapter._update_instant_action_status = lambda *a, **kw: None
    runner = AsyncMock(return_value="charging=true, ΔZ target reached")
    monkeypatch.setattr("seer_client.dock_charge.run_dock_charge", runner)
    parameters = [SimpleNamespace(key="dock_mode", value="marker_charge_creep")]
    if override is not None:
        parameters.append(SimpleNamespace(key="post_charge_target_dz_mm", value=override))
    result = await adapter._action_registry.execute(SimpleNamespace(
        action_id="target-forward", action_type=action_type, action_parameters=parameters), adapter)
    assert result.status == ActionStatus.FINISHED, result.description
    assert runner.await_args.kwargs["post_charge_target_dz_mm"] == expected


def test_completion_label_tracks_camera_endpoint_independently_of_charging_signal(ui):
    node = shutil.which("node")
    if not node:
        pytest.skip("Node is unavailable for inline JavaScript execution")
    _app, web = ui
    camera = Handler("/camera?robot=seer%3AR1")
    web._dispatch_get(camera)
    html = camera.response[1]
    fn = re.search(r'function dockChargeCompletionLabel\(dc\)\{.*?\}(?=function updateCameraCompletion)', html).group(0)
    script = fn + "\nconsole.log(JSON.stringify([" + ",".join(
        "dockChargeCompletionLabel(" + json.dumps(payload) + ")" for payload in [
            {"post_charge_completion_basis": "CAMERA_DZ", "charging_contact_seen": False, "state": "running"},
            {"post_charge_completion_basis": "CAMERA_DZ", "charging_contact_seen": True, "state": "running"},
            {"post_charge_completion_basis": "CAMERA_DZ", "charging_contact_seen": True, "state": "failed", "error_code": "PNP_STALE"},
            {"post_charge_completion_basis": "CAMERA_DZ", "charging_contact_seen": False, "state": "failed", "error_code": "PNP_STALE"},
            {"post_charge_completion_basis": "CAMERA_DZ", "post_charge_push_completed": True, "state": "running", "stage": "WAIT_CHARGING"},
            {"post_charge_completion_basis": "CAMERA_DZ", "post_charge_push_completed": True, "charging_contact_seen": True, "state": "success"},
            {"post_charge_completion_basis": "CAMERA_DZ", "post_charge_push_completed": True, "state": "failed", "error_code": "CHARGING_TIMEOUT"},
            {"charging_contact_seen": False, "state": "failed", "error_code": "CHARGING_TIMEOUT"},
        ]) + "]));"
    result = subprocess.run([node, "-e", script], capture_output=True, text=True, encoding="utf-8", check=True)
    labels = json.loads(result.stdout)
    assert "목표 ΔZ까지 전진 중" in labels[0]
    assert "charging=true 대기" not in labels[0]
    assert "목표 ΔZ까지 전진 중 · 충전 감지 이력" in labels[1]
    assert "목표 ΔZ 전진 실패 [PNP_STALE]" in labels[2]
    assert "최종 충전 확인 실패" not in labels[2]
    assert "목표 ΔZ 전진 실패 [PNP_STALE]" in labels[3]
    assert "목표 ΔZ 도달 · 현재 charging=true 확인 대기" in labels[4]
    assert "목표 ΔZ 도달 · 현재 charging=true 확인" in labels[5]
    assert "목표 ΔZ 도달 · 현재 충전 상태 확인 실패 [CHARGING_TIMEOUT]" in labels[6]
    assert "충전 확인 실패 [CHARGING_TIMEOUT]" in labels[7]


@pytest.mark.asyncio
async def test_camera_callback_reuses_shared_observer_and_retains_stop_reference(monkeypatch):
    from seer_client.bridge import install_into_adapter_main, _disable_jibot_only_runtime_sources
    install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus
    config = copy.deepcopy(get_config())
    _disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    vehicle = SimpleNamespace(control=SimpleNamespace(), auto_charge=SimpleNamespace(config=SimpleNamespace()))
    adapter._vehicle = vehicle
    adapter._update_instant_action_status = lambda *a, **kw: None
    shared_task = SimpleNamespace(done=lambda: False)
    starts = []
    def shared_starter(client, **kw):
        starts.append((client, kw))
        client.shared_observer_task = shared_task
        return shared_task
    monkeypatch.setitem(sys.modules, "seer_client.marker_charge_observer",
                        SimpleNamespace(start_mode3_dz_observer=shared_starter))
    async def fake_charge(client, **kw):
        assert client is vehicle
        kw["on_camera_aligned"]()
        first = adapter._seer_camera_postdock_task
        kw["on_camera_aligned"]()
        assert adapter._seer_camera_postdock_task is first is client.shared_observer_task
        return "charging=true, target reached"
    monkeypatch.setattr("seer_client.dock_charge.run_dock_charge", fake_charge)
    result = await adapter._action_registry.execute(SimpleNamespace(
        action_id="shared-observer", action_type="seerCameraDock",
        action_parameters=[SimpleNamespace(key="dock_mode", value="marker_charge_creep")]), adapter)
    assert result.status == ActionStatus.FINISHED, result.description
    assert len(starts) == 2
    assert all(client is vehicle and options["action_id"] == "shared-observer" for client, options in starts)
    assert adapter._seer_camera_postdock_task is shared_task


@pytest.mark.asyncio
@pytest.mark.parametrize("alias,registered", [(False, False), (True, False), (True, True)])
async def test_stop_closes_vehicle_owned_observer_once(monkeypatch, alias, registered):
    import seer_client.bridge as bridge
    bridge.install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus
    config = copy.deepcopy(get_config())
    bridge._disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    adapter._update_instant_action_status = lambda *a, **kw: None
    adapter.order = None
    cancel_navigation = AsyncMock()
    vehicle = SimpleNamespace(navigation=SimpleNamespace(cancel=cancel_navigation))
    adapter._vehicle = vehicle
    monkeypatch.setattr(bridge, "write_jack_status", lambda *a, **kw: None)
    closed = []
    async def observer():
        try:
            await asyncio.Event().wait()
        finally:
            closed.append("camera released")
            vehicle._mode3_dz_observer_task = None
    class CountingTask(asyncio.Task):
        cancel_calls = 0
        def cancel(self, msg=None):
            self.cancel_calls += 1
            return super().cancel(msg)
    task = CountingTask(observer())
    vehicle._mode3_dz_observer_task = task
    if alias:
        adapter._seer_camera_postdock_task = task
    if registered:
        adapter._seer_active_instant_tasks = {"registered-observer": {
            "task": task, "action_type": "seerCameraPostDockMonitor"}}
    await asyncio.sleep(0)  # Observer owns its simulated camera before Stop.
    try:
        result = await adapter._action_registry.execute(SimpleNamespace(
            action_id="stop-observer", action_type="seerCancelActiveAction", action_parameters=[]), adapter)
        assert result.status == ActionStatus.FINISHED, result.description
        assert task.cancelled() and task.cancel_calls == 1
        assert closed == ["camera released"]
        assert vehicle._mode3_dz_observer_task is None
        cancel_navigation.assert_awaited_once()  # Existing non-LIVE Stop policy.
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
