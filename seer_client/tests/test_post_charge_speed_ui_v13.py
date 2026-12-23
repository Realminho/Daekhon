"""Camera3 DO2 ON contact speed stays distinct from PathNav push speed."""
import json
import copy
import re
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.fleet import SeerRobotConfig
from seer_client.recipe_builder import build_recipe_hcl, managed_recipe_definition
from seer_client.webui import (
    SeerFleetWebUiApplication,
    _normalize_auto_charge_settings,
    _post_charge_push_speed_from_form,
    _render_seer_auto_charge_page,
)


class Handler:
    headers = {}
    client_address = ("127.0.0.1", 12345)
    response = None

    def __init__(self, path):
        self.path = path

    def _redirect(self, target):
        self.response = (302, target)

    def _html(self, status, body):
        self.response = (status, body)

    def _json(self, status, payload):
        self.response = (status, payload)

    def _query(self):
        return {"robot": "seer:R1"}


@pytest.fixture
def ui(monkeypatch, tmp_path, request):
    monkeypatch.setattr("seer_client.dropin_control.reserve_local_ports", lambda count: (45671,))
    speed = getattr(request, 'param', .012)
    robot = SeerRobotConfig(serial="R1", vehicle_ip="127.0.0.1", simulator=True, auto_start=False,
                           post_charge_push_speed_mps=speed, post_push_speed_mps=.05)
    app = SeerFleetWebUiApplication(
        robots=(robot,), username="seer", password="safe-fleet-secret-123", port=0,
        auto_start=False, runtime_root=tmp_path / "runtime", ipc_root=tmp_path / "ipc")
    web = app.build_webui()
    try:
        yield app, web
    finally:
        web._server.server_close()


@pytest.mark.parametrize("mmps,mps", [(1, .001), (12.5, .0125), (20, .02)])
def test_mmps_form_is_converted_to_action_mps(mmps, mps):
    assert _post_charge_push_speed_from_form({"post_charge_push_speed_mmps": str(mmps)}) == mps


@pytest.mark.parametrize("value", ["0", "20.1", "nan", "inf", "", "abc"])
def test_invalid_form_speed_is_rejected(value):
    with pytest.raises(ValueError):
        _post_charge_push_speed_from_form({"post_charge_push_speed_mmps": value})


def test_autocharge_normalization_keeps_both_speeds_separate():
    settings = _normalize_auto_charge_settings({"post_charge_push_speed_mps": .012,
                                                "post_push_speed_mps": .05})
    assert settings["post_charge_push_speed_mps"] == .012
    assert settings["post_push_speed_mps"] == .05
    assert _normalize_auto_charge_settings({})["post_charge_push_speed_mps"] == .02


def test_stored_speed_reaches_member_cli_and_visible_forms(ui):
    from web import render
    app, web = ui
    member = app.members[0]
    args = list(member.adapter_command())
    assert float(args[args.index("--seer-post-charge-push-speed-mps") + 1]) == .012
    assert web._seer_member_bindings["seer:R1"]["post_charge_push_speed_mps"] == .012
    autocharge = _render_seer_auto_charge_page(web, render, {})
    assert re.search(r'name="post_charge_push_speed_mmps"[^>]*value="12"', autocharge)
    camera = Handler("/camera?robot=seer%3AR1")
    web._dispatch_get(camera)
    assert camera.response[0] == 200
    assert re.search(r'name="post_charge_push_speed_mmps"[^>]*value="12"', camera.response[1])
    assert "DO2 ON 후 전진 속도 (mm/s)" in camera.response[1]
    assert "DO2 ON 후 전진 속도 (mm/s)" in autocharge
    assert "첫 charging 후 추가 전진 속도" not in camera.response[1]
    assert "첫 charging 후 추가 전진 속도" not in autocharge
    assert "CP 출발 감지(v17)" in autocharge
    assert "CP_DEPARTURE_V17" in autocharge
    assert "CP_DEPARTURE_V16" not in autocharge


@pytest.mark.parametrize('ui', [.005], indirect=True)
def test_existing_five_mmps_speed_is_kept_in_cli_and_both_forms(ui):
    from web import render
    app, web = ui
    args = list(app.members[0].adapter_command())
    assert float(args[args.index('--seer-post-charge-push-speed-mps') + 1]) == .005
    autocharge = _render_seer_auto_charge_page(web, render, {})
    camera = Handler('/camera?robot=seer%3AR1')
    web._dispatch_get(camera)
    for html in (autocharge, camera.response[1]):
        assert re.search(r'name="post_charge_push_speed_mmps"[^>]*value="5"', html)


def test_camera_form_forwards_converted_speed(ui, monkeypatch):
    _app, web = ui
    captured = []
    monkeypatch.setattr(web, "_post_action", lambda handler, key, form: captured.append((key, form)))
    handler = Handler("/seer/docking/action")
    web._dispatch_post(handler, {"robot": "seer:R1", "action_type": "seerCameraDock",
                                "dock_mode": "marker_charge_creep", "confirm": "on",
                                "post_charge_push_distance_mm": "3.4",
                                "post_charge_push_speed_mmps": "17.5"})
    assert len(captured) == 1, handler.response
    assert captured[0][0] == "seer:R1"
    forwarded = captured[0][1]
    assert forwarded["post_charge_push_speed_mps"] == .0175
    assert "post_charge_push_speed_mmps" not in forwarded
    assert forwarded["post_charge_push_distance_mm"] == "3.4"


def test_invalid_camera_speed_never_dispatches_action(ui, monkeypatch):
    _app, web = ui
    monkeypatch.setattr(web, "_post_action", lambda *a: pytest.fail("invalid action dispatched"))
    handler = Handler("/seer/docking/action")
    web._dispatch_post(handler, {"robot": "seer:R1", "action_type": "seerCameraDock",
                                "dock_mode": "marker_charge_creep",
                                "post_charge_push_speed_mmps": "nan"})
    assert handler.response[0] == 302 and "err=" in handler.response[1]


def test_autocharge_save_posts_canonical_speed(ui):
    _app, web = ui
    captured = []
    web._seer_auto_charge_appliers["seer:R1"] = lambda settings: (captured.append(settings) or True, "saved")
    form = {"csrf_token": web._csrf, "key": "seer:R1", "charge_cp": "CP1",
            "low_soc": "70", "high_soc": "80", "charge_do": "2", "docked_signal_do": "5",
            "poll_interval_sec": ".5", "dock_confirm_count": "3", "reconnect_delay_sec": "3",
            "dock_position_tolerance_mm": "3", "dock_angle_tolerance_deg": ".3",
            "dock_release_position_tolerance_mm": "15", "dock_release_angle_tolerance_deg": "1",
            "post_push_distance_mm": "20", "post_push_speed_mps": ".05",
            "post_charge_push_speed_mmps": "14"}
    handler = Handler("/seer/auto-charge")
    web._dispatch_post(handler, form)
    assert handler.response[0] == 302 and "msg=" in handler.response[1]
    assert captured[0]["post_charge_push_speed_mps"] == .014
    assert captured[0]["post_push_speed_mps"] == .05


def test_recipe_roundtrip_and_range_validation():
    data = {"name": "speedRecipe", "label": "Charge", "blocks": [{"kind": "dock_charge", "values": {
        "post_charge_push_speed_mps": .013, "post_charge_push_distance_mm": 3.4}, "variables": {}}]}
    hcl, _ = build_recipe_hcl(json.dumps(data))
    saved = managed_recipe_definition(hcl, "speedRecipe")
    assert float(saved["blocks"][0]["values"]["post_charge_push_speed_mps"]) == .013
    data["blocks"][0]["values"]["post_charge_push_speed_mps"] = .021
    with pytest.raises(ValueError):
        build_recipe_hcl(json.dumps(data))


@pytest.mark.asyncio
@pytest.mark.parametrize("action_type", ["seerCameraDock", "seerDockCharge"])
@pytest.mark.parametrize("override,expected", [(None, .011), (.017, .017)])
async def test_bridge_forwards_configured_or_action_speed(monkeypatch, action_type, override, expected):
    from seer_client.bridge import install_into_adapter_main, _disable_jibot_only_runtime_sources
    install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus
    config = copy.deepcopy(get_config())
    _disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    adapter._vehicle = SimpleNamespace(control=SimpleNamespace(), auto_charge=SimpleNamespace(
        config=SimpleNamespace(post_charge_push_speed_mps=.011, post_charge_push_distance_mm=2., charge_do=2)))
    adapter._update_instant_action_status = lambda *a, **kw: None
    runner = AsyncMock(return_value="charging=true")
    monkeypatch.setattr("seer_client.dock_charge.run_dock_charge", runner)
    parameters = [SimpleNamespace(key="dock_mode", value="marker_charge_creep")]
    if override is not None:
        parameters.append(SimpleNamespace(key="post_charge_push_speed_mps", value=override))
    result = await adapter._action_registry.execute(SimpleNamespace(
        action_id="speed-forward", action_type=action_type, action_parameters=parameters), adapter)
    assert result.status == ActionStatus.FINISHED, result.description
    assert runner.await_args.kwargs["post_charge_push_speed_mps"] == expected
