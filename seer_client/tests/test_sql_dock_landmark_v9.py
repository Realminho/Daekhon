"""v9: SQL Dock approaches the configured landmark through the actual action handler."""
import asyncio
import copy
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest

from seer_client.bridge import install_into_adapter_main, _disable_jibot_only_runtime_sources
from seer_client.webui import _sql_bridge_send_dock, _sql_bridge_cancel_dock
from test_cp_auto_charge_policy import setup
from test_camera_dz_charge_push_v14 import install_native_contact_stream, assert_uninterrupted_native_stream, refresh_fake_charging_status


def sql_payload(cancel=False):
    sent = []
    def instant(action_type, parameters, **kw):
        return {"actions": [{"actionId": "sql-v9", "actionType": action_type,
                             "actionParameters": [{"key": k, "value": v} for k, v in parameters.items()]}]}
    def send(*args):
        sent.append(args[1])
        return True, "delivered"
    web = SimpleNamespace(_specs={"amr": SimpleNamespace(manufacturer="seer")},
        _seer_vda_traces={"amr": SimpleNamespace(factory=SimpleNamespace(instant_action=instant), record=lambda *a, **k: None)},
        _seer_vda_senders={"amr": SimpleNamespace(local_sender=SimpleNamespace(send_vda=send))})
    fn = _sql_bridge_cancel_dock if cancel else _sql_bridge_send_dock
    assert fn(web, "amr")[0]
    return sent[0]["actions"][0]


def adapter_for(vehicle):
    install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    config = copy.deepcopy(get_config())
    _disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    adapter._vehicle = vehicle
    adapter._update_instant_action_status = lambda *a, **k: None
    adapter.request_state_publish = lambda *a, **k: None
    return adapter


def action_for(payload):
    return SimpleNamespace(action_id=payload["actionId"], action_type=payload["actionType"],
        action_parameters=[SimpleNamespace(**p) for p in payload["actionParameters"]])


@pytest.mark.asyncio
@pytest.mark.parametrize("position,navigate", [("LM8", True), ("LM7", False)])
async def test_sql_payload_to_actual_mode3_handler_uses_vda_and_configured_landmark(monkeypatch, position, navigate):
    from dataclasses import replace
    c, s, charger = setup(monkeypatch, enabled=False, manual=True)
    s.config = replace(s.config, dock_charge_landmark="LM7", post_charge_push_distance_mm=0)
    c.control = object()
    c._station = "LM7"  # Intentionally misleading controller station.
    c._vda_node = position
    c._map_nodes["LM7"] = (3., 2., 0.)
    s.start = lambda: None
    events = []
    optical = SimpleNamespace(dz=-16., valid=True, positive_count=0)
    async def goto(name):
        assert name == "LM7" and charger.manual is False
        events.append("navigate")
        c._station = c._vda_node = name
    c.navigation.goto_station = goto
    c.wait_navigation_terminal = AsyncMock(return_value={"task_status": 4, "target_id": "LM7"})
    c.read_imu_heading_rad = AsyncMock(return_value=0.)
    c._charging_status_seq = c._charging_last_true_seq = 0
    commands = install_native_contact_stream(c, optical, speed=.02, charging_after=3)
    async def camera(vehicle, **kw):
        if kw.get("live"):
            events.append("camera")
            assert vehicle is c and kw["marker_target_mode"] == "marker_charge_creep"
            assert c.io.cache.latest["DO"][0]["status"] is False
        else:
            from seer_client.marker_charge_observer import begin_mode3_dz_producer
            from test_camera_dz_charge_push_v14 import TARGET, publish
            begin_mode3_dz_producer(c, action_id=kw['action_id'], producer_id='sql-dz-test',
                target=TARGET, marker_target_mode='marker_charge_creep')
            while True:
                publish(c, optical, action=kw['action_id'])
                refresh_fake_charging_status(c)
                await asyncio.sleep(.001)
        return SimpleNamespace(success=True)
    monkeypatch.setattr("seer_client.docking_action.run_camera_docking", camera)
    adapter = adapter_for(c)
    try:
        result = await adapter._action_registry.execute(action_for(sql_payload()), adapter)
        assert str(result.status.value) == "FINISHED", result.description
        assert result.description.startswith("dock_charge 완료:")
        assert events == (["navigate"] if navigate else []) + ["camera"]
        assert_uninterrupted_native_stream(commands, speed=.02)
        c.move_straight_imu_mm.assert_not_awaited()
        assert optical.dz <= -19.5
        assert c._dock_charge_status['post_charge_completion_basis'] == 'CAMERA_DZ'
        assert c._dock_charge_status["arrival_check_mode"] == "vda"
        assert c._dock_charge_status["landmark"] == "LM7"
        assert charger.calls == ["stop_charge", "automatic_mode", "stop_charge", "manual_mode", "start_charge"]
        assert charger.manual
    finally:
        from seer_client.marker_charge_observer import stop_mode3_dz_observer
        await stop_mode3_dz_observer(c)


def test_sql_cancel_still_uses_existing_cancellable_action():
    assert sql_payload(cancel=True)["actionType"] == "seerCancelActiveAction"


@pytest.mark.asyncio
async def test_sql_missing_vda_fails_before_navigation_or_camera(monkeypatch):
    c, s, _ = setup(monkeypatch, enabled=False)
    c.control = object()
    c._location_known = False
    camera = AsyncMock()
    monkeypatch.setattr("seer_client.docking_action.run_camera_docking", camera)
    adapter = adapter_for(c)
    result = await adapter._action_registry.execute(action_for(sql_payload()), adapter)
    assert result.status.value == "FAILED"
    assert "VDA_POSITION_UNAVAILABLE" in result.description
    assert not c.navigation.calls and not camera.await_count

