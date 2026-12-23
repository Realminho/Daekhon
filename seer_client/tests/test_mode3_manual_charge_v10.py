"""Mode 3 DO2 -> MANUAL -> START -> contact; real ChargerApp helpers with mocked wire IO."""
import asyncio
from dataclasses import replace
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client.dock_charge import DockChargeError, run_dock_charge
from test_cp_auto_charge_policy import setup


def context(monkeypatch, *, manual=False):
    c, s, charger = setup(monkeypatch, enabled=False, manual=manual)
    c._station = c._vda_node = "PRE_DOCK"
    c._charging_status_seq = c._charging_last_true_seq = 0
    c._x = c._y = 0.
    s.start = lambda: None
    c.read_imu_heading_rad = AsyncMock(return_value=0.)
    c.send_command = AsyncMock(return_value={"ret_code": 0})
    c.steps = []
    async def move(mm, speed, **kw):
        assert charger.manual and "start_charge" in charger.calls
        c.steps.append(mm)
        c._x += getattr(c, 'position_from_native', float)(mm / 1000)
        if len(c.steps) >= 3:
            c._charging = True
            c._charging_status_seq += 1
            c._charging_last_true_seq = c._charging_status_seq
        return {"distance_mm": mm}
    c.move_straight_imu_mm = move
    return c, s, charger


async def run(c, **kwargs):
    kwargs.setdefault('post_charge_target_dz_mm', None)
    kwargs.setdefault('post_charge_push_speed_mps', .005)
    async def camera(*args, **kw):
        assert (2, True) not in c.io.calls
        return SimpleNamespace(success=True)
    return await run_dock_charge(c, camera_only=True, dock_mode="marker_charge_creep",
        dock_runner=camera, charging_timeout_s=2., **kwargs)


@pytest.mark.asyncio
@pytest.mark.parametrize("manual,commands", [(False, ["stop_charge", "manual_mode", "start_charge"]),
                                            (True, ["start_charge"])])
async def test_manual_and_start_are_confirmed_after_do2_before_first_motion(monkeypatch, manual, commands):
    import seer_client.charger_app_manual as app
    c, s, charger = context(monkeypatch, manual=manual)
    wire = charger.send
    def send(ip, action, **kw):
        assert c._dock_charge_camera_aligned
        assert c.io.cache.latest["DO"][0]["status"] is True
        assert not c.steps
        return wire(ip, action, **kw)
    monkeypatch.setattr(app, "send_charger_control", send)
    await run(c)
    assert charger.calls == commands and charger.manual
    assert len(c.steps) == 7  # 3 contact pulses then configured 2mm / 4 pulses
    assert c._dock_charge_status["charger_manual_mode_verified"]
    assert c._dock_charge_status["charger_start_acknowledged"]
    assert c._dock_charge_status["state"] == "success"
    assert c.io.cache.latest["DO"][0]["status"] is True


@pytest.mark.asyncio
@pytest.mark.parametrize("failure", ["manual_rejected", "manual_unconfirmed", "start_rejected", "start_timeout",
                                   "read_failure", "do2_lost", "emergency"])
async def test_no_entry_on_unconfirmed_manual_start_or_changed_interlock(monkeypatch, failure):
    import seer_client.charger_app_manual as app
    c, s, charger = context(monkeypatch)
    wire, reader = charger.send, charger.read
    attempts = []
    def send(ip, action, **kw):
        attempts.append(action)
        if action == "manual_mode":
            if failure == "manual_rejected": return {"acknowledged": False}
            if failure == "manual_unconfirmed": return {"acknowledged": True}
        if action == "start_charge":
            if failure == "start_rejected": return {"acknowledged": False}
            if failure == "start_timeout": raise TimeoutError("lost START ACK")
        result = wire(ip, action, **kw)
        if action == "manual_mode":
            if failure == "do2_lost": c.io.cache.latest["DO"][0]["status"] = False
            if failure == "emergency": c._emergency = True
        return result
    def read(*args, **kwargs):
        if failure == "read_failure": return {"read_success": False}
        return reader(*args, **kwargs)
    monkeypatch.setattr(app, "send_charger_control", send)
    monkeypatch.setattr(app, "read_charger_app_status", read)
    with pytest.raises(DockChargeError):
        await run(c)
    assert c.steps == []
    assert attempts.count("start_charge") <= 1  # uncertain START is never replayed
    if failure not in {"start_rejected", "start_timeout"}:
        assert "start_charge" not in attempts
    assert attempts[-1] == "stop_charge"
    assert "automatic_mode" not in attempts
    assert c.io.calls[-1] == (2, False)
    assert c._dock_charge_status["state"] == "failed"


@pytest.mark.asyncio
async def test_missing_charger_ip_fails_with_output_off_and_no_motion(monkeypatch):
    c, s, charger = context(monkeypatch)
    s.config = replace(s.config, charger_ip="")
    with pytest.raises(DockChargeError, match="MODE3_CHARGER_IP_MISSING"):
        await run(c)
    assert not c.steps and not charger.calls
    assert c.io.calls[-1] == (2, False)


@pytest.mark.asyncio
async def test_cancel_during_start_drains_late_start_before_cleanup_stop(monkeypatch):
    import seer_client.charger_app_manual as app
    from seer_client.webui import _SEER_CHARGER_TX_LOCK
    c, s, charger = context(monkeypatch)
    wire = charger.send
    started, release = threading.Event(), threading.Event()
    events = []
    def send(ip, action, **kw):
        events.append(action + "-begin")
        if action == "start_charge":
            started.set()
            assert release.wait(3.)
        result = wire(ip, action, **kw)
        events.append(action + "-done")
        return result
    monkeypatch.setattr(app, "send_charger_control", send)
    task = asyncio.create_task(run(c))
    try:
        for _ in range(200):
            if started.is_set(): break
            await asyncio.sleep(.01)
        assert started.is_set()
        task.cancel()
        await asyncio.sleep(.03)
        assert not task.done()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert events.index("start_charge-done") < len(events) - 2
        assert events[-2:] == ["stop_charge-begin", "stop_charge-done"]
        assert not c.steps and c.io.calls[-1] == (2, False)
        assert not charger.current and "automatic_mode" not in charger.calls
        assert not _SEER_CHARGER_TX_LOCK.locked()
    finally:
        release.set()
        if not task.done():
            task.cancel()
            try: await task
            except asyncio.CancelledError: pass


@pytest.mark.asyncio
async def test_charging_arriving_in_start_ack_gets_only_configured_extra_distance(monkeypatch):
    import seer_client.charger_app_manual as app
    c, s, charger = context(monkeypatch)
    wire = charger.send
    def send(ip, action, **kw):
        result = wire(ip, action, **kw)
        if action == "start_charge":
            c._charging = True
            c._charging_status_seq += 1
            c._charging_last_true_seq = c._charging_status_seq
        return result
    monkeypatch.setattr(app, "send_charger_control", send)
    await run(c)
    assert sum(c.steps) == 2.
    assert charger.calls == ["stop_charge", "manual_mode", "start_charge"]


@pytest.mark.asyncio
async def test_pre_manual_transient_charging_does_not_skip_contact_approach(monkeypatch):
    import seer_client.charger_app_manual as app
    c, s, charger = context(monkeypatch)
    wire = charger.send
    original_do = c.io.set_do
    async def set_do(pin, on):
        await original_do(pin, on)
        if pin == 2 and on:
            c._charging = True
            c._charging_status_seq += 1
            c._charging_last_true_seq = c._charging_status_seq
    def send(ip, action, **kw):
        result = wire(ip, action, **kw)
        if action == "stop_charge":
            c._charging = False
            c._charging_status_seq += 1
        return result
    c.io.set_do = set_do
    monkeypatch.setattr(app, "send_charger_control", send)
    await run(c)
    assert len(c.steps) == 7
    assert c._dock_charge_status["post_charge_push_commanded_mm"] == 2.

