"""START repair uses live ChargerApp readback, never fabricated AMR charging."""
import asyncio
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.mode3_charger import start_manual_contact_charger, stop_manual_contact_charger
from seer_client.mode3_charger_keeper import ensure_contact_charger_started


class Charger:
    def __init__(self, *, manual=True, current=0., started=False, starts_required=1,
                 start_current=0., lost_ack=False):
        self.manual, self.current, self.started = manual, current, started
        self.starts_required, self.start_current, self.lost_ack = starts_required, start_current, lost_ack
        self.commands, self.budgets, self.reads = [], [], 0

    def read(self, ip, **kw):
        self.budgets.append(kw)
        self.reads += 1
        status = {'is_manual': self.manual, 'is_auto': not self.manual,
                  'output_current': self.current, 'output_voltage': 48.,
                  'equipment_status': 'RUNNING' if self.current > .3 else 'IDLE',
                  'charging_mode': 'CHARGING' if self.current > .3 else 'NOT_CHARGING'}
        return {'read_success': True, 'response_json': {'status': status,
            'init_status': {'start_charging': self.started, 'stop_charging': not self.started}}}

    def send(self, ip, action, **kw):
        self.budgets.append(kw)
        self.commands.append(action)
        if action == 'stop_charge':
            self.current, self.started = 0., False
        elif action == 'manual_mode':
            self.manual = True
        elif action == 'start_charge':
            assert self.manual
            if self.commands.count(action) >= self.starts_required:
                self.current, self.started = self.start_current, True
            if self.lost_ack:
                raise TimeoutError('START delivered, ACK lost')
        else:
            pytest.fail('keeper must not issue other controls: ' + action)
        return {'acknowledged': True, 'ret_code': 0}


def setup(monkeypatch, **opts):
    import seer_client.charger_app_manual as app
    vehicle = SimpleNamespace(_emergency=False, _blocked=False,
        _dock_charge_in_progress=True, _dock_charge_camera_aligned=True,
        _charging=False, _charging_status_seq=100, _charging_last_true_seq=50,
        _vx=.02, _vy=0., _w=0., _speed=0.,
        auto_charge=SimpleNamespace(config=SimpleNamespace(charger_ip='192.0.2.41'),
                                    _external_departure_override=False))
    charger = Charger(**opts)
    monkeypatch.setattr(app, 'read_charger_app_status', charger.read)
    monkeypatch.setattr(app, 'send_charger_control', charger.send)
    return vehicle, charger


@pytest.mark.asyncio
async def test_zero_current_before_first_contact_is_start_pending_not_fake_charging(monkeypatch):
    c, charger = setup(monkeypatch, started=True)
    d = {}
    result = await ensure_contact_charger_started(c, diagnostics=d)
    assert result['start_verified'] and result['start_pending']
    assert result['verification_source'] == 'START_SETTING_READBACK'
    assert result['physical_charging'] is False and not c._charging
    assert d['charger_start_status'] == '시작대기'
    assert charger.commands == []
    assert c._vx == .02  # Keeper is allowed during motion and never stops it.


@pytest.mark.asyncio
async def test_healthy_read_preserves_current_cycle_start_ack_history(monkeypatch):
    c, charger = setup(monkeypatch, started=True)
    d = {'charger_start_acknowledged': True}
    result = await ensure_contact_charger_started(c, diagnostics=d)
    assert result['start_acknowledged'] is True and d['charger_start_acknowledged'] is True
    assert charger.commands == []


@pytest.mark.asyncio
async def test_missing_start_is_retried_and_read_back_before_reporting_ready(monkeypatch):
    c, charger = setup(monkeypatch, starts_required=2)
    d = {}
    result = await ensure_contact_charger_started(c, diagnostics=d)
    assert charger.commands == ['start_charge', 'start_charge']
    assert result['start_verified'] and result['start_pending'] and not c._charging
    assert d['charger_start_attempts'] == 2 and charger.reads >= 3
    for budget in charger.budgets:
        assert 0 < budget['connect_timeout_s'] <= .2
        assert 0 < budget['response_timeout_s'] <= .4
        assert 0 < budget['total_timeout_s'] <= 3.


@pytest.mark.asyncio
async def test_lost_start_ack_checks_status_and_does_not_send_duplicate_start(monkeypatch):
    c, charger = setup(monkeypatch, lost_ack=True)
    result = await ensure_contact_charger_started(c)
    assert result['start_verified'] and result['start_acknowledged'] is False
    assert charger.commands == ['start_charge'] and charger.reads == 2
    assert not c._charging


@pytest.mark.asyncio
async def test_physical_current_confirms_running_without_requiring_init_flags(monkeypatch):
    c, charger = setup(monkeypatch, current=2., started=False)
    result = await ensure_contact_charger_started(c)
    assert result['start_verified'] and result['physical_charging'] and not result['start_pending']
    assert result['verification_source'] == 'PHYSICAL_CHARGING'
    assert charger.commands == [] and not c._charging


@pytest.mark.asyncio
async def test_after_amr_charge_seen_stopped_output_requires_restart_not_old_start_setting(monkeypatch):
    c, charger = setup(monkeypatch, started=True, start_current=2.)
    c._mode3_charger_contact_baseline_seq = 100
    c._charging_status_seq, c._charging_last_true_seq = 102, 101
    result = await ensure_contact_charger_started(c)
    assert charger.commands == ['start_charge']
    assert result['start_verified'] and result['physical_charging']
    assert not c._charging  # Final AMR charging confirmation still belongs to dock_charge.


@pytest.mark.asyncio
async def test_old_start_setting_cannot_confirm_recovery_after_physical_charge_loss(monkeypatch):
    c, charger = setup(monkeypatch, started=True)
    c._mode3_charger_contact_seen = True
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_START_TIMEOUT'):
        await ensure_contact_charger_started(c, timeout_s=.16)
    assert charger.commands and set(charger.commands) == {'start_charge'}
    assert not c._charging


@pytest.mark.asyncio
@pytest.mark.parametrize('interlock', ['manual', 'emergency', 'blocked', 'operator_stop', 'session', 'pass', 'departure'])
async def test_unsafe_or_nonmanual_state_never_changes_modes_or_restarts(monkeypatch, interlock):
    c, charger = setup(monkeypatch, manual=interlock != 'manual')
    if interlock == 'emergency': c._emergency = True
    if interlock == 'blocked': c._blocked = True
    if interlock == 'operator_stop': c._mode3_output_stop_requested = True
    if interlock == 'session': c._dock_charge_in_progress = False
    if interlock == 'pass': c._dock_charge_camera_aligned = False
    if interlock == 'departure': c.auto_charge._external_departure_override = True
    with pytest.raises(RuntimeError, match='MANUAL_LOST|SAFETY_STOP'):
        await ensure_contact_charger_started(c)
    assert charger.commands == []


@pytest.mark.asyncio
async def test_missing_stop_flag_is_unknown_not_verified_start(monkeypatch):
    import seer_client.charger_app_manual as app
    c, charger = setup(monkeypatch, started=True)
    original = charger.read
    def read(*args, **kwargs):
        result = original(*args, **kwargs)
        result['response_json']['init_status'].pop('stop_charging')
        return result
    monkeypatch.setattr(app, 'read_charger_app_status', read)
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_START_TIMEOUT'):
        await ensure_contact_charger_started(c, timeout_s=.12)
    assert charger.commands and set(charger.commands) == {'start_charge'}
    assert not c._charging


@pytest.mark.asyncio
async def test_manual_mode_loss_after_retry_fails_without_mode_change(monkeypatch):
    import seer_client.charger_app_manual as app
    c, charger = setup(monkeypatch)
    original = charger.send
    def send(*args, **kwargs):
        result = original(*args, **kwargs)
        charger.manual = False
        return result
    monkeypatch.setattr(app, 'send_charger_control', send)
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_MANUAL_LOST'):
        await ensure_contact_charger_started(c)
    assert charger.commands == ['start_charge']


@pytest.mark.asyncio
async def test_unreadable_status_waits_bounded_without_guessing_manual_mode(monkeypatch):
    import seer_client.charger_app_manual as app
    c, charger = setup(monkeypatch)
    monkeypatch.setattr(app, 'read_charger_app_status', lambda *a, **kw: {'read_success': False})
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_START_TIMEOUT'):
        await ensure_contact_charger_started(c, timeout_s=.12)
    assert charger.commands == []


@pytest.mark.asyncio
async def test_tx_lock_wait_is_async_and_keeps_callers_serialized(monkeypatch):
    import seer_client.charger_app_manual as app
    from seer_client.webui import _SEER_CHARGER_TX_LOCK
    c, charger = setup(monkeypatch, started=True)
    active, maximum = 0, 0
    counter_lock = threading.Lock()
    original = charger.read
    def read(*args, **kwargs):
        nonlocal active, maximum
        with counter_lock:
            active += 1
            maximum = max(maximum, active)
        try:
            time.sleep(.03)
            return original(*args, **kwargs)
        finally:
            with counter_lock: active -= 1
    monkeypatch.setattr(app, 'read_charger_app_status', read)
    assert _SEER_CHARGER_TX_LOCK.acquire(blocking=False)
    one = asyncio.create_task(ensure_contact_charger_started(c))
    two = asyncio.create_task(ensure_contact_charger_started(c))
    try:
        await asyncio.sleep(.04)
        assert not one.done() and not two.done()
    finally:
        _SEER_CHARGER_TX_LOCK.release()
    results = await asyncio.gather(one, two)
    assert all(r['start_verified'] for r in results) and maximum == 1
    assert not _SEER_CHARGER_TX_LOCK.locked()


@pytest.mark.asyncio
async def test_cancel_drains_late_start_before_owner_cleanup_stop(monkeypatch):
    import seer_client.charger_app_manual as app
    from seer_client.webui import _SEER_CHARGER_TX_LOCK
    c, charger = setup(monkeypatch)
    entered, release = threading.Event(), threading.Event()
    events = []
    original = charger.send
    def send(ip, action, **kwargs):
        events.append(action + '-begin')
        if action == 'start_charge':
            entered.set()
            assert release.wait(2.)
        result = original(ip, action, **kwargs)
        events.append(action + '-end')
        return result
    monkeypatch.setattr(app, 'send_charger_control', send)
    task = asyncio.create_task(ensure_contact_charger_started(c))
    try:
        for _ in range(100):
            if entered.is_set(): break
            await asyncio.sleep(.01)
        assert entered.is_set()
        task.cancel()
        await asyncio.sleep(.03)
        assert not task.done() and _SEER_CHARGER_TX_LOCK.locked()
        release.set()
        with pytest.raises(asyncio.CancelledError): await task
        await stop_manual_contact_charger(c, timeout_s=3.)
        assert events.index('start_charge-end') < events.index('stop_charge-begin')
        assert charger.commands == ['start_charge', 'stop_charge']
        assert not _SEER_CHARGER_TX_LOCK.locked()
    finally:
        release.set()
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


@pytest.mark.asyncio
async def test_finite_initial_sequence_checks_start_setting_without_waiting_for_contact_current(monkeypatch):
    c, charger = setup(monkeypatch, manual=False)
    c._vx = 0.
    c._mode3_charger_contact_seen = True  # A previous docking must not poison this new cycle.
    confirm = AsyncMock(return_value=True)
    result = await start_manual_contact_charger(c, confirm_do2=confirm, verify_start=True)
    assert charger.commands == ['stop_charge', 'manual_mode', 'start_charge']
    assert result['manual_mode_verified'] and result['start_verified'] and result['start_pending']
    assert not c._charging and charger.current == 0.
    assert all(0 < b['total_timeout_s'] <= 3. for b in charger.budgets)


@pytest.mark.asyncio
async def test_finite_initial_start_accepts_readback_after_lost_ack(monkeypatch):
    c, charger = setup(monkeypatch, lost_ack=True)
    c._vx = 0.
    d = {'charger_start_acknowledged': True, 'charger_start_attempts': 99}
    result = await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True), verify_start=True,
                                               diagnostics=d)
    assert result['start_verified'] and not result['start_acknowledged']
    assert d['charger_start_acknowledged'] is False and d['charger_start_attempts'] == 1
    assert charger.commands == ['start_charge']


@pytest.mark.asyncio
async def test_finite_manual_phase_respects_short_overall_remaining_and_never_starts_unverified(monkeypatch):
    import seer_client.charger_app_manual as app
    c, charger = setup(monkeypatch, manual=False)
    c._vx = 0.
    original = charger.send
    def send(ip, action, **kwargs):
        reply = original(ip, action, **kwargs)
        if action == 'manual_mode': charger.manual = False
        return reply
    monkeypatch.setattr(app, 'send_charger_control', send)
    deadline = asyncio.get_running_loop().time() + .25
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_MANUAL_UNVERIFIED'):
        await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True), verify_start=True,
            remaining=lambda: deadline - asyncio.get_running_loop().time())
    assert charger.commands == ['stop_charge', 'manual_mode', 'stop_charge']
    assert not c._charging
