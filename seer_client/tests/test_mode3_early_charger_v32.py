"""Mode 3 prepares START before alignment while DO2 still waits for PASS."""
import asyncio
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client.dock_charge import run_dock_charge,DockChargeError
from seer_client.mode3_early_charger import start_before_camera
from seer_client.mode3_charger import start_manual_contact_charger
from test_mode3_charger_keeper_v17 import Charger


@pytest.mark.asyncio
@pytest.mark.parametrize('goal',[0.,-19.5])
async def test_finite_mode3_starts_charger_before_camera_and_keeps_do2_off_until_pass(monkeypatch,goal):
    from test_mode3_manual_charge_v10 import context
    import seer_client.charger_app_manual as app
    c,manager,_=context(monkeypatch,manual=True)
    charger=Charger(manual=True,current=0.,started=False)
    monkeypatch.setattr(app,'read_charger_app_status',charger.read)
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    events=[]
    async def before_enable():events.append('auto-check')
    async def camera(vehicle,**kw):
        events.append('camera')
        assert charger.commands==['start_charge']
        assert (2,True) not in c.io.calls
        assert c._dock_charge_status['mode3_early_charger_start_verified']
        raise RuntimeError('TEST_CAMERA_ENDED')
    with pytest.raises(DockChargeError,match='TEST_CAMERA_ENDED'):
        await run_dock_charge(c,camera_only=True,dock_mode='marker_charge_creep',
            action_id='early',post_charge_target_dz_mm=goal,dock_runner=camera,
            before_charge_enable=before_enable)
    assert events==['auto-check','camera']
    assert charger.commands==['start_charge','stop_charge']
    assert (2,True) not in c.io.calls


def early_context(monkeypatch,**opts):
    from test_mode3_charger_keeper_v17 import setup
    c,charger=setup(monkeypatch,**opts)
    c._vx=c._vy=c._w=c._speed=0.
    c._dock_charge_camera_aligned=False
    c._dock_charge_status={'dock_mode':'marker_charge_creep','action_id':'early'}
    return c,charger


@pytest.mark.asyncio
async def test_pass_reuses_early_start_without_stop_or_second_start(monkeypatch):
    c,charger=early_context(monkeypatch)
    diagnostics={}
    await start_before_camera(c,action_id='early',remaining=lambda:100.,diagnostics=diagnostics,publish=lambda *a:None)
    assert charger.commands==['start_charge'] and not c._charging
    c._dock_charge_camera_aligned=True
    async def do2():return True
    result=await start_manual_contact_charger(c,confirm_do2=do2,verify_start=True,diagnostics=diagnostics)
    assert result['start_verified'] and charger.commands==['start_charge']
    assert not c._charging  # START readiness is separate from AMR charging proof.


@pytest.mark.asyncio
@pytest.mark.parametrize('fault', ['charger_once', 'charger_persistent', 'do2_persistent'])
async def test_pass_identifies_precontact_timeout_and_retries_status_before_forward(monkeypatch, fault):
    import seer_client.charger_app_manual as app
    import seer_client.continuous_contact as contact
    from test_mode3_manual_charge_v10 import context

    c, manager, _ = context(monkeypatch, manual=True)
    charger = Charger(manual=True)
    monkeypatch.setattr(app, 'send_charger_control', charger.send)
    c.control = SimpleNamespace(drive_native=AsyncMock())
    post_pass_reads = []

    async def camera(*args, **kwargs):
        assert charger.commands == ['start_charge']
        assert (2, True) not in c.io.calls
        if fault == 'do2_persistent':
            async def timed_out():
                raise TimeoutError('AMR IO 응답 없음')

            monkeypatch.setattr(c.io, 'query', timed_out)
            monkeypatch.setattr(contact, 'FEEDBACK_RECOVERY_S', .25)
        return SimpleNamespace(success=True)

    def read(ip, **kwargs):
        if c._dock_charge_camera_aligned:
            post_pass_reads.append(kwargs['total_timeout_s'])
            assert (2, True) in c.io.calls
            if fault == 'charger_persistent' or (fault == 'charger_once' and len(post_pass_reads) == 1):
                raise TimeoutError('timed out')
        return charger.read(ip, **kwargs)

    async def advance(vehicle, **kwargs):
        assert len(post_pass_reads) >= 2
        assert charger.commands == ['start_charge']
        assert await kwargs['check_do2']()
        vehicle._charging = True
        vehicle._charging_status_seq += 1
        return {'dz_mm': -19.5}

    monkeypatch.setattr(app, 'read_charger_app_status', read)
    motion = AsyncMock(side_effect=advance)
    monkeypatch.setattr(contact, 'run_continuous_contact', motion)

    async def run():
        return await run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
            action_id='precontact', post_charge_target_dz_mm=-19.5, dock_runner=camera,
            charging_timeout_s=100.)

    if fault == 'charger_once':
        assert 'charging=true' in await run()
        assert c._dock_charge_status['stage'] == 'CHARGING_CONFIRMED'
        motion.assert_awaited_once()
    else:
        code, operation = (
            ('MODE3_CHARGER_EARLY_STATUS_UNVERIFIED', 'CHARGER_EARLY_STATUS/19106')
            if fault == 'charger_persistent'
            else ('CONTACT_PUSH_DO2_RECOVERY_FAILED', 'DO2_FEEDBACK/API1013')
        )
        with pytest.raises(DockChargeError, match=code):
            await run()
        status = c._dock_charge_status
        assert status['error_code'] == code
        assert status['contact_elapsed_s'] == 0.
        assert f'operation={operation}' in status['message']
        assert ('timed out' if fault == 'charger_persistent' else 'AMR IO 응답 없음') in status['message']
        motion.assert_not_awaited()
        assert c.io.calls[-1] == (2, False)
        if fault == 'charger_persistent':
            assert len(post_pass_reads) >= 2
        else:
            assert not post_pass_reads
    assert all(0. < timeout <= 3. for timeout in post_pass_reads)


@pytest.mark.asyncio
async def test_early_auto_charger_prepares_manual_before_start(monkeypatch):
    c,charger=early_context(monkeypatch,manual=False)
    await start_before_camera(c,action_id='early',remaining=lambda:100.,diagnostics={},publish=lambda *a:None)
    assert charger.commands==['stop_charge','manual_mode','start_charge']
    assert charger.manual and charger.started


@pytest.mark.asyncio
async def test_motion_that_begins_during_early_charger_status_read_prevents_start(monkeypatch):
    import seer_client.charger_app_manual as app
    c,charger=early_context(monkeypatch)
    read=charger.read
    def moving(ip,**kw):
        reply=read(ip,**kw)
        c._vx=.02
        return reply
    monkeypatch.setattr(app,'read_charger_app_status',moving)
    with pytest.raises(RuntimeError,match='MODE3_EARLY_CHARGER_SAFETY_STOP'):
        await start_before_camera(c,action_id='early',remaining=lambda:100.,diagnostics={},publish=lambda *a:None)
    assert 'start_charge' not in charger.commands and charger.commands[-1]=='stop_charge'


@pytest.mark.asyncio
@pytest.mark.parametrize('stop',['cancel','emergency','blocked'])
async def test_early_inflight_start_is_drained_then_stopped_on_interruption(monkeypatch,stop):
    import seer_client.charger_app_manual as app
    c,charger=early_context(monkeypatch)
    entered,release=threading.Event(),threading.Event()
    send=charger.send
    def delayed(ip,action,**kw):
        if action=='start_charge':entered.set();assert release.wait(2.)
        return send(ip,action,**kw)
    monkeypatch.setattr(app,'send_charger_control',delayed)
    task=asyncio.create_task(start_before_camera(c,action_id='early',remaining=lambda:100.,
        diagnostics={},publish=lambda *a:None))
    try:
        async def wait():
            while not entered.is_set():await asyncio.sleep(.005)
        await asyncio.wait_for(wait(),2.)
        if stop=='cancel':task.cancel()
        elif stop=='emergency':c._emergency=True
        else:c._blocked=True
        release.set()
        with pytest.raises((RuntimeError,asyncio.CancelledError)):await task
    finally:release.set()
    assert charger.commands[-1]=='stop_charge' and not charger.started
