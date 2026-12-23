"""Restore this motor incident, then retire it after five seconds of charging.

Only a retained same-session DO2/START intent is watched. It cannot create a
charging session from an unrelated motor fault or override HighSOC/departure/
user STOP/physical safety. Every restore still uses fresh IO/charger readback.
"""
import asyncio
import time

CONFIRM_CHARGING_S=5.


def _complete_if_stable(r,hold,actual):
    from .dock_motor_charger_hold import _publish
    c=r.client;now=time.monotonic()
    age=now-float(getattr(c,'_charging_status_at',0.) or 0.)
    good=(actual.get(2) is True and getattr(c,'_charging',None) is True
        and 0.<=age<=3. and now-float(hold.get('post_restore_last_verified',-float('inf')))<=1.5)
    if not good:
        hold['post_restore_good_since']=None
        return False
    if hold.get('post_restore_good_since') is None:hold['post_restore_good_since']=now
    if now-hold['post_restore_good_since']<CONFIRM_CHARGING_S:return False
    # Keep the original charging-session intent for a *new* motor incident,
    # but end all output/START restoration for this fault serial. No OFF here.
    hold.update(retained=False,state='ARMED',restoration_completed=True,
        finished_fault_serial=r.fault_serial,restoration_finished_at=time.time(),
        message='실제 충전 5초 연속 확인 · 이번 모터 복구 충전 복원 종료 · 이후 ON/START 재전송 안 함')
    # A proven healthy, completed incident must not suppress a genuinely new
    # alarm with the previous incident's retry/cooldown latch.
    r.attempted=False
    r.last_attempt=-float('inf')
    _publish(c,hold)
    r._publish('RECOVERED',hold['message'],charge_maintenance=dict(state='COMPLETE',
        confirmation_s=CONFIRM_CHARGING_S,finished_fault_serial=r.fault_serial,updated_at=time.time()))
    return True


async def tick(r):
    c=r.client
    if r.active or r._closing or r.abort_requested or getattr(c,'_motor_recovery_hold',False):return
    if getattr(c,'_motor_fault_present',False):return
    from .dock_motor_charger_hold import _current,allowed,_guard,restore_do2_intent,restore_after_motor_recovery
    hold=_current(c)
    if not hold or not hold.get('retained') or hold.get('state') not in {'VERIFIED','RETAINED','UNCONFIRMED'}:return
    if hold.get('restoration_completed'):return
    if not (hold.get('do2_on_requested') or hold.get('charger_start_requested')):return
    from .dock_charge_policy import refresh_soc
    decision=await refresh_soc(c)
    if decision=='STOP_HIGH':
        from .high_soc_watch import tick as stop_high
        await stop_high(c.auto_charge)
        return
    if decision in {'STOP_END','WAIT_SOC'}:return
    if not allowed(c,hold):return
    if any(getattr(c,k,None) is not False for k in ('_physical_emergency','_soft_emergency','_driver_emergency')):return
    if time.monotonic()-getattr(r,'_charge_watch_at',-float('inf'))<1.:return
    r._charge_watch_at=time.monotonic()
    previous_task=r.task
    r.task=asyncio.current_task() # Same single-owner gates as primary restoration.
    epoch=getattr(c,'_motor_recovery_epoch',0)
    try:
        _guard(c,hold)
        await r._safe_and_stopped(samples=1)
        from .motor_recovery_outputs import read_outputs
        actual=read_outputs(await r._command('query_io'))
        if _complete_if_stable(r,hold,actual):return
        do2_lost=hold.get('do2_on_requested') and actual.get(2) is False
        charge_lost=hold.get('charger_start_requested') and getattr(c,'_charging',None) is False
        pending=bool(hold.get('do2_restart_required') or hold.get('state')=='UNCONFIRMED')
        physical_due=hold.get('charger_start_requested') and time.monotonic()-getattr(r,'_charger_readback_at',-float('inf'))>=1.
        if not do2_lost and not charge_lost and not pending and not physical_due:return
        r._charger_readback_at=time.monotonic()
        _guard(c,hold)
        # Unknown IO never guesses ON. A confirmed same-session intent is
        # verified by the existing API1013/6001 restoration handshake below.
        hold.update(state='RETAINED',message='0x2000 복구 후 충전/DO2 끊김 감지 · 정상 종료 조건 확인 후 복원')
        if do2_lost:
            r.outputs.active=True
            restore_do2_intent(c,r.outputs)
            await r.outputs.restore()
        charger=await restore_after_motor_recovery(c)
        _guard(c,hold)
        if charger is True and _complete_if_stable(r,hold,actual):return
        state='VERIFIED' if charger is True else 'WAITING' if charger is False else 'NOT_APPLICABLE'
        r._publish('RECOVERED','모터 복구 완료 · '+('DO2/충전기 실제 충전 확인' if charger is True else '충전 START/실제 충전 확인 대기')+' · 주행 재개 없음',
            charge_maintenance=dict(state=state,do2_was_off=bool(do2_lost),charging_was_lost=bool(charge_lost),
                                    charger_readback=charger,updated_at=time.time()))
    except asyncio.CancelledError:raise
    except Exception as exc:
        r._publish('RECOVERED','모터 복구 완료 · 충전/DO2 재확인 대기 · '+(str(exc) or type(exc).__name__),
            charge_maintenance=dict(state='WAITING',reason=str(exc) or type(exc).__name__,updated_at=time.time()))
    finally:
        if epoch==getattr(c,'_motor_recovery_epoch',0):r.outputs.finish()
        r.task=previous_task
        c.status_service._refresh_safety_cache()
