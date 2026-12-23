"""Maintain a real High-SOC charge stop until the next Low-SOC cycle."""
import asyncio
import math
import time
from collections.abc import Mapping
from .charge_watch_log import trace

CHECK_INTERVAL_S=2.


def restart_blocked(vehicle):
    from .dock_charge_policy import attempt_active,soc_control_enabled
    if not soc_control_enabled(vehicle):return False
    if attempt_active(vehicle):return False
    manager=getattr(vehicle,'auto_charge',None)
    if not getattr(manager,'_high_soc_stop_latched',False):return False
    from .charge_feedback import soc_fresh
    try:return not soc_fresh(vehicle) or float(getattr(vehicle,'_battery'))>float(manager.config.low_soc)
    except (TypeError,ValueError,AttributeError):return True


def guard_start(vehicle):
    if restart_blocked(vehicle):raise RuntimeError('HIGH_SOC_STOP_LATCHED: High SOC 정상 종료 · 다음 Low SOC 전 START 금지')


async def _query_output(manager):
    query=getattr(manager.client.io,'query',None)
    if not callable(query):return None
    payload=await asyncio.wait_for(query(),timeout=1.5)
    if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (0,None):return None
    values=payload.get('DO',payload.get('do'))
    if not isinstance(values,list):return None
    found=[item for item in values if isinstance(item,Mapping) and str(item.get('id'))==str(manager.config.charge_do)]
    if len(found)!=1 or found[0].get('valid',True) is not True:return None
    value=found[0].get('status')
    return value if type(value) is bool else bool(value) if type(value) is int and value in (0,1) else None


async def _monitor_dock(manager):
    try:
        await manager._update_docked_signal(at_cp=manager._at_charge_cp(),task_status=manager._task_status(),
            charging=bool(getattr(manager.client,'_charging',False)))
    except Exception as dock:
        status=getattr(manager,'_high_soc_stop_status',None)
        if isinstance(status,dict):status['dock_signal_error']=str(dock)


async def _stop_only(manager):
    """STOP is allowed during motor recovery; AUTO still waits for standstill."""
    from .dock_charge_policy import attempt_active,soc_control_enabled
    def allowed():
        return (soc_control_enabled(manager.client) and not attempt_active(manager.client)
            and not getattr(manager.client,'_dock_charge_in_progress',False))
    if not allowed():return
    from .mode3_charger import _wire_call
    from .charger_app_manual import send_charger_control
    from .webui import _SEER_CHARGER_TX_LOCK
    deadline=asyncio.get_running_loop().time()+3.
    while not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
        if asyncio.get_running_loop().time()>=deadline:raise RuntimeError('HIGH_SOC_CHARGER_BUSY: STOP 재시도 대기')
        await asyncio.sleep(.02)
    try:
        if not allowed():return
        result=await _wire_call(send_charger_control,manager.config.charger_ip,'stop_charge',
            protocol='rbk16',message_type=1001,manual_mode_for_stop=True,total_timeout_s=3.)
        if not result.get('acknowledged'):raise RuntimeError('HIGH_SOC_STOP_REJECTED')
    finally:_SEER_CHARGER_TX_LOCK.release()


@trace('HIGH_SOC', manager=True)
async def tick(manager):
    c=manager.client
    from .dock_charge_policy import attempt_active,soc_value,mark_high_stop,soc_control_enabled
    if not soc_control_enabled(c):
        manager._high_soc_stop_status=dict(state='DISABLED',updated_at=time.time(),
            message='Auto Charge OFF · Low/High SOC 충전 제어 안 함 · 도킹/수동/모터 복원 유지')
        return False
    if attempt_active(c):
        manager._high_soc_stop_status=dict(state='DEFERRED_UNTIL_DOCK_COMPLETE',updated_at=time.time())
        return False
    from .charge_feedback import refresh_soc,read_charging,soc_fresh
    await refresh_soc(manager)
    if not soc_control_enabled(c) or attempt_active(c):return False
    try:soc=float(soc_value(c));low=float(manager.config.low_soc);high=float(manager.config.high_soc)
    except (TypeError,ValueError,AttributeError):return False
    if not getattr(c,'_battery_known',False) or not math.isfinite(soc) or not 0.<=soc<=100.:return False
    latched=getattr(manager,'_high_soc_stop_latched',False)
    if latched and soc<=low and soc_fresh(c):
        manager._high_soc_stop_latched=False
        manager._high_soc_stop_status=dict(state='NEW_LOW_SOC',soc=soc,high_soc=high,updated_at=time.time())
        return False
    if not latched and (not soc_fresh(c) or soc<high):return False
    # Preserve the established insertion policy: a genuinely running dock
    # finishes its endpoint first. Stale ownership after completion is cleared.
    if getattr(c,'_dock_charge_in_progress',False):return False
    from .mode3_output_guard import release_mode3_output
    release_mode3_output(c);c._mode3_camera_motion_owned=False
    if not latched:
        # Preserve an active charging cycle's physical evidence before the
        # latch clears its CP/dock state.
        restore_required=bool(manager._auto_cycle_active or manager._dock_charge_verified
            or manager._cp_charge_started or manager._at_charge_cp()
            or getattr(c,'_charging',False) or manager._actual_do_state(manager.config.charge_do) is True)
        mark_high_stop(c)
        manager._high_soc_restore_required=restore_required
        task=manager._dock_charge_task
        completed_dock=bool((getattr(c,'_dock_soc_policy',{}) or {}).get('completed'))
        if task is not None and task is not asyncio.current_task() and not completed_dock:
            await manager._cancel_auto_dock_charge()
        manager._cp_charge_started=False;manager._cp_charge_retry_at=0.
        manager._move_requested=False;manager._arrived_via_auto_move=False;manager._next_move_retry_at=0.
        manager._dock_charge_retry_at=0.;manager._dock_charge_fault_latched=False;manager._dock_charge_last_error=''
    from .dock_motor_charger_hold import cancel
    cancel(c,'HIGH_SOC')
    outputs=getattr(getattr(c,'motor_recovery',None),'outputs',None)
    if outputs is not None and outputs.active and 2 in outputs.targets:outputs.targets[2]=False
    # An explicit departure already owns STOP/AUTO and must still release DO5.
    if manager._external_departure_override or manager._charger_cp_departure_requested:return False
    if time.monotonic()-getattr(manager,'_high_soc_check_at',-float('inf'))<CHECK_INTERVAL_S:
        if c.is_connected() and not getattr(getattr(c,'motor_recovery',None),'active',False):await _monitor_dock(manager)
        return True
    manager._high_soc_check_at=time.monotonic()
    previously_verified=(getattr(manager,'_high_soc_stop_status',{}) or {}).get('state')=='VERIFIED'
    status=dict(state='CHECKING',soc=soc,high_soc=high,latched=True,updated_at=time.time(),
        restart_count=getattr(manager,'_high_soc_restart_count',0))
    manager._high_soc_stop_status=status
    try:
        if not c.is_connected():
            if manager.config.charger_ip:await _stop_only(manager)
            status.update(state='WAIT_AMR_FEEDBACK',message='High SOC 충전기 STOP 요청 · AMR 연결 후 DO2/AUTO 실상태 재확인')
            return True
        actual=await _query_output(manager)
        if not soc_control_enabled(c) or attempt_active(c) or getattr(c,'_dock_charge_in_progress',False):return False
        if actual is True:manager._high_soc_restore_required=True
        if actual is not False:
            manager._charge_do_state=None;manager._high_soc_off_sent=False
        recovery=getattr(c,'motor_recovery',None)
        if getattr(recovery,'active',False):
            await c.io.set_do(manager.config.charge_do,False)
            if manager.config.charger_ip:await _stop_only(manager)
            status.update(state='WAIT_MOTOR_RECOVERY',message='High SOC STOP 우선 · 모터복구 후 AUTO/실출력 재확인')
            return True
        if manager._high_soc_restore_done and manager.config.charger_ip:
            from .charger_app_manual import read_charger_app_status
            from .mode3_charger import _wire_call
            from .webui import _charger_status_fields,_charger_auto_mode_verified,_charger_is_stopped
            payload=await _wire_call(read_charger_app_status,manager.config.charger_ip,
                connect_timeout_s=.5,response_timeout_s=1.,total_timeout_s=2.)
            physical,initial=_charger_status_fields(payload);status['charger_readback']=physical
            charger_auto=_charger_auto_mode_verified(physical)
            charger_stopped=_charger_is_stopped(physical,initial)
            healthy=charger_auto and charger_stopped
            if not healthy:
                manager._high_soc_restore_done=False;manager._high_soc_restore_retry_at=0.
                manager._high_soc_restart_count=getattr(manager,'_high_soc_restart_count',0)+1
                status['restart_count']=manager._high_soc_restart_count
                from .charge_watch_log import record
                record(c,'HIGH_SOC_RECHECK',dict(charger_readback=dict(physical),charger_auto_mode=charger_auto,
                    charger_stopped=charger_stopped,do_state=actual,restart_count=status['restart_count']))
                manager.record_charge_off('HIGH_SOC_RECHARGE_DETECTED','High SOC 종료 뒤 충전 출력/모드 재발 · STOP/AUTO 재전송')
        await manager._finish_high_soc_charge()
        if not soc_control_enabled(c) or attempt_active(c) or getattr(c,'_dock_charge_in_progress',False):return False
        # A charger AUTO/0A readback and an acknowledged DO write do not prove
        # that the AMR has stopped drawing charge. Read its live API1007 too.
        reader=getattr(getattr(c,'status_service',None),'get_battery',None)
        require_live_feedback=callable(reader) or hasattr(c,'_charging_status_at')
        amr_charging=None
        if require_live_feedback:
            try:amr_charging=await read_charging(c)
            except Exception as exc:status['amr_read_error']=str(exc) or type(exc).__name__
        status['amr_charging']=amr_charging
        if not soc_control_enabled(c) or attempt_active(c) or getattr(c,'_dock_charge_in_progress',False):return False
        if previously_verified and (actual is True or amr_charging is True):
            from .charge_watch_log import record
            record(c,'HIGH_SOC_SIGNAL_REAPPEARED',dict(do_state=actual,amr_charging=amr_charging))
        if amr_charging is True:
            manager._high_soc_restore_required=True
            manager._high_soc_off_sent=False
        if manager.config.charger_ip and manager._high_soc_restore_required and (
                amr_charging is True or not manager._high_soc_restore_done):
            # The STOP retry must not wait for standstill or the AUTO retry backoff.
            await _stop_only(manager)
        # IO is verified after the OFF write as well; a local OFF cache alone
        # cannot confirm that the physical relay accepted the request.
        after=await _query_output(manager)
        if not soc_control_enabled(c) or attempt_active(c) or getattr(c,'_dock_charge_in_progress',False):return False
        stopped=after is False and (amr_charging is False or not require_live_feedback)
        charger_stopped=manager._high_soc_restore_done or not manager.config.charger_ip
        message='AMR 충전 종료 실상태 확인 · DO2 OFF'
        if not (stopped and charger_stopped):
            pending=[]
            if after is not False:pending.append('DO2 OFF 실출력 미확인')
            if require_live_feedback and amr_charging is not False:
                pending.append('AMR charging=true' if amr_charging else 'AMR 최신 충전 상태 미확인')
            if not charger_stopped:
                pending.append(getattr(manager,'_charger_restore_status','') or '충전기 STOP/AUTO 확인 대기')
            message='High SOC 충전 종료 재확인 · '+' · '.join(pending)
        status.update(state='VERIFIED' if stopped and charger_stopped else 'WAIT_VERIFY',
            do_state=after,message=message)
        manager._set_decision_reason(message)
        manager._auto_cycle_active=False;manager._dock_charge_verified=False
        await _monitor_dock(manager)
    except asyncio.CancelledError:raise
    except Exception as exc:
        status.update(state='WAIT_RETRY',message=str(exc) or type(exc).__name__)
        manager._set_decision_reason('High SOC 종료 실상태 재확인 대기 · '+status['message'])
        if not soc_control_enabled(c) or attempt_active(c) or getattr(c,'_dock_charge_in_progress',False):return False
        try:await asyncio.wait_for(c.io.set_do(manager.config.charge_do,False),timeout=1.5)
        except Exception as output:status['do_off_error']=str(output)
        try:
            if manager.config.charger_ip:await _stop_only(manager)
        except Exception as stop:status['stop_error']=str(stop)
    finally:
        status['updated_at']=time.time()
        key=tuple(status.get(name) for name in ('state','do_state','amr_charging','restart_count','message'))
        now=time.monotonic()
        if key!=getattr(manager,'_high_soc_log_key',None) or now>=getattr(manager,'_high_soc_log_next',0.):
            manager._high_soc_log_key=key
            manager._high_soc_log_next=now+60.
            from .charge_watch_log import record
            record(c,'HIGH_SOC_WATCH',dict(status))
    return True
