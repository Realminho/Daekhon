"""SOC decisions start after a charge-confirmed docking, shared with motor restore."""
import asyncio
import math
import time
import uuid
from functools import wraps
from collections.abc import Mapping


def soc_control_enabled(vehicle):
    """The Auto Charge checkbox owns all Low/High-SOC charge decisions."""
    config=getattr(getattr(vehicle,'auto_charge',None),'config',None)
    return bool(getattr(config,'enabled',False))


def attempt_active(vehicle):
    item=getattr(vehicle,'_dock_soc_policy',None)
    if not isinstance(item,dict) or not item.get('active'):return False
    flight=getattr(vehicle,'_dock_flight_status',{}) or {}
    return not (item.get('session') and flight.get('session')==item['session'] and flight.get('kind')=='CP_CHARGE')


def maintaining(vehicle):
    item=getattr(vehicle,'_dock_soc_policy',None)
    return bool(isinstance(item,dict) and item.get('completed') and item.get('maintain') and not item.get('active'))


def end_hold(vehicle,reason):
    item=getattr(vehicle,'_dock_soc_policy',None)
    if isinstance(item,dict):item.update(maintain=False,end_reason=reason,updated_at=time.time())


def begin(vehicle,*,source,session=''):
    old=getattr(vehicle,'_dock_soc_policy',None)
    if isinstance(old,dict) and old.get('active'):return old,False
    manager=getattr(vehicle,'auto_charge',None)
    if manager is not None:
        # A newly accepted Dock replaces the previous cycle's SOC end latch.
        # Explicit STOP/departure/physical safety still have their own guards.
        manager._high_soc_stop_latched=False
        manager._high_soc_restore_required=False;manager._high_soc_restore_done=False
        manager._high_soc_restore_retry_at=0.;manager._high_soc_off_sent=False
        if source!='AUTO_CHARGE':manager._operator_charge_stop=False
        from .dock_motor_charger_hold import cancel
        cancel(vehicle,'NEW_DOCK_REQUEST')
    item=dict(id=uuid.uuid4().hex,source=source,session=session,active=True,completed=False,
        maintain=False,state='DOCKING',started_at=time.time(),updated_at=time.time(),
        message='도킹/충전 신호 완료 확인 전 SOC 충전 종료 판단 보류')
    vehicle._dock_soc_policy=item
    vehicle._motor_restore_soc_sample={}
    return item,True


def soc_value(vehicle):
    try:value=float(vehicle._battery)
    except (AttributeError,TypeError,ValueError):value=None
    if value is not None and (not math.isfinite(value) or not 0. <= value <= 100.):
        value = None
    sample=getattr(vehicle,'_motor_restore_soc_sample',{}) or {}
    stamp=float(sample.get('sampled_at',0.) or 0.)
    accepted=float(getattr(vehicle,'_battery_last_accepted_at',0.) or 0.)
    if sample.get('valid') and 0. <= time.monotonic()-stamp <= 3.:
        if stamp > accepted or value is None:
            value = sample['soc']
        elif stamp == accepted:
            # The two observations can share a Windows clock tick. In a tie,
            # neither observation may hide a High SOC stop from the other.
            value = max(value, sample['soc'])
    return value if value is not None and math.isfinite(value) and 0.<=value<=100. else None


def charge_intent(vehicle):
    hold=getattr(vehicle,'_dock_motor_charger_hold',{}) or {}
    manager=getattr(vehicle,'auto_charge',None)
    return bool(maintaining(vehicle) or getattr(manager,'_dock_charge_verified',False)
        or getattr(manager,'_cp_charge_started',False)
        or getattr(manager, '_low_soc_cp_retry_pending', None)
        or hold.get('armed') and (hold.get('charger_start_requested') or hold.get('charging_seen')))


def high_due(vehicle):
    if not soc_control_enabled(vehicle):return False
    if attempt_active(vehicle):return False
    manager=getattr(vehicle,'auto_charge',None);config=getattr(manager,'config',None)
    value=soc_value(vehicle)
    try:high=float(config.high_soc)
    except (AttributeError,TypeError,ValueError):return False
    return bool(value is not None and value>=high and (getattr(config,'enabled',False)
        or maintaining(vehicle) or charge_intent(vehicle) or getattr(manager,'_high_soc_stop_latched',False)))


def mark_high_stop(vehicle):
    if not soc_control_enabled(vehicle):return
    if attempt_active(vehicle):return
    manager=getattr(vehicle,'auto_charge',None)
    if manager is None:return
    was=getattr(manager,'_high_soc_stop_latched',False)
    manager._high_soc_stop_latched=True;manager._high_soc_check_at=-float('inf')
    manager._high_soc_restore_required=True;manager._high_soc_restore_done=False
    manager._high_soc_restore_retry_at=0.;manager._high_soc_off_sent=False
    manager._dock_charge_verified=False;manager._cp_charge_started=False;manager._auto_cycle_active=False
    outputs=getattr(getattr(vehicle,'motor_recovery',None),'outputs',None)
    if outputs is not None and 2 in outputs.targets:outputs.targets[2]=False
    end_hold(vehicle,'HIGH_SOC')
    from .dock_motor_charger_hold import cancel
    cancel(vehicle,'HIGH_SOC')
    if not was and callable(getattr(manager,'record_charge_off',None)):
        manager.record_charge_off('HIGH_SOC','도킹 완료/모터 복원 SOC 재확인 · High 도달 · 충전 종료 우선')


def motor_decision(vehicle):
    manager=getattr(vehicle,'auto_charge',None)
    if (getattr(manager,'_external_departure_override',False) or getattr(manager,'_charger_cp_departure_requested',False)
            or getattr(manager,'_operator_charge_stop',False)):return 'STOP_END'
    if attempt_active(vehicle):return 'DOCKING'
    # Restore only an existing session's intent. With SOC control OFF neither
    # a High latch nor a missing SOC may turn that intent into a STOP.
    if not soc_control_enabled(vehicle):
        return 'KEEP' if charge_intent(vehicle) else 'NOT_CHARGING'
    if high_due(vehicle) or getattr(manager,'_high_soc_stop_latched',False):return 'STOP_HIGH'
    if not charge_intent(vehicle):return 'NOT_CHARGING'
    sample=getattr(vehicle,'_motor_restore_soc_sample',{}) or {}
    if sample and not sample.get('valid'):return 'WAIT_SOC'
    from .charge_feedback import soc_fresh
    valid_sample=bool(sample.get('valid') and 0.<=time.monotonic()-float(sample.get('sampled_at',0.))<=3.)
    return 'KEEP' if valid_sample or soc_fresh(vehicle) else 'WAIT_SOC'


async def refresh_soc(vehicle):
    """Read API1007 before restoration; a missing SOC never authorizes START."""
    if not soc_control_enabled(vehicle):
        manager=getattr(vehicle,'auto_charge',None)
        decision=motor_decision(vehicle)
        if manager is not None:
            manager._motor_restore_soc_decision=dict(decision=decision,soc_control_enabled=False,
                reason='Auto Charge OFF · SOC 제어 제외 · 기존 충전 의도만 복원')
        return decision
    if attempt_active(vehicle) or not charge_intent(vehicle):return motor_decision(vehicle)
    reader=getattr(getattr(vehicle,'status_service',None),'get_battery',None)
    if not callable(reader):return motor_decision(vehicle)
    sample=dict(valid=False,sampled_at=time.monotonic(),reason='API1007 SOC 확인 대기')
    vehicle._motor_restore_soc_sample=sample
    try:
        stable=[]
        for _ in range(3):
            payload=await asyncio.wait_for(reader(),timeout=1.5)
            if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (0,None):raise ValueError('API1007 응답 오류')
            raw=payload.get('battery_level')
            if type(raw) is bool or raw is None:raise ValueError('API1007 battery_level 미수신')
            value=float(raw);value=value*100. if 0.<=value<=1. else value
            if not math.isfinite(value) or not 0.<=value<=100.:raise ValueError('API1007 유효 SOC 미수신')
            previous=soc_value(vehicle)
            stable.append(value)
            if previous is None or abs(value-previous)<=3. or len(stable)==3 and max(stable)-min(stable)<=.5:
                sample.update(valid=True,soc=value,sampled_at=time.monotonic(),source='API1007',reason='최신 SOC 확인')
                break
        if not sample['valid']:raise ValueError('API1007 SOC 변화 안정화 미확인')
    except asyncio.CancelledError:raise
    except Exception as exc:sample.update(valid=False,sampled_at=time.monotonic(),reason=str(exc))
    decision=motor_decision(vehicle)
    if decision=='STOP_HIGH':mark_high_stop(vehicle)
    manager=getattr(vehicle,'auto_charge',None)
    if manager is not None:manager._motor_restore_soc_decision=dict(sample,decision=decision,high_soc=manager.config.high_soc)
    return decision


def guard_motor_start(vehicle):
    decision=motor_decision(vehicle)
    if decision=='STOP_HIGH':mark_high_stop(vehicle)
    if decision not in {'KEEP','DOCKING','NOT_CHARGING'}:
        raise RuntimeError('MOTOR_CHARGE_POLICY_'+decision+': 도킹 완료 후 SOC/종료 의도 재확인 · START 보류')


async def existing_cp_charge(vehicle):
    manager=getattr(vehicle,'auto_charge',None)
    if (manager is None or not getattr(vehicle,'_charging',False)
            or not manager._at_charge_cp() or not manager._robot_stopped()):return None
    from .direct_charge_confirmation import confirm
    result=await confirm(manager)
    manager._dock_charge_verified=True;manager._manual_dock_charge_signal_armed=True
    await manager._update_docked_signal(at_cp=True,task_status=manager._task_status(),charging=True)
    return result


async def finish(vehicle,item,result=None,error=None):
    if getattr(vehicle,'_dock_soc_policy',None) is not item:return
    from .dock_coordination import charging_complete
    completed=error is None and charging_complete(result)
    item.update(active=False,completed=completed,maintain=completed,state='CHARGING' if completed else 'ENDED',updated_at=time.time())
    if not completed:return
    manager=getattr(vehicle,'auto_charge',None)
    if manager is None:return
    if not soc_control_enabled(vehicle):
        item.update(message='도킹/charging 완료 · Auto Charge OFF · SOC에 따른 충전 시작/종료 안 함',updated_at=time.time())
        return
    manager._high_soc_stop_latched=False
    await refresh_soc(vehicle)
    if high_due(vehicle) or getattr(manager,'_high_soc_stop_latched',False):
        from .high_soc_watch import tick
        if callable(getattr(manager,'_finish_high_soc_charge',None)):await tick(manager)
        item.update(state='HIGH_SOC_STOP',message='도킹/charging 완료 확인 후 High SOC 충전 종료',updated_at=time.time())
    else:item.update(message='도킹/charging 완료 · High 미만 충전 유지',updated_at=time.time())


def docking_attempt(function):
    @wraps(function)
    async def wrapped(vehicle,*args,**kwargs):
        item,owned=begin(vehicle,source='CAMERA_ACTION')
        try:
            result=await function(vehicle,*args,**kwargs)
        except BaseException as exc:
            if owned:await finish(vehicle,item,error=exc)
            raise
        if owned:await finish(vehicle,item,result=result)
        return result
    return wrapped


async def alignment_operation(vehicle,runner,**kwargs):
    """Defer SOC for standalone LIVE modes without adding charging or motion."""
    if not kwargs.get('live'):return await runner(vehicle,**kwargs)
    item,owned=begin(vehicle,source='CAMERA_ALIGNMENT')
    try:
        result=await runner(vehicle,**kwargs)
    except BaseException as exc:
        if owned:await finish(vehicle,item,error=exc)
        raise
    if owned:
        confirmed=bool(getattr(result,'success',False) and getattr(vehicle,'_charging',False))
        await finish(vehicle,item,result='dock_charge 완료: charging=true 확인' if confirmed else None)
    return result
