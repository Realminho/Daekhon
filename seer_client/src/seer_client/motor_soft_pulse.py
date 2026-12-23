"""Bounded, stopped 0x2000 reset using only a software-stop pulse we own.

Physical/pre-existing operator stops are never released. No motion or task resume
is issued. Software pulse ownership also identifies charge-preserving cleanup;
it does not permit positive output writes through an active hardware interlock.
"""
import asyncio
import math
import time
import re
from .motor_recovery import MotorRecoveryError,fault_motors,diagnostic_value,alarm_code
from .motor_feedback import healthy,fault_scope
from .protocol import ApiNumber

ATTEMPTS=3
INITIAL_DELAY_S=5.
HOLD_S=5.
VERIFY_S=15.
POLL_S=.15


def owns_stop(vehicle):
    r=getattr(vehicle,'motor_recovery',None)
    p=getattr(vehicle,'_motor_soft_pulse',None)
    return bool(r is not None and isinstance(p,dict) and r.active
        and (not r.abort_requested or p.get('cleanup_release')) and not r._closing
        and p.get('state') in {'PRESSING','HELD','RELEASING'}
        and p.get('operator_serial')==r.operator_stop_serial
        and p.get('epoch')==getattr(vehicle,'_motor_recovery_epoch',None)
        and (getattr(vehicle,'_physical_emergency',None) is False
             or p.get('emergency_while_owned_soft') or p.get('cleanup_release')))


def write_allowed(vehicle,desired):
    """Runs inside the OTHER connection lock immediately before API6004 send."""
    r=vehicle.motor_recovery;r.refresh_settings(force=True)
    p=getattr(vehicle,'_motor_soft_pulse',{})
    if not owns_stop(vehicle) or not r.owns_current_task():return False
    if desired:return p.get('state')=='PRESSING'
    return bool(p.get('state')=='RELEASING' and getattr(vehicle,'_soft_emergency',None) is True
        and time.monotonic()<=p.get('release_permit_until',0.))


def check(r):
    r.refresh_settings(force=True)
    if r.abort_requested or r._closing:
        raise MotorRecoveryError('PULSE_OPERATOR_STOP: 사용자 정지/자동복구 해제/종료 · 자동 해제 중단')
    if getattr(r.client,'_blocked',False):raise MotorRecoveryError('PULSE_BLOCKED: 안전 차단 · 자동 해제 중단')


async def safety(r,expected_soft,*,settle_s=0.):
    until=time.monotonic()+settle_s
    while True:
        check(r)
        data=await r._command('query_emergency')
        r.client.status_service.apply(ApiNumber.STATUS_EMERGENCY,data)
        check(r)
        r.client._motor_recovery_status['safety_inputs']={k:data.get(k,'미수신') for k in ('emergency','driver_emc','soft_emc')}
        p=getattr(r.client,'_motor_soft_pulse',{})
        owned_on=bool(expected_soft and p.get('on_acknowledged')
            and p.get('operator_serial')==r.operator_stop_serial
            and p.get('epoch')==getattr(r.client,'_motor_recovery_epoch',None))
        if (type(data.get('emergency')) is not bool or data['emergency'] and not owned_on
                or type(data.get('soft_emc')) is not bool or type(data.get('driver_emc')) is not bool):
            r.abort_requested=True
            flags={key:data.get(key,'미수신') for key in ('emergency','driver_emc','soft_emc')}
            raise MotorRecoveryError(f'PULSE_ESTOP_OWNERSHIP_LOST: 물리/사용자 비상정지 또는 신호 미확인 {flags} · 자동 해제 안 함')
        if data['soft_emc'] is expected_soft:
            if owned_on and data['emergency']:p['emergency_while_owned_soft']=True
            break
        if time.monotonic()<until:
            await asyncio.sleep(.03)
            continue
        r.abort_requested=True
        raise MotorRecoveryError('PULSE_ESTOP_OWNERSHIP_LOST: 요청한 소프트정지 실상태 미확인 · 자동 해제 안 함')
    if expected_soft and not owns_stop(r.client):
        raise MotorRecoveryError('PULSE_ESTOP_OWNERSHIP_LOST: 복구가 건 소프트정지 소유 확인 실패')
    return data


async def stopped(r):
    check(r)
    data=await r._command('query_speed')
    check(r)
    try:values=[float(data[k]) for k in ('vx','vy','w')]
    except (KeyError,TypeError,ValueError):raise MotorRecoveryError('PULSE_SPEED_UNCONFIRMED: API1005 실정지 응답 미확인') from None
    if not all(math.isfinite(v) and abs(v)<=cap for v,cap in zip(values,(.001,.001,.005))):
        measured={key:diagnostic_value(data.get(key,'미수신')) for key in ('vx','vy','w')}
        raise MotorRecoveryError(f'PULSE_MOVING: API1005 실제 정지 미확인 {measured} · 자동 해제 중단')
    r.client.status_service.apply(ApiNumber.STATUS_SPEED,data)


async def scope(r,names):
    alarms=await r._alarms()
    rows=await r._motor_rows(r._names())
    try:
        remaining=fault_motors(alarms,r._names())
    except MotorRecoveryError as exc:
        # Only a previously exact, known incident can use controller motor
        # readback when the human-readable 52135 description changes mid-reset.
        # Other alarm codes, fatal errors, non-2000 motor bits and new motors
        # remain vetoes. A lingering 52135 still prevents success in verify.
        codes=re.findall(r'0x([0-9a-fA-F]+)\b',str(alarms))
        if (set(names)!=set(getattr(r,'_owned_names',())) or not names
                or not isinstance(alarms.get('errors'),list) or not alarms['errors']
                or alarms.get('fatals')!=[]
                or any(alarm_code(e)!=52135 for e in alarms['errors'])
                or any(int(code,16) not in (0,0x2000) for code in codes)
                or any(row['error_code'] not in (0,0x2000) or row['err'] and name not in names
                       for name,row in rows.items())):
            raise
        remaining=tuple(names)
        r.client._motor_recovery_status['alarm_description_fallback']=dict(
            reason=str(exc),alarms=diagnostic_value(alarms),motor_feedback=diagnostic_value(rows),
            validated_incident_motors=list(names),note='같은0x2000사건의 실제1040대조 · 52135가 남으면 성공처리 안 함')
    extra=sorted(set(remaining)-set(names))
    r.client._motor_recovery_status['scope_check']=dict(
        initial_fault_motors=r.client._motor_recovery_status.get('initial_fault_motors',[]),
        recovery_group=list(names),current_alarm_motors=list(remaining),unexpected_motors=extra,
        motor_feedback=diagnostic_value(rows))
    if extra:
        raise MotorRecoveryError(f'PULSE_SCOPE_CHANGED: 복구 그룹 {list(names)} 밖 모터 {extra} · 현재 알람 {list(remaining)} · 자동 해제 안 함')
    p=getattr(r.client,'_motor_soft_pulse',{})
    own_cycle=(isinstance(p,dict) and p.get('epoch')==getattr(r.client,'_motor_recovery_epoch',None)
        and p.get('operator_serial')==r.operator_stop_serial and r.active and not r.abort_requested)
    # Our global software stop can assert EMC on healthy motors too. Error scope
    # stays strict; real EMC bits must all clear before success in verify().
    scoped={name:dict(row,emc=False) if own_cycle and name not in names else row for name,row in rows.items()}
    fault_scope(scoped,names)
    return alarms,rows,remaining


async def drain_old_dock(r):
    await r._command('stop')
    await r._command('cancel_task')
    until=time.monotonic()+3.
    while (getattr(r.client,'_dock_charge_in_progress',False)
            or getattr(r.client,'_mode3_camera_motion_owned',False)):
        check(r)
        if time.monotonic()>=until:raise MotorRecoveryError('PULSE_OLD_DOCK_ACTIVE: 기존 도킹 종료 미확인 · 소프트정지 미실행')
        await asyncio.sleep(.05)


async def pulse(r,names,attempt):
    await safety(r,False) # Never release a stop that existed before this routine.
    await stopped(r);await stopped(r)
    await scope(r,names)
    check(r)
    p=dict(state='PRESSING',operator_serial=r.operator_stop_serial,
        epoch=getattr(r.client,'_motor_recovery_epoch',None),attempt=attempt,issued_at=time.time())
    r.client._motor_soft_pulse=p
    r._publish('SOFT_ESTOP_ON','복구 소유 소프트 비상정지 ON · 충전기/DO2 기존 상태 보존')
    await r._command('set_soft_emergency',status=True)
    p.update(on_acknowledged=True,on_ack_mono=time.monotonic())
    await safety(r,True,settle_s=.75)
    p['state']='HELD';pressed=time.monotonic()
    p['confirmed_on_at']=time.time()
    r._publish('SOFT_ESTOP_HOLD',f'소프트 비상정지 {HOLD_S:g}초 유지 · 사용자 정지 감시',pulse_hold_s=HOLD_S)
    while time.monotonic()-pressed<HOLD_S:
        check(r)
        if not owns_stop(r.client):raise MotorRecoveryError('PULSE_ESTOP_OWNERSHIP_LOST: 소프트정지 자동 해제 권한 상실')
        await asyncio.sleep(min(.05,max(.001,HOLD_S-(time.monotonic()-pressed))))
    from .motor_pulse_release import release
    # A changed fault still fails this cycle, but finally returns our soft
    # signal to OFF independently of that inspection's outcome.
    await scope(r,names)
    flags=await release(r)
    if flags['emergency'] is not False:
        raise MotorRecoveryError('PULSE_PHYSICAL_STOP_REMAINS: 소프트정지 OFF 실확인 · emergency 입력 남음 · 물리정지 자동 해제/주행 재개 안 함')


async def verify(r,names):
    until=asyncio.get_running_loop().time()+VERIFY_S
    last={}
    while True:
        check(r)
        left=until-asyncio.get_running_loop().time()
        final=left<=0
        try:
            # Observe throughout the requested 15s stabilization interval.
            # Do not accept an early transient CLEAR sample as final recovery.
            async with asyncio.timeout(6.):
                flags=await safety(r,False)
                await stopped(r)
                alarms,rows,remaining=await scope(r,names)
                disabled=any(alarm_code(item)==54025 for item in alarms.get('warnings',[]))
                last=dict(alarms=diagnostic_value(alarms),motors=diagnostic_value(rows),safety=flags,disabled_warning=disabled)
                r.client._motor_recovery_status['verification_readback']=last
                ok=not remaining and healthy(rows) and flags['driver_emc'] is False and not disabled
                r.client._motor_recovery_status['verification_remaining_s']=round(max(0.,left),2)
                if final and ok:
                    r.client._motor_recovery_status['enable_feedback']=dict(motor_enabled=True,
                        source='API1040+API1012+API1050',motors=diagnostic_value(rows),driver_emc=False)
                    return True,last
                if final:return False,last
        except TimeoutError:
            last['feedback_error']='검증 실응답 6초 제한 초과'
            if final:return False,last
        except (MotorRecoveryError,OSError) as exc:
            if isinstance(exc,MotorRecoveryError) and not str(exc).startswith('query_'):raise
            last['feedback_error']=str(exc) or type(exc).__name__
            if final:return False,last
        await asyncio.sleep(min(POLL_S,max(.001,until-asyncio.get_running_loop().time())))


async def run(r,names):
    history=[];attempt=0
    try:
        r._publish('STOPPING','52135/0x2000 감지 · 기존 주행 취소/실정지 확인',
            strategy='soft_estop_pulse',max_attempts=ATTEMPTS,retry_until_driver_clear=False,
            pulse_hold_s=HOLD_S,verification_timeout_s=VERIFY_S,attempt_history=[])
        await drain_old_dock(r)
        r._publish('RECOVERY_DELAY',f'0x2000 감지 후 {INITIAL_DELAY_S:g}초 대기 · DO2/충전 유지 의도 보존',
            initial_delay_s=INITIAL_DELAY_S)
        delay_until=time.monotonic()+INITIAL_DELAY_S
        while time.monotonic()<delay_until:
            check(r)
            await asyncio.sleep(min(.05,max(.001,delay_until-time.monotonic())))
        from .motor_pulse_release import release_existing
        released_at_entry=await release_existing(r)
        await safety(r,False);await stopped(r)
        await r.outputs.capture_missing()
        for attempt in range(1,ATTEMPTS+1):
            r.client._motor_recovery_status.pop('failure',None)
            r._publish('PULSE_PRECHECK',f'소프트정지 복구 {attempt}/{ATTEMPTS}회 · 안전/실정지 확인',attempt=attempt)
            if not (attempt==1 and released_at_entry):
                if not await release_existing(r):
                    await pulse(r,names,attempt)
            r._publish('PULSE_VERIFY',f'소프트정지 OFF 후 {VERIFY_S:g}초 안정화 관찰 → 최종 모터/드라이버 EMC 실상태 확인')
            ok,last=await verify(r,names)
            history.append(dict(attempt=attempt,state='RECOVERED' if ok else 'UNCONFIRMED',readback=last))
            r.client._motor_recovery_status['attempt_history']=history
            if ok:
                from .dock_motor_charger_hold import restore_do2_intent,restore_after_motor_recovery
                restore_do2_intent(r.client,r.outputs)
                await r.outputs.restore()
                charger=await restore_after_motor_recovery(r.client)
                check(r)
                flags=await safety(r,False);await stopped(r)
                alarms,rows,remaining=await scope(r,names)
                if remaining or not healthy(rows) or flags['driver_emc'] is not False:
                    raise MotorRecoveryError('PULSE_FAULT_REAPPEARED: 전원/충전 재확인 중 모터 오류 재발')
                r.client._motor_recovery_hold=False
                r._publish('RECOVERED',f'모터/EMC 해제 실확인 · {attempt}/{ATTEMPTS}회 · '+('충전 START/실제 충전 확인 대기' if charger is False else '충전 상태 확인')+' · 주행 재개 없음',
                    attempt_history=history,charger_state_verified=charger,
                    charge_maintenance=dict(state='WAITING' if charger is False else 'VERIFIED' if charger is True else 'NOT_APPLICABLE',
                        charger_readback=charger,updated_at=time.time()))
                return
            if attempt<ATTEMPTS:
                r._publish('PULSE_RETRY_WAIT',f'{VERIFY_S:g}초 내 해제 미확인 · 다음 {attempt+1}/{ATTEMPTS}회 재시도')
                await asyncio.sleep(.2)
        raise MotorRecoveryError(f'PULSE_RETRY_EXHAUSTED: 총3회 · 각 회차{VERIFY_S:g}초 동안 모터/드라이버 EMC 해제 미확인')
    except asyncio.CancelledError:
        r._publish('CANCELLED','소프트정지 복구 취소 · 자동 해제/주행 재개 없음',attempt_history=history)
        raise
    except Exception as exc:
        failure=dict(stage=r.client._motor_recovery_status.get('state'),reason=str(exc) or type(exc).__name__,
            exception_type=type(exc).__name__,last_operation=r.last_rpc)
        r._publish('FAILED',failure['reason'],failure=failure,attempt_history=history,attempt=attempt)
    finally:
        # Return only our own soft output after a post-ON inspection failure.
        # User soft-stop/cancel changes ownership and still vetoes this cleanup.
        p=getattr(r.client,'_motor_soft_pulse',None)
        if isinstance(p,dict) and p.get('state')!='RELEASED' and not p.get('release_exhausted') and (p.get('on_acknowledged') or p.get('observed_soft_at_entry')):
            p['finalizing']=True
            try:
                from .motor_pulse_release import release
                await release(r)
            except Exception as exc:
                r.client._motor_recovery_status['soft_release_error']=str(exc) or type(exc).__name__
        if isinstance(p,dict) and p.get('state')!='RELEASED':p['state']='INTERRUPTED'
        r.outputs.finish()
        r.client._motor_recovery_status['soft_pulse']=dict(p or {})
        r.client._motor_recovery_status['elapsed_ms']=round((time.monotonic()-r._started_at)*1000.,1)
        r.client.status_service._refresh_safety_cache()
