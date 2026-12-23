"""Return only recovery-owned software EMC to OFF, then inspect real inputs.

Some installations raise `emergency` together with our software output. That
must not prevent returning our own output to OFF. A real physical stop remains
asserted independently and is never overridden; motion is never resumed here.
"""
import asyncio
import math
import time
from .motor_recovery import MotorRecoveryError, diagnostic_value, fault_motors
from .protocol import ApiNumber


def owner(r):
    p=getattr(r.client,'_motor_soft_pulse',{})
    return bool(r.active and r.owns_current_task() and not r._closing
        and isinstance(p,dict) and (p.get('on_acknowledged') or p.get('observed_soft_at_entry'))
        and p.get('state') in {'PRESSING','HELD','RELEASING'}
        and p.get('operator_serial')==r.operator_stop_serial
        and p.get('epoch')==getattr(r.client,'_motor_recovery_epoch',None))


async def inputs(r):
    data=await r._command('query_emergency')
    r.client.status_service.apply(ApiNumber.STATUS_EMERGENCY,data)
    flags={k:data.get(k,'미수신') for k in ('emergency','driver_emc','soft_emc')}
    r.client._motor_recovery_status['safety_inputs']=flags
    if any(type(v) is not bool for v in flags.values()):
        raise MotorRecoveryError('PULSE_RELEASE_INPUTS_UNKNOWN: '+str(flags))
    return flags


async def release(r):
    """No fault-scope/driver-clear prerequisite before returning our soft output.

Only this routine's acknowledged ON may be undone. An independent operator
STOP/soft-stop changes the serial and vetoes OFF, including at the wire lock.
"""
    from .motor_soft_pulse import HOLD_S
    p=getattr(r.client,'_motor_soft_pulse',{})
    if not owner(r):
        raise MotorRecoveryError('PULSE_RELEASE_NOT_OWNED: 사용자 정지/종료 또는 복구 소유권 상실 · OFF 미전송')
    # Error cleanup also keeps ON for the configured hold interval.
    while time.monotonic()<p['on_ack_mono']+HOLD_S:
        if not owner(r):
            raise MotorRecoveryError('PULSE_RELEASE_NOT_OWNED: 사용자 정지 · OFF 미전송')
        await asyncio.sleep(min(.05,max(.001,p['on_ack_mono']+HOLD_S-time.monotonic())))
    history=[]
    for attempt in range(1,4):
        if not owner(r):
            raise MotorRecoveryError('PULSE_RELEASE_NOT_OWNED: 사용자 정지 · OFF 미전송')
        flags=await inputs(r)
        if flags['soft_emc'] is False:
            p.update(state='RELEASED',confirmed_off_at=time.time(),release_readback=flags)
            return flags
        speed=await r._command('query_speed')
        try:values=[float(speed[k]) for k in ('vx','vy','w')]
        except (KeyError,TypeError,ValueError):values=[]
        if len(values)!=3 or not all(math.isfinite(v) and abs(v)<=cap for v,cap in zip(values,(.001,.001,.005))):
            raise MotorRecoveryError('PULSE_RELEASE_MOVING: 실정지 미확인 · '+str(diagnostic_value(speed)))
        if not owner(r):
            raise MotorRecoveryError('PULSE_RELEASE_NOT_OWNED: 사용자 정지 · OFF 미전송')
        # emergency=True does not authorize clearing a physical button. API6004
        # changes only our software signal; physical/driver flags are re-read.
        p.update(state='RELEASING',cleanup_release=True,release_permit_until=time.monotonic()+.5)
        if not p.get('finalizing'):
            r._publish('SOFT_ESTOP_OFF',f'복구가 건 소프트정지만 OFF · 해제 응답 확인 {attempt}/3회 · 물리정지/주행 조작 없음')
        error=''
        try:await r._command('set_soft_emergency',status=False)
        except Exception as exc:error=str(exc) or type(exc).__name__
        flags=await inputs(r)
        history.append(dict(attempt=attempt,error=error,readback=flags))
        r.client._motor_recovery_status['soft_release_attempts']=history
        if flags['soft_emc'] is False:
            p.update(state='RELEASED',confirmed_off_at=time.time(),release_readback=flags,
                held_s=round(time.monotonic()-p['on_ack_mono'],3))
            return flags
        await asyncio.sleep(.1)
    p['release_exhausted']=True
    raise MotorRecoveryError('PULSE_SOFT_OFF_UNCONFIRMED: 소프트정지 OFF 3회 후 실해제 미확인 · '+str(history))


async def release_existing(r):
    """An explicit recovery may turn an already-asserted soft EMC OFF.

Automatic use remains scoped to an exact motor incident, never an idle global
auto-release loop. A subsequent operator STOP still changes the serial.
"""
    flags=await inputs(r)
    if flags['soft_emc'] is not True:
        return False
    from .motor_soft_pulse import HOLD_S
    r.client._motor_soft_pulse=dict(state='HELD',observed_soft_at_entry=True,
        operator_serial=r._started_operator_serial,epoch=getattr(r.client,'_motor_recovery_epoch',None),
        on_ack_mono=time.monotonic()-HOLD_S,issued_at=time.time())
    flags=await release(r)
    if flags['emergency'] is not False:
        raise MotorRecoveryError('PULSE_PHYSICAL_STOP_REMAINS: 소프트정지 OFF 실확인 · emergency 입력 남음 · 물리정지/주행 변경 없음')
    return True


async def reconcile(r):
    """Read-only proof clears an old software hold after external recovery."""
    from .motor_feedback import healthy
    epoch=getattr(r.client,'_motor_recovery_epoch',0)
    operator=r.operator_stop_serial
    fault_serial=r.fault_serial
    try:
        flags=await inputs(r)
        speed=await r._command('query_speed')
        alarms=await r._alarms()
        rows=await r._motor_rows(r._names())
        values=[float(speed[k]) for k in ('vx','vy','w')]
        if (any(v is not False for v in flags.values()) or not healthy(rows)
                or fault_motors(alarms,r._names())
                or any(getattr(item,'get',lambda k:None)('code')==54025 for item in alarms.get('warnings',[]))
                or not all(math.isfinite(v) and abs(v)<=cap for v,cap in zip(values,(.001,.001,.005)))
                or r._closing or operator!=r.operator_stop_serial or fault_serial!=r.fault_serial
                or epoch!=getattr(r.client,'_motor_recovery_epoch',0)
                or getattr(r.client,'_motor_fault_present',False)):
            return
        r.client._motor_recovery_hold=False
        r.abort_requested=False
        r._publish('RECOVERED','컨트롤러 오류/EMC 해제 실확인 · 남은 복구 차단/모터 오류 표시 갱신 · 주행 재개 없음',
            reconciled_readback=dict(safety=flags,motors=diagnostic_value(rows),alarms=diagnostic_value(alarms)))
    except Exception as exc:
        r.client._motor_recovery_status['reconcile_error']=str(exc) or type(exc).__name__
    finally:
        r.client.status_service._refresh_safety_cache()
