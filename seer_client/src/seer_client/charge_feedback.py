"""Fresh SOC authorizes new charge work; stale samples never release High SOC."""
import math
import time
import asyncio
from collections.abc import Mapping

SOC_MAX_AGE_S = 10.
SOC_QUERY_INTERVAL_S = 2.
SOC_DIRECT_PREFERENCE_S = 5.


def charging_value(value):
    """A missing or malformed charging field is unknown, never truthy text."""
    if type(value) is bool:return value
    if type(value) is int and value in (0,1):return bool(value)
    return None


def charging_sample(vehicle, max_age_s=5.):
    stamp=getattr(vehicle,'_charging_status_at',None)
    if stamp is not None:
        try:
            age=time.monotonic()-float(stamp)
            if float(stamp)<=0. or not 0.<=age<=max_age_s:return None
        except (TypeError,ValueError):return None
    return charging_value(getattr(vehicle,'_charging',None))


async def read_charging(vehicle):
    """Read current API1007 when available; do not reuse history on read failure."""
    reader=getattr(getattr(vehicle,'status_service',None),'get_battery',None)
    if not callable(reader):return charging_sample(vehicle)
    payload=await asyncio.wait_for(reader(),timeout=1.5)
    if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (0,None):
        raise ValueError('API1007 응답 오류')
    return charging_value(payload.get('charging',payload.get('charging_status')))


async def refresh_soc(manager, *, periodic=False):
    """Read API1007 periodically, with the same rate limit for stale retries."""
    vehicle=manager.client
    reader=getattr(vehicle,'get_battery_info',None)
    status_reader=getattr(getattr(vehicle,'status_service',None),'get_battery',None)
    now=time.monotonic()
    if ((not periodic and soc_fresh(vehicle)) or not vehicle.is_connected()
            or not (callable(reader) or callable(status_reader))
            or now<getattr(manager,'_soc_feedback_retry_at',0.)):
        return
    manager._soc_feedback_retry_at=now+SOC_QUERY_INTERVAL_S
    try:
        payload=await reader(timeout=1.) if callable(reader) else await asyncio.wait_for(status_reader(),timeout=1.5)
        direct_at=getattr(vehicle,'_battery_last_direct_at',0.)
        if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (None,0):
            message='API 1007 응답 오류'
        elif payload.get('battery_level') is None:
            message='API 1007 응답에 SOC 값 없음'
        elif direct_at < now:
            message='API 1007 응답에서 유효 SOC 미확인'
        elif getattr(vehicle,'_battery_last_accepted_at',0.) < direct_at:
            message='API 1007 SOC 변화 재확인 중'
        else:
            message=''
    except Exception as exc:
        message=f'API 1007 SOC 조회 실패 · {exc or type(exc).__name__}'
    previous=getattr(manager,'_soc_feedback_error','')
    manager._soc_feedback_checked_at=time.time()
    manager._soc_feedback_error=message
    if previous!=message:
        from .charge_watch_log import record
        record(vehicle,'SOC_READ',dict(message=message or 'API 1007 SOC 조회 정상 복귀',api=1007))


def retryable_dock_failure(vehicle, error):
    """Retry reversible prep/arrival failure; leave insertion failures stopped."""
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    code=str(status.get('error_code','')).upper()
    message=str(error).upper()
    if any(token in message for token in ('OPERATOR_STOP','MOTOR_RECOVERY_STOP','0X2000','EMERGENCY')):
        return False
    return (code in {'LM_ARRIVAL_FAILED','NOT_AT_LANDMARK','MODE3_CAMERA_HANDOFF_TIMEOUT'}
        or code.startswith('MODE3_CAMERA_HANDOFF_') or 'CAMERA_BUSY' in message)


def soc_fresh(vehicle):
    try:
        soc = float(vehicle._battery)
        if not vehicle._battery_known or not math.isfinite(soc) or not 0. <= soc <= 100.:
            return False
        stamp = getattr(vehicle, '_battery_last_accepted_at', None)
        # Legacy external client implementations can lack this SEER field.
        # SeerClient initializes it to zero and STATUS_BATTERY updates it only
        # after a valid accepted sample, including unchanged numeric SOC.
        if stamp is None: return True
        age = time.monotonic() - float(stamp)
        return float(stamp) > 0. and 0. <= age <= SOC_MAX_AGE_S
    except (AttributeError, TypeError, ValueError):
        return False
