"""One dock/charger preparation owner, shared by Auto Charge and Camera/SQL."""
import asyncio
import time
import uuid
from .charge_watch_log import record, trace


def active(vehicle):
    flight=getattr(vehicle,'_dock_flight',None)
    return flight if flight and not flight['future'].done() else None


def snapshot(vehicle):
    return dict(getattr(vehicle,'_dock_flight_status',{}) or {})


def charging_complete(message):
    return isinstance(message,str) and ((message.startswith('dock_charge 완료:') and 'charging=true 확인' in message)
        or (message.startswith('cp_charge 완료:') and '실제 충전 확인' in message))


def update_cp_charge_phase(vehicle, state, message):
    """Advance the finished CP preparation's display state independently of docking."""
    status = getattr(vehicle, '_dock_flight_status', None)
    if (not status or status.get('kind') != 'CP_CHARGE' or active(vehicle)
            or status.get('state') not in {'IDLE', 'WAIT_CHARGING', 'CHARGE_CONFIRMING',
                'CHARGE_RECOVERY', 'CHARGER_RECONNECTING', 'CHARGING_CONFIRMED'}):
        return
    if status.get('state') != state:
        status.update(state=state, message=message, updated_at=time.time())


@trace(None)
async def run(vehicle,*,source,mode,action_id,operation,kind=None):
    """Claim synchronously before the first await; followers never prepare AUTO.

    Follower cancellation cannot silently cancel the owner. The existing explicit
    Stop action cancels both tracked Auto Charge and Camera tasks when requested.
    """
    flight=active(vehicle)
    if flight:
        if flight['task'] is asyncio.current_task():
            raise RuntimeError('DOCK_COORDINATION_REENTRY')
        status=vehicle._dock_flight_status
        status['followers']=int(status.get('followers',0))+1
        status['last_follower']=dict(source=source,mode=mode,action_id=action_id)
        record(vehicle,'CHARGE_WORK_JOIN',dict(source=source,action_id=action_id,owner=status.get('source'),
                                               session=status.get('session')))
        outcome=await asyncio.shield(flight['future'])
        if not outcome['ok']:raise outcome['exception']
        return outcome['result']
    loop=asyncio.get_running_loop()
    flight=dict(task=asyncio.current_task(),future=loop.create_future())
    status=dict(session=uuid.uuid4().hex,source=source,mode=mode,action_id=action_id,
        state='RUNNING',started_at=time.time(),updated_at=time.time(),followers=0,
        message='충전기 AUTO 준비부터 도킹 완료까지 단일 작업 소유')
    if kind:status['kind']=kind
    vehicle._dock_flight=flight;vehicle._dock_flight_status=status
    record(vehicle,'CHARGE_WORK_BEGIN',dict(source=source,action_id=action_id,mode=mode,kind=kind))
    from .dock_charge_policy import begin,finish
    policy,policy_owned=begin(vehicle,source=source,session=status['session']) if kind!='CP_CHARGE' else (None,False)
    try:
        result=await operation()
        if policy_owned:
            status.update(state='POST_DOCK_SOC',updated_at=time.time())
            await finish(vehicle,policy,result=result)
        state = ('SUCCESS' if charging_complete(result)
                 else 'CHARGE_CONFIRMING' if status.get('kind') == 'CP_CHARGE' else 'WAIT_CHARGING')
        status.update(state=state,
            result=result,message=str(result or '충전 시작 요청 완료 · 실제 충전 확인 대기'),updated_at=time.time())
        record(vehicle,'CHARGE_WORK_RESULT',dict(state=status['state'],message=status['message'],action_id=action_id))
        flight['future'].set_result(dict(ok=True,result=result))
        return result
    except BaseException as exc:
        from .verified_charge_keep import ChargerStatusUnverified
        if policy_owned:await finish(vehicle,policy,error=exc)
        state = ('CHARGER_RECONNECTING' if status.get('kind') == 'CP_CHARGE' and isinstance(exc, ChargerStatusUnverified)
                 else 'CANCELLED' if isinstance(exc, asyncio.CancelledError) else 'FAILED')
        status.update(state=state,
            message=str(exc) or type(exc).__name__,updated_at=time.time())
        record(vehicle,'CHARGE_WORK_RESULT',dict(state=status['state'],message=status['message'],
                                                error_type=type(exc).__name__,action_id=action_id))
        flight['future'].set_result(dict(ok=False,message=status['message'],exception=exc))
        raise
    finally:
        if getattr(vehicle,'_dock_flight',None) is flight:vehicle._dock_flight=None
