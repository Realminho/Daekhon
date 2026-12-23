"""Release only a finished SQL move's hold, with live standstill proof."""
import asyncio
from collections.abc import Mapping
from .charge_motion import wait_robot_stopped,motion_detail


async def release(vehicle,*,reason):
    manager=getattr(vehicle,'auto_charge',None)
    if manager is None or not getattr(manager,'_external_departure_override',False):return False
    source=str(getattr(manager,'_external_departure_reason','') or '')
    if source!='Daekhon SQL move':raise RuntimeError('SQL_MOVE_HOLD_OWNER_MISMATCH: '+source)
    serial=getattr(manager,'_external_departure_serial',0)

    def guard():
        if serial!=getattr(manager,'_external_departure_serial',0):
            raise RuntimeError('SQL_MOVE_HOLD_CHANGED: 해제 확인 중 새 이동 요청')
        if (getattr(vehicle,'_emergency',False) or getattr(vehicle,'_blocked',False)
                or getattr(vehicle,'_motor_recovery_hold',False)
                or bool(getattr(getattr(vehicle,'motor_recovery',None),'active',False))
                or getattr(vehicle,'_dock_charge_in_progress',False)):
            raise RuntimeError('SQL_MOVE_HOLD_SAFETY_WAIT: 이동/도킹/안전/모터복구 종료 확인 대기')
        connected=getattr(vehicle,'is_connected',None)
        if callable(connected) and not connected():raise RuntimeError('SQL_MOVE_HOLD_OFFLINE')
        try:task=int(getattr(vehicle,'_task_status',None))
        except (TypeError,ValueError):task=None
        if task in {1,2,3}:raise RuntimeError(f'SQL_MOVE_HOLD_TASK_ACTIVE: task={task}')

    guard()
    service=getattr(vehicle,'status_service',None)
    for method in ('get_emergency','get_blocked'):
        check=getattr(service,method,None)
        if callable(check):
            payload=await asyncio.wait_for(check(),timeout=3.)
            key='emergency' if method=='get_emergency' else 'blocked'
            if not isinstance(payload,Mapping) or key not in payload or payload.get('ret_code',0) not in (0,None):
                raise RuntimeError('SQL_MOVE_HOLD_SAFETY_UNCONFIRMED: '+method)
            guard()
    reader=getattr(getattr(vehicle,'status_service',None),'get_task',None)
    if callable(reader):
        payload=await asyncio.wait_for(reader(),timeout=3.)
        if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (0,None):
            raise RuntimeError('SQL_MOVE_HOLD_TASK_UNCONFIRMED/API1020')
        try:live_task=int(payload['task_status'])
        except (KeyError,TypeError,ValueError):raise RuntimeError('SQL_MOVE_HOLD_TASK_UNCONFIRMED/API1020')
        if live_task in {1,2,3}:raise RuntimeError(f'SQL_MOVE_HOLD_TASK_ACTIVE: task={live_task}')
        if live_task not in {0,4,5,6}:raise RuntimeError(f'SQL_MOVE_HOLD_TASK_UNCONFIRMED/API1020: task={live_task}')
        guard()
        if getattr(vehicle,'_task_status',None) is None:
            raise RuntimeError('SQL_MOVE_HOLD_TASK_UNCONFIRMED/API1020')
    await wait_robot_stopped(vehicle,guard=guard,timeout_s=3.)
    guard()
    if not manager._external_departure_override:return False
    await manager.release_external_departure(reason=reason)
    manager._sql_move_handoff=dict(released=True,reason=reason,serial=serial,
        source=source,motion=motion_detail(vehicle))
    return True
