"""Mode 7: fresh map-heading alignment at the entry, then unchanged mode 3."""
import asyncio
import math
import time
from collections.abc import Mapping
from pathlib import Path

MODE='marker_heading_align'
FILENAME='seer-docking-heading-start.json'
REFRESH_S=.08
NO_PROGRESS_S=5.


def wrap_deg(value):
    return (float(value)+180.)%360.-180.


def checked(heading_deg, speed_deg_s=2., tolerance_deg=.3):
    values=[]
    for value,label,low,high in ((heading_deg,'시작각',-180.,180.),
            (speed_deg_s,'회전 속도',.2,5.),(tolerance_deg,'허용 오차',.05,2.)):
        if isinstance(value,bool):raise ValueError(f'7번 {label} 숫자 확인 필요')
        try:number=float(value)
        except (TypeError,ValueError):raise ValueError(f'7번 {label}를 저장하세요') from None
        if not math.isfinite(number) or not low<=number<=high:
            raise ValueError(f'7번 {label} 범위: {low:g}~{high:g}')
        values.append(number)
    return dict(heading_deg=wrap_deg(values[0]),speed_deg_s=values[1],tolerance_deg=values[2])


def load_settings(runtime,*,robot_ip,required=False):
    from .runtime_mailbox import read_json_snapshot
    path=Path(runtime)/FILENAME
    if not path.is_file():
        if required:raise ValueError('MODE7_HEADING_NOT_CONFIGURED: WebUI에서 7번 시작각을 먼저 저장하세요')
        return dict(heading_deg=None,speed_deg_s=2.,tolerance_deg=.3)
    data=read_json_snapshot(path)
    if not isinstance(data,dict) or data.get('schema')!=1 or data.get('robot_ip')!=str(robot_ip):
        raise ValueError('MODE7_SETTINGS_MISMATCH: 7번 시작각 설정/AMR IP 불일치')
    return checked(data.get('heading_deg'),data.get('speed_deg_s'),data.get('tolerance_deg'))


def save_settings(runtime,*,robot_ip,heading_deg,speed_deg_s=2.,tolerance_deg=.3):
    from .runtime_mailbox import atomic_write_json
    data=checked(heading_deg,speed_deg_s,tolerance_deg)
    atomic_write_json(Path(runtime)/FILENAME,dict(schema=1,robot_ip=str(robot_ip),updated_at=time.time(),**data))
    return data


def load_plan(vehicle):
    from .docking_action import _runtime_paths
    status,_=_runtime_paths()
    return load_settings(status.parent,robot_ip=vehicle.robot_ip,required=True)


def entry_match(vehicle,landmark,distance_mm):
    from .vda_position import location,mapped_pose
    current=location(vehicle);target=mapped_pose(vehicle,landmark)
    if current is None:return False,'VDA_POSITION_UNAVAILABLE',None
    if target is None:raise RuntimeError('MODE7_ENTRY_MAP_MISSING: 도킹 직전 위치의 맵 좌표가 없습니다')
    p=current['pose_native']
    error=(math.hypot(p[0]-target[0],p[1]-target[1])*1000.,abs(wrap_deg(math.degrees(p[2]-target[2]))))
    return bool(not current.get('driving') and error[0]<=distance_mm),'VDA_ENTRY_POSITION',error


async def align(vehicle,*,plan,remaining,guard,diagnostics,publish,landmark,position_tolerance_mm=75.):
    from .docking_action import _safe_stop
    from .charge_motion import native_motion
    from .vda_position import mapped_pose
    from .drive_limits import ManualDriveLimits
    from .protocol import ApiNumber
    settings=checked(**plan)
    goal=settings['heading_deg'];cap=settings['speed_deg_s'];tolerance=settings['tolerance_deg']
    limits=ManualDriveLimits.from_env()
    limits.validate_command(vx_mps=0.,vy_mps=0.,angular_deg_s=cap)
    epoch=int(getattr(vehicle,'_motor_recovery_epoch',0))
    recovery=getattr(vehicle,'motor_recovery',None)
    stop_serial=getattr(recovery,'operator_stop_serial',0)
    target=mapped_pose(vehicle,landmark)
    if target is None:raise RuntimeError('MODE7_ENTRY_MAP_MISSING: 도킹 직전 맵 좌표 확인 필요')
    loop=asyncio.get_running_loop()
    deadline=loop.time()+max(.001,float(remaining()))

    def check():
        guard()
        if (loop.time()>=deadline or remaining()<=0):raise RuntimeError('MODE7_HEADING_TIMEOUT: 시작각 정렬 제한시간 도달')
        if (getattr(vehicle,'_motor_recovery_hold',False)
                or int(getattr(vehicle,'_motor_recovery_epoch',0))!=epoch
                or getattr(recovery,'operator_stop_serial',0)!=stop_serial):
            raise RuntimeError('MODE7_HEADING_STOP: 모터 복구/사용자 정지로 시작각 정렬 중단')

    async def read():
        check()
        payload=await asyncio.wait_for(vehicle.send_command('query_location',timeout=.6),
            timeout=min(.75,max(.001,deadline-loop.time())))
        check()
        if not isinstance(payload,Mapping) or payload.get('ret_code',0) not in (0,None):
            raise RuntimeError('MODE7_HEADING_FEEDBACK_FAILED: API1004 응답 오류')
        try:x,y,angle=(float(payload[k]) for k in ('x','y','angle'))
        except (KeyError,TypeError,ValueError):raise RuntimeError('MODE7_HEADING_FEEDBACK_FAILED: API1004 x/y/angle 미수신') from None
        if not all(math.isfinite(v) for v in (x,y,angle)):
            raise RuntimeError('MODE7_HEADING_FEEDBACK_FAILED: API1004 유효한 위치/각도 미수신')
        if math.hypot(x-target[0],y-target[1])*1000.>position_tolerance_mm:
            raise RuntimeError('MODE7_ENTRY_POSITION_LOST: 도킹 직전 위치 범위 이탈 · 회전 중단')
        service=getattr(vehicle,'status_service',None)
        if service is not None:service.apply(ApiNumber.STATUS_LOC,payload)
        return wrap_deg(math.degrees(angle))

    async def drive(w):
        check()
        reply=await asyncio.wait_for(vehicle.control.drive_native(vx_mps=0.,vy_mps=0.,
            w_rad_s=math.radians(w),duration_ms=350,timeout=.4),timeout=.55)
        if not isinstance(reply,Mapping) or type(reply.get('ret_code')) not in (int,float) or reply['ret_code']!=0:
            raise RuntimeError('MODE7_HEADING_MOTION_REJECTED: API2010 회전 요청 미수락')
        check()

    async def stopped():
        reader=getattr(getattr(vehicle,'status_service',None),'get_speed',None)
        if not callable(reader):
            raise RuntimeError('MODE7_STOP_FEEDBACK_MISSING: API1005 실정지 응답 필요')
        until=min(deadline,loop.time()+3.);stable=0
        while loop.time()<until:
            check()
            await asyncio.wait_for(reader(),timeout=min(.75,max(.001,until-loop.time())))
            check()
            vx,vy,speed,w=native_motion(vehicle)
            # General charge stop tolerates 1.15°/s. Heading handoff must be quieter.
            quiet=(max(abs(vx),abs(vy),abs(speed))<=.001 and abs(w)<=math.radians(.05))
            stable=stable+1 if quiet else 0
            if stable>=2:return
            await asyncio.sleep(REFRESH_S)
        raise RuntimeError('MODE7_STOP_UNVERIFIED: 시작각 정렬 후 실제 정지 미확인')

    stable=0;previous=None;commanded=0.;best=math.inf;progress=loop.time()
    diagnostics.update(requested_dock_mode=MODE,heading_target_deg=goal,heading_tolerance_deg=tolerance,
        heading_speed_deg_s=cap,heading_alignment_verified=False,heading_source='API1004_MAP_ANGLE')
    try:
        await stopped()
        while True:
            actual=await read();error=wrap_deg(goal-actual)
            diagnostics.update(heading_current_deg=actual,heading_error_deg=error)
            publish('running','MODE7_HEADING_ALIGN',f'7번 시작각 {actual:.3f}° → {goal:.3f}° · 오차 {error:+.3f}° · 최대 {cap:g}°/s')
            if previous is not None and abs(wrap_deg(actual-previous))>max(3.,cap*.5):
                raise RuntimeError('MODE7_HEADING_JUMP: 맵 방향각 급변 · 정지 후 위치 확인 필요')
            previous=actual
            if abs(error)<=tolerance:
                if commanded:
                    await drive(0.);commanded=0.
                stable+=1
                if stable>=3:
                    await _safe_stop(vehicle,timeout_s=.6,verify_response=True)
                    await stopped()
                    final=await read()
                    if abs(wrap_deg(goal-final))<=tolerance:
                        diagnostics.update(heading_alignment_verified=True,heading_current_deg=final,
                            heading_error_deg=wrap_deg(goal-final))
                        publish('running','MODE7_HEADING_READY',f'7번 시작각 {final:.3f}°·실정지 확인 · 기존 3번 카메라 도킹 시작')
                        return
                    stable=0
            else:
                stable=0
                if abs(error)<best-max(.02,tolerance*.1):best=abs(error);progress=loop.time()
                if loop.time()-progress>NO_PROGRESS_S:
                    raise RuntimeError('MODE7_HEADING_NO_PROGRESS: 회전 명령 후 실제 맵 방향각 변화 미확인')
                commanded=math.copysign(min(cap,max(.3,abs(error))),error)
                await drive(commanded)
            await asyncio.sleep(REFRESH_S)
    finally:
        await _safe_stop(vehicle,timeout_s=.6,verify_response=True)
