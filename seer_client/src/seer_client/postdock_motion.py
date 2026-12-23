"""Completed charging ends on motion requests, not pneumatic clamp feedback.

Actual vx/vy/w and localization are observations, not user command intent.
Native navigation hooks own requested departures. API1005 r_* may additionally
identify a remote jog after a fresh zero received-command baseline. No motion,
motor reset, DO5 or safety override is issued by this module.
"""
import math
import time


def observe_received(manager,payload):
    """The manual's r_vx/r_vy/r_w are received commands, in m/s and rad/s."""
    keys=('r_vx','r_vy','r_w')
    if not all(key in payload for key in keys):return
    try:
        if any(type(payload[k]) is bool for k in keys):return
        vector=tuple(float(payload[k]) for k in keys)
        if not all(math.isfinite(v) for v in vector):return
    except (TypeError,ValueError,OverflowError):return
    now=time.monotonic()
    sample=dict(updated_at_mono=now,r_vx=vector[0],r_vy=vector[1],r_w=vector[2])
    manager._postdock_received_sample=sample
    c=getattr(manager,'client',None)
    if (c is None or getattr(manager,'_dock_charge_verified',False) is not True or getattr(c,'_dock_charge_in_progress',False)
            or getattr(getattr(c,'motor_recovery',None),'active',False)):
        manager._postdock_received_idle=False
        return
    nonzero=any(abs(v)>1e-4 for v in vector)
    if not nonzero:
        manager._postdock_received_idle=True
        manager._postdock_received_idle_at=now
        return
    # Do not reinterpret an old contact-push setpoint as a new remote jog.
    if (not getattr(manager,'_postdock_received_idle',False)
            or now-float(getattr(manager,'_postdock_received_idle_at',-math.inf))>3.):return
    manager._postdock_received_idle=False
    manager.note_navigation_departure('remote-jog',source='API1005_RECEIVED_COMMAND')


def ignore_passive_feedback(vehicle):
    """Only a completed charging session can ignore measured motion alone."""
    manager=getattr(vehicle,'auto_charge',None)
    return bool(manager is not None and getattr(manager,'_dock_charge_verified',False) is True
        and not getattr(vehicle,'_dock_charge_in_progress',False)
        and not getattr(manager,'_charger_cp_departure_requested',False)
        and not getattr(manager,'_external_departure_override',False)
        and not getattr(manager,'_operator_charge_stop',False)
        and not getattr(vehicle,'_mode3_output_stop_requested',False))


def charge_rearm_block_reason(manager):
    """Check new output writes after docking without ending an active charge."""
    from .dock_charge_policy import high_due
    from .high_soc_watch import restart_blocked
    from .vda_position import state_sample

    vehicle = manager.client
    if manager._external_departure_override or manager._charger_cp_departure_requested:
        return '충전 위치 출발 요청 처리 중'
    if getattr(manager, '_operator_charge_stop', False) or getattr(vehicle, '_mode3_output_stop_requested', False):
        return '사용자 정지 요청 유지 중'
    if high_due(vehicle) or restart_blocked(vehicle):
        return 'High SOC 충전 종료 조건 유지 중'
    if manager._task_status() in manager.ACTIVE_TASK_STATES:
        return '컨트롤러 주행 작업 진행 중'
    sample = state_sample(vehicle)
    if sample is not None and sample.get('driving'):
        return 'VDA 주행 중'
    received = getattr(manager, '_postdock_received_sample', None) or {}
    if (0. <= time.monotonic() - received.get('updated_at_mono', -math.inf) <= 3.
            and any(abs(received.get(key, 0.)) > 1e-4 for key in ('r_vx', 'r_vy', 'r_w'))):
        return '컨트롤러에서 주행 명령 수신 중'
    if not manager._robot_stopped():
        return 'AMR 실속도 정지 미확인'

    anchor = manager._camera_completed_pose_native or getattr(manager, '_cp_direct_completed_pose_native', None)
    if anchor is None:
        return '' if manager._at_charge_cp() else '충전 위치 미확인'
    pose = manager._current_pose_native()
    if pose is None:
        return '도킹 완료 위치와 현재 좌표 비교 불가'
    distance, angle = manager._pose_delta(pose, anchor)
    if (distance > manager.config.dock_release_position_tolerance_mm
            or angle > manager.config.dock_release_angle_tolerance_deg):
        return f'도킹 완료 위치에서 벗어남 ({distance:.1f}mm / {angle:.2f}°)'
    return ''


async def before_motion(vehicle,command,body):
    """Local native/relative commands must finish existing departure preflight."""
    manager=getattr(vehicle,'auto_charge',None)
    if (manager is None or not getattr(manager,'_dock_charge_verified',False)
            or getattr(vehicle,'_dock_charge_in_progress',False)):return
    prepare=getattr(manager,'prepare_navigation_departure',None)
    if not callable(prepare):return
    target=str(body.get('id') or '') if command=='goto_station' else 'command:'+command
    await prepare(target or 'command:'+command)


def status(manager):
    from .charge_motion import native_motion
    try:
        vx,vy,speed,w=native_motion(manager.client)
        moving=any(abs(v)>limit for v,limit in zip((vx,vy,speed,w),(.004,.004,.004,.02)))
        feedback=dict(vx_mps=vx,vy_mps=vy,speed_mps=speed,w_rps=w)
    except (TypeError,ValueError,OverflowError):
        moving=None;feedback={}
    message=('이동/회전 관측 · 출발 명령 없음 · 외력 흔들림으로 충전 종료하지 않음'
        if moving else '출발 명령 대기 · 위치/속도 변화만으로 충전 종료하지 않음')
    result=dict(policy='COMMAND_DEPARTURE_ONLY',message=message,actual_motion_observed=moving,
        received_command=dict(getattr(manager,'_postdock_received_sample',{}) or {}),
        remote_jog_idle_baseline=bool(getattr(manager,'_postdock_received_idle',False)),**feedback)
    manager._postdock_motion_status=result
    return message
