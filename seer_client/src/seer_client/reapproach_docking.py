"""Mode 6: approach to an optical dZ, return to the entry LM once, then dock."""
from __future__ import annotations

import asyncio
import json
import math
import time

MODE = 'marker_reapproach'
PHASE = 'REAPPROACH_TRIGGER_REACHED'
FILENAME = 'seer-docking-reapproach-settings.json'


def checked_trigger(value):
    value = float(value)
    if not math.isfinite(value) or not 1. <= value <= 500.:
        raise ValueError('6번 복귀 시작 ΔZ는 +1~+500mm로 설정하세요')
    return value


def load_settings(runtime, *, robot_ip):
    from .runtime_mailbox import read_json_snapshot
    path = runtime / FILENAME
    if not path.exists():
        return dict(trigger_dz_mm=50.)
    data = read_json_snapshot(path)
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('robot_ip') != robot_ip:
        raise ValueError('MODE6_SETTINGS_MISMATCH: 6번 설정 형식/AMR IP 불일치')
    return dict(trigger_dz_mm=checked_trigger(data.get('trigger_dz_mm')))


def save_settings(runtime, *, robot_ip, trigger_dz_mm):
    from .runtime_mailbox import atomic_write_json
    value = checked_trigger(trigger_dz_mm)
    atomic_write_json(runtime / FILENAME, dict(schema=1, robot_ip=robot_ip,
        trigger_dz_mm=value, updated_at=time.time()))
    return dict(trigger_dz_mm=value)


def load_plan(vehicle):
    from .docking_action import default_config_path, _runtime_paths
    from .docking_profiles import docking_profile_path, load_effective_docking_config
    from .marker_target import load_target, target_path
    status, _ = _runtime_paths()
    ip = str(getattr(vehicle, 'robot_ip', '') or '').strip() or 'simulator'
    config, _ = load_effective_docking_config(json.loads(default_config_path().read_text(encoding='utf-8')),
        robot_ip=ip, profile_path=docking_profile_path(status.parent))
    target = load_target(target_path(status.parent, dock_mode=MODE), robot_ip=ip, tag_id=int(config['tag_id']))
    if target is None:
        raise ValueError('MODE6_TARGET_MISSING: 6번 PREVIEW에서 완전 삽입 정답을 저장하세요')
    # Same calibration validation as mode 5 without imposing two separate goals.
    from .two_stage_docking import validate_pair
    virtual_entry = dict(target, z_m=float(target['z_m']) + .01)
    validate_pair(virtual_entry, target, config=config)
    return dict(version='REAPPROACH_V26', target=target, **load_settings(status.parent, robot_ip=ip))


def reached(target, measurement, trigger_mm, *, tolerance_mm=0.):
    if not measurement or measurement.get('display_held'):
        return False
    try:
        dz = (float(measurement['z_m']) - float(target['z_m'])) * 1000.
        return math.isfinite(dz) and -float(target['z_tolerance_m'])*1000. <= dz <= checked_trigger(trigger_mm) + tolerance_mm + 1e-9
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


async def return_to_entry(vehicle, *, landmark, remaining, guard, diagnostics, publish,
                           arrival_check_mode='vda', arrival_tolerance_mm=75., arrival_angle_deg=5.):
    """Normal path navigation; never substitute reverse pulses or map resets."""
    from .dock_charge import _landmark_arrival
    from .mode3_handoff import prepare_mode3_camera_handoff
    from .charge_motion import wait_robot_stopped
    guard()
    # A STOP ACK and the camera's latest cached speed do not prove that
    # deceleration finished. Require fresh standstill before route reversal.
    await wait_robot_stopped(vehicle, guard=guard, timeout_s=min(3., max(.001, remaining())))
    diagnostics.update(reapproach_phase='RETURN_TO_ENTRY', reapproach_return_count=1,
                       reapproach_return_verified=False)
    publish('running', 'MODE6_RETURN_TO_ENTRY', f'6번 설정 ΔZ 도달 · {landmark}로 1회 복귀 · 도착 확인 대기')
    vehicle._mode3_camera_motion_owned = False  # Grant only this awaited navigation.
    try:
        await asyncio.wait_for(vehicle.navigation.goto_station(landmark), timeout=max(.001, remaining()))
        await asyncio.wait_for(vehicle.wait_navigation_terminal(expected_station=landmark,
            cancel_on_timeout=True), timeout=max(.001, remaining()))
        match_deadline = time.monotonic() + min(3., remaining())
        while True:
            guard()
            matched, source, error = _landmark_arrival(vehicle, landmark, arrival_check_mode,
                arrival_tolerance_mm, arrival_angle_deg)
            if matched:
                break
            if time.monotonic() >= match_deadline:
                raise RuntimeError(f'MODE6_RETURN_UNCONFIRMED: {landmark} 실제 도착 확인 실패')
            await asyncio.sleep(.1)
        diagnostics['reapproach_return_source'] = source
        vehicle._mode3_camera_motion_owned = True
        await prepare_mode3_camera_handoff(vehicle, navigation_used=True, guard=guard,
                                          timeout_s=min(3., max(.001, remaining())))
        guard()
        diagnostics.update(reapproach_return_verified=True, reapproach_phase='FINAL_DOCKING')
        publish('running', 'MODE6_FINAL_DOCKING', '6번 직전 위치 복귀·실정지 확인 · 완전 삽입 정답까지 최종 도킹 (재복귀 없음)')
    except BaseException:
        try:
            await vehicle.send_command('stop', timeout=1.)
            await vehicle.send_command('cancel_task', timeout=1.)
        except Exception:
            pass
        raise
    finally:
        vehicle._mode3_camera_motion_owned = True
