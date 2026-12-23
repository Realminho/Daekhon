"""Mode 5: two immutable taught goals using the existing marker controller.

The first goal is outside the pins. The second is fully inserted. There is no
extra fixed-distance/negative-dZ push after the second optical PASS.
"""
from __future__ import annotations

import asyncio
import copy
import json
import math
import time
from collections.abc import Mapping

ENTRY_MODE = 'marker_two_stage'
FINAL_MODE = 'marker_two_stage_final'
TARGET_MODES = (ENTRY_MODE, FINAL_MODE)
VERSION = 'TWO_STAGE_V26'


def validate_pair(entry, final, config=None, *, speed_cap_mps=.005):
    if not isinstance(entry, Mapping) or not isinstance(final, Mapping):
        raise ValueError('MODE5_TARGETS_MISSING: 5번 1차(핀 진입 전)와 2차(완전 삽입) 정답을 모두 저장하세요')
    identity = ('robot_ip', 'tag_id', 'marker_dictionary', 'camera_serial',
                'camera_mount', 'camera_rotation_deg', 'tag_size_m')
    for key in identity:
        if key not in entry or key not in final or entry[key] != final[key]:
            raise ValueError(f'MODE5_TARGET_MISMATCH: 1차/2차 정답의 {key} 불일치')
    for target in (entry, final):
        if not all(math.isfinite(float(target[k])) for k in ('x_m', 'y_m', 'z_m', 'yaw_deg')):
            raise ValueError('MODE5_TARGET_INVALID: 유효하지 않은 목표 좌표')
    distance_mm = (float(entry['z_m']) - float(final['z_m'])) * 1000.
    if not 1. <= distance_mm <= 100.:
        raise ValueError('MODE5_TARGET_ORDER: 2차 정답 Z는 1차보다 1~100mm 가까워야 합니다')
    if config is not None:
        expected = dict(marker_dictionary=str(config.get('marker_dictionary', 'DICT_4X4_50')),
            camera_mount=dict(config.get('camera_mount', {})),
            camera_rotation_deg=int(config.get('camera', {}).get('rotation_deg', 0)),
            camera_serial=str(config.get('camera', {}).get('serial', '') or ''),
            tag_size_m=float(config.get('tag_size_m', 0)))
        for key, value in expected.items():
            if entry[key] != value:
                raise ValueError(f'MODE5_TARGET_CALIBRATION_CHANGED: 현재 설정과 정답의 {key} 불일치 · 재저장 필요')
    # The operator's DO2 ON forward speed is the entire second-stage ceiling.
    speed = float(speed_cap_mps)
    if not math.isfinite(speed) or not .001 <= speed <= .020:
        raise ValueError('MODE5_SPEED_INVALID: DO2 ON 후 전진속도는 1~20mm/s 범위여야 합니다')
    return dict(version=VERSION, entry=copy.deepcopy(dict(entry)), final=copy.deepcopy(dict(final)),
                insertion_distance_mm=distance_mm, speed_cap_mps=speed)


def load_plan(vehicle, config_path=None, *, speed_cap_mps=.005):
    from .docking_action import default_config_path, _runtime_paths
    from .docking_profiles import docking_profile_path, load_effective_docking_config
    from .marker_target import load_target, target_path
    path = config_path or default_config_path()
    base = json.loads(path.read_text(encoding='utf-8'))
    status_path, _ = _runtime_paths()
    ip = str(getattr(vehicle, 'robot_ip', '') or '').strip() or 'simulator'
    config, _ = load_effective_docking_config(base, robot_ip=ip,
        profile_path=docking_profile_path(status_path.parent))
    goals = [load_target(target_path(status_path.parent, dock_mode=mode),
                         robot_ip=ip, tag_id=int(config['tag_id'])) for mode in TARGET_MODES]
    return validate_pair(*goals, config=config, speed_cap_mps=speed_cap_mps)


def require_stage_target(plan, mode, target):
    if not isinstance(plan, Mapping) or plan.get('version') != VERSION:
        raise ValueError('MODE5_PLAN_REQUIRED: 두 정답 사전검증 없이 LIVE 실행 불가')
    key = 'entry' if mode == ENTRY_MODE else 'final' if mode == FINAL_MODE else None
    if key is None or target != plan.get(key):
        raise ValueError('MODE5_TARGET_CHANGED: 실행 중 정답/허용오차/진입속도 변경 · 다시 시작하세요')


def require_final_owner(vehicle, action_id):
    from .mode3_output_guard import mode3_output_owned
    owner = getattr(vehicle, '_mode3_output_owner', {}) or {}
    if (not action_id or getattr(vehicle, '_mode5_stage1_action', None) != action_id
            or not getattr(vehicle, '_dock_charge_in_progress', False)
            or not getattr(vehicle, '_dock_charge_camera_aligned', False)
            or not mode3_output_owned(vehicle) or owner.get('action_id') != action_id):
        raise RuntimeError('MODE5_STAGE1_REQUIRED: 같은 세션의 1차 PASS/DO2 ON 소유 확인 필요')


def limit_command(command, speed_cap, *, ready=True, requested=None):
    """Clamp after all smoothing too; preserve existing steering and stop gates."""
    from seer_docking import VelocityCommand
    speed_cap = float(speed_cap)
    if not math.isfinite(speed_cap) or not .001 <= speed_cap <= .020:
        raise ValueError('MODE5_SPEED_INVALID: DO2 ON 후 전진속도는 1~20mm/s 범위여야 합니다')
    if not ready or (requested is not None and abs(requested.v) < 1e-12 and abs(requested.omega) < 1e-12):
        return VelocityCommand(0., 0.)
    if not all(math.isfinite(v) for v in (command.v, command.omega)):
        raise ValueError('MODE5_COMMAND_INVALID: 유효하지 않은 주행 명령')
    return VelocityCommand(max(0., min(speed_cap, command.v)),
                           max(-math.radians(1.), min(math.radians(1.), command.omega)))


async def run_final_stage(vehicle, *, runner, kwargs, plan, remaining, check_do2,
                          diagnostics, publish):
    """Own one camera LIVE and bounded relay/charger feedback concurrently."""
    from .continuous_contact import _contact_guard
    from .mode3_charger_keeper import ensure_contact_charger_started
    action_id = kwargs['action_id']
    require_final_owner(vehicle, action_id)
    diagnostics.update(two_stage_version=VERSION, two_stage_phase=2,
        two_stage_second_speed_cap_mm_s=plan['speed_cap_mps'] * 1000.,
        two_stage_final_aligned=False, two_stage_feedback_ready=False)
    last_verified = None

    async def feedback():
        nonlocal last_verified
        while True:
            _contact_guard(vehicle, remaining)
            if await check_do2() is not True:
                raise RuntimeError('MODE5_DO2_UNVERIFIED: 2차 DO2 ON 실출력 미확인')
            await ensure_contact_charger_started(vehicle, remaining=remaining,
                diagnostics=diagnostics, publish=publish)
            _contact_guard(vehicle, remaining)
            last_verified = time.monotonic()
            diagnostics['two_stage_feedback_ready'] = True
            await asyncio.sleep(.25)

    watcher = asyncio.create_task(feedback(), name='mode5-do2-charger-feedback')

    def ready():
        require_final_owner(vehicle, action_id)
        _contact_guard(vehicle, remaining)
        if watcher.done():
            if watcher.cancelled():
                raise RuntimeError('MODE5_FEEDBACK_CANCELLED: 2차 충전/DO2 확인 종료')
            error = watcher.exception()
            raise RuntimeError(f'MODE5_FEEDBACK_FAILED: {error or "피드백 작업 종료"}') from error
        verified = (last_verified is not None and time.monotonic() - last_verified <= 1.
                    and not diagnostics.get('do2_recovery_active', False)
                    and diagnostics.get('charger_start_verified') is True)
        diagnostics['two_stage_feedback_ready'] = verified
        return verified

    try:
        publish('running', 'CAMERA_DOCKING_STAGE2',
            f'5번 1차 완료 · DO2 ON · 2차 완전 삽입 정답 정렬 · 최대 {plan["speed_cap_mps"]*1000:g}mm/s')
        call = dict(kwargs, marker_target_mode=FINAL_MODE, two_stage_plan=plan,
                    two_stage_guard=ready, max_runtime_s=max(.001, remaining()))
        try:
            outcome = await asyncio.wait_for(runner(vehicle, **call), timeout=max(.001, remaining()))
        except TimeoutError as exc:
            raise RuntimeError('MODE5_STAGE2_TIMEOUT: 1차 PASS 후 전체 충전 제한시간 내 2차 도킹 미완료') from exc
        ready()  # A simultaneous failed feedback task must not be hidden by PASS.
        if not bool(getattr(outcome, 'success', False)) or getattr(outcome, 'phase', 'DOCKED') != 'DOCKED':
            raise RuntimeError(f'MODE5_STAGE2_FAILED: {getattr(outcome, "message", "2차 카메라 정렬 실패")}')
        if not ready():
            raise RuntimeError('MODE5_FEEDBACK_UNVERIFIED: 2차 PASS 시 DO2/충전기 최신 상태 미확인')
        diagnostics['two_stage_final_aligned'] = True
        diagnostics['two_stage_phase'] = 'FINAL_STOP_VERIFY'
        return outcome
    finally:
        watcher.cancel()
        try:
            await watcher
        except (asyncio.CancelledError, Exception):
            pass
