"""Exclusive DO2 ownership during camera-3 contact insertion.

Only normal output policies are deferred. Explicit action cleanup releases the
owner first; emergency/BLOCKED and explicit Stop requests never mask OFF.
"""
from __future__ import annotations

import time
from collections.abc import Mapping


def mode3_output_owned(vehicle) -> bool:
    owner = getattr(vehicle, '_mode3_output_owner', None)
    return isinstance(owner, Mapping) and owner.get('active') is True


def mode6_return_ready(vehicle,action_id=None):
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    action=str(action_id or status.get('action_id',''))
    return bool(action and status.get('dock_mode')=='marker_reapproach'
        and status.get('action_id')==action and status.get('reapproach_return_verified') is True
        and getattr(vehicle,'_mode6_return_verified_action','')==action
        and getattr(vehicle,'_dock_charge_in_progress',False))


def arm_mode3_output(vehicle, action_id, *, mode6_entry=False):
    action_id = str(action_id or '').strip()
    if not action_id:
        raise ValueError('camera-3 output owner requires action_id')
    if (not bool(getattr(vehicle, '_dock_charge_in_progress', False))
            or not (bool(getattr(vehicle, '_dock_charge_camera_aligned', False))
                    or mode6_entry and mode6_return_ready(vehicle,action_id))):
        raise RuntimeError('MODE3_OUTPUT_OWNER_NOT_READY: camera PASS/active docking required')
    if bool(getattr(vehicle, '_emergency', False)) or bool(getattr(vehicle, '_blocked', False)):
        raise RuntimeError('MODE3_OUTPUT_OWNER_SAFETY_STOP: emergency/BLOCKED')
    previous = getattr(vehicle, '_mode3_output_owner', None)
    if mode3_output_owned(vehicle):
        if previous.get('action_id') != action_id:
            raise RuntimeError('MODE3_OUTPUT_ALREADY_OWNED: another camera action owns DO2')
        return mode3_output_diagnostic(vehicle)
    vehicle._mode3_output_stop_requested = False
    vehicle._mode3_output_owner = {
        'active': True, 'action_id': action_id, 'armed_at': time.time(),
        'armed_at_mono': time.monotonic(), 'ignored_off_count': 0,
        'last_ignored_off': {},
        'readiness_basis':'MODE6_RETURN_VERIFIED' if mode6_entry else 'CAMERA_PASS',
    }
    return mode3_output_diagnostic(vehicle)


def release_mode3_output(vehicle, action_id=None):
    previous = getattr(vehicle, '_mode3_output_owner', None)
    if not isinstance(previous, Mapping):
        return False
    if action_id is not None and str(action_id) != previous.get('action_id'):
        return False  # An older action's finally cannot release its successor.
    vehicle._mode3_output_owner = dict(previous, active=False, released_at=time.time())
    vehicle._mode3_output_stop_requested = False
    return True


def should_block_do2_off(vehicle) -> bool:
    return bool(mode3_output_owned(vehicle)
        and getattr(vehicle, '_dock_charge_in_progress', False)
        and (getattr(vehicle, '_dock_charge_camera_aligned', False)
             or (getattr(vehicle,'_mode3_output_owner',{}) or {}).get('readiness_basis')=='MODE6_RETURN_VERIFIED'
                and mode6_return_ready(vehicle))
        and not getattr(vehicle, '_emergency', False)
        and not getattr(vehicle, '_blocked', False)
        and not getattr(vehicle, '_mode3_output_stop_requested', False))


def mode3_output_diagnostic(vehicle):
    owner = getattr(vehicle, '_mode3_output_owner', None)
    if not isinstance(owner, Mapping):
        return {'active': False, 'action_id': '', 'ignored_off_count': 0}
    result = dict(owner)
    result['last_ignored_off'] = dict(owner.get('last_ignored_off', {}) or {})
    result['blocking_normal_off'] = should_block_do2_off(vehicle)
    return result


def ignored_do2_off_response(vehicle, *, source):
    """Describe a suppressed write without claiming a physical state change."""
    owner = dict(getattr(vehicle, '_mode3_output_owner', {}) or {})
    owner['ignored_off_count'] = int(owner.get('ignored_off_count', 0)) + 1
    owner['last_ignored_off'] = {'source': str(source), 'requested_at': time.time()}
    vehicle._mode3_output_owner = owner
    return {'ret_code': 0, 'ignored': True, 'reason': 'MODE3_OUTPUT_OWNED',
            'action_id': owner.get('action_id', ''), 'id': 2, 'requested_status': False}


def is_do2_off_request(body):
    try:
        channel = int(body.get('id', -1))
    except (TypeError, ValueError):
        return False
    state = body.get('status')
    return channel == 2 and (state is False or state == 0
                            or isinstance(state, str) and state.strip().lower() in {'false', '0'})


def is_do2_on_request(body):
    try:
        channel = int(body.get('id', -1))
    except (TypeError, ValueError):
        return False
    state = body.get('status')
    return channel == 2 and (state is True or state == 1
                            or isinstance(state, str) and state.strip().lower() in {'true', '1'})
