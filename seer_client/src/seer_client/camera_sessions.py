"""In-process camera ownership; the file lease remains the cross-process guard.

Only a LIVE request for the same AMR may cancel its own PREVIEW. An owner is
released explicitly after camera close and lease cleanup, never just because
its Task happens to be terminal.
"""
from __future__ import annotations

import asyncio
from dataclasses import dataclass
import math
from typing import Any, Mapping


class CameraSessionBusy(RuntimeError):
    pass


@dataclass(eq=False)
class CameraSessionToken:
    camera_key: str
    vehicle: Any
    robot_ip: str
    action_id: str
    live: bool
    task: asyncio.Task
    ended: bool = False


@dataclass
class _Slot:
    owner: CameraSessionToken | None = None
    pending: CameraSessionToken | None = None


_SESSIONS: dict[str, _Slot] = {}


def camera_session_key(camera_cfg: Mapping[str, Any]) -> str:
    # Deliberately match CameraLease.for_camera, including default selection.
    camera_type = str(camera_cfg.get('type', 'realsense') or 'realsense').lower()
    serial = str(camera_cfg.get('serial', '') or '').strip()
    raw = serial or ('default' if camera_type == 'realsense' else camera_type)
    return ''.join(ch if ch.isalnum() or ch in '-_' else '_' for ch in raw) or 'default'


def _same_amr(left: CameraSessionToken, right: CameraSessionToken) -> bool:
    return (left.vehicle is right.vehicle
            or bool(left.robot_ip and right.robot_ip and left.robot_ip == right.robot_ip))


def _busy(owner: CameraSessionToken, detail: str = '') -> CameraSessionBusy:
    mode = 'LIVE' if owner.live else 'PREVIEW'
    return CameraSessionBusy(
        f'CAMERA_BUSY: same-process camera={owner.camera_key} robot={owner.robot_ip or "unknown"} '
        f'mode={mode} action={owner.action_id or "unknown"}' + (f' · {detail}' if detail else ''))


async def begin_camera_session(vehicle, camera_cfg, *, live, action_id, timeout_s=10.0):
    """Reserve one camera, awaiting same-AMR PREVIEW cleanup for a LIVE request.

    No await occurs before the pending reservation, so a second action cannot
    enter while the old camera is closing. Timeout/cancellation never cancels
    the old task a second time and never clears another request's reservation.
    """
    timeout_s = float(timeout_s)
    if not math.isfinite(timeout_s) or timeout_s <= 0.:
        raise ValueError('camera handoff timeout must be finite and positive')
    task = asyncio.current_task()
    if task is None:
        raise RuntimeError('camera session requires an asyncio Task')
    key = camera_session_key(camera_cfg)
    token = CameraSessionToken(key, vehicle, str(getattr(vehicle, 'robot_ip', '') or '').strip(),
                               str(action_id or ''), bool(live), task)
    slot = _SESSIONS.setdefault(key, _Slot())
    if slot.pending is not None:
        raise _busy(slot.pending, 'LIVE handoff cleanup pending')
    old = slot.owner
    if old is None:
        slot.owner = token
        return token
    if old.task is task:
        raise _busy(old, 'current task already owns this camera')
    if old.live or not token.live or not _same_amr(old, token):
        raise _busy(old)
    if old.task.get_loop() is not asyncio.get_running_loop():
        raise _busy(old, 'owner belongs to another event loop')
    slot.pending = token
    try:
        if not old.task.done() and not old.task.cancelling():
            old.task.cancel()
        try:
            await asyncio.wait_for(asyncio.shield(old.task), timeout=timeout_s)
        except asyncio.CancelledError:
            if task.cancelling():
                raise
            # A cancelled PREVIEW normally finishes by raising CancelledError.
        except asyncio.TimeoutError as exc:
            raise _busy(old, f'PREVIEW cleanup did not finish within {timeout_s:g}s') from exc
        except Exception:
            # A failed preview still has to explicitly release its owner below.
            pass
        if slot.pending is not token:
            raise _busy(token, 'handoff reservation changed')
        if slot.owner is old or not old.ended:
            raise _busy(old, 'PREVIEW task ended without confirmed camera cleanup')
        if slot.owner is not None:
            raise _busy(slot.owner, 'camera ownership changed during cleanup')
        slot.owner = token
        slot.pending = None
        return token
    finally:
        if slot.pending is token:
            slot.pending = None
        if slot.owner is None and slot.pending is None and _SESSIONS.get(key) is slot:
            _SESSIONS.pop(key, None)


def end_camera_session(token):
    """Release only this token, after its camera and file lease are closed."""
    if token is None or token.ended:
        return
    token.ended = True
    slot = _SESSIONS.get(token.camera_key)
    if slot is None:
        return
    if slot.owner is token:
        slot.owner = None
    if slot.pending is token:
        slot.pending = None
    if slot.owner is None and slot.pending is None:
        _SESSIONS.pop(token.camera_key, None)
