"""Settle controller navigation before granting camera-3 motion ownership."""
from __future__ import annotations

import asyncio
import time
from collections.abc import Mapping

from .charge_motion import wait_robot_stopped


async def prepare_mode3_camera_handoff(vehicle, *, navigation_used, guard, timeout_s=3.):
    """STOP, cancel the completed approach, then verify fresh standstill.

    A task-status completion is not a measured zero velocity. No positive motion
    is issued here. The owning caller keeps other application navigation out.
    """
    deadline = time.monotonic() + float(timeout_s)
    sender = getattr(vehicle, 'send_command', None)
    if not callable(sender):
        raise RuntimeError('MODE3_CAMERA_HANDOFF_FAILED: controller sender unavailable')

    def remaining():
        guard()
        budget = deadline - time.monotonic()
        if budget <= 0.:
            raise RuntimeError('MODE3_CAMERA_HANDOFF_TIMEOUT: AMR 정지/이동 제어 정리 미확인')
        return budget

    async def command(name):
        budget = remaining()
        try:
            result = await asyncio.wait_for(sender(name, timeout=min(1., budget)), timeout=budget)
        except TimeoutError as exc:
            raise RuntimeError(f'MODE3_CAMERA_HANDOFF_TIMEOUT: {name} 응답 미확인') from exc
        remaining()
        if not isinstance(result, Mapping) or result.get('ret_code', 0) not in (0, None):
            raise RuntimeError(f'MODE3_CAMERA_HANDOFF_FAILED: {name} rejected {result!r}')

    await command('stop')
    if navigation_used:
        # API3003 applies only after the approach task reached terminal/arrival.
        # It removes any remaining navigation command before camera API2010.
        await command('cancel_task')
    await wait_robot_stopped(vehicle, guard=guard, timeout_s=remaining())
    remaining()
    return {'navigation_cleared': bool(navigation_used), 'standstill_verified': True}
