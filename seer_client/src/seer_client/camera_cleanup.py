"""Drain native camera work before handing the device to another action."""
from __future__ import annotations

import asyncio


async def drain_camera_task(task):
    """Wait for real completion despite repeated cancellation of the waiter."""
    while not task.done():
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            # The task itself may have completed by cancellation. result()
            # below distinguishes that from cancellation of this waiter.
            continue
    return task.result()


async def camera_thread_call(function, *args, on_result=None, **kwargs):
    """Cancellation never abandons an open/read/probe running in a thread.

    on_result records an opened source before cancellation is re-raised, so the
    owning runtime's finally block can close it exactly once.
    """
    task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
    try:
        result = await asyncio.shield(task)
    except asyncio.CancelledError as cancelled:
        try:
            result = await drain_camera_task(task)
        except Exception as exc:
            add_note = getattr(cancelled, 'add_note', None)
            if callable(add_note):
                add_note(f'camera worker finished with {type(exc).__name__}: {exc}')
            raise cancelled
        if on_result is not None:
            on_result(result)
        raise
    if on_result is not None:
        on_result(result)
    return result


async def complete_camera_cleanup(cleanup):
    """A second Stop cannot interrupt close/lease release already in progress."""
    task = asyncio.create_task(cleanup)
    try:
        return await asyncio.shield(task)
    except asyncio.CancelledError as cancelled:
        try:
            await drain_camera_task(task)
        except Exception as exc:
            add_note = getattr(cancelled, 'add_note', None)
            if callable(add_note):
                add_note(f'camera cleanup finished with {type(exc).__name__}: {exc}')
        raise
