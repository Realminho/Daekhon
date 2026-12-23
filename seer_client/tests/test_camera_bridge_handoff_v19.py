"""Exercise real Adapter camera action handlers with offline task owners."""
import asyncio
import copy
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest


def adapter_for(vehicle):
    import seer_client.bridge as bridge
    bridge.install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    cfg = copy.deepcopy(get_config())
    bridge._disable_jibot_only_runtime_sources(cfg)
    adapter = Adapter(config=cfg)
    adapter._vehicle = vehicle
    adapter._update_instant_action_status = lambda *args, **kwargs: None
    adapter.order = None
    return adapter


def live_action():
    return SimpleNamespace(action_id='new-live', action_type='seerCameraDock', action_parameters=[])


@pytest.mark.asyncio
async def test_mode_two_finishes_on_camera_alignment_without_charge_or_contact_push(monkeypatch):
    import seer_client.dock_charge as charging
    import seer_client.docking_action as camera

    vehicle = SimpleNamespace(control=object(), io=SimpleNamespace(set_do=AsyncMock()))
    adapter = adapter_for(vehicle)
    align = AsyncMock(return_value=SimpleNamespace(success=True, phase='DOCKED', message='PASS'))
    charge = AsyncMock(side_effect=AssertionError('method 2 must finish with the camera action'))
    monkeypatch.setattr(camera, 'run_camera_docking', align)
    monkeypatch.setattr(charging, 'run_dock_charge', charge)
    action = live_action()
    action.action_parameters = [SimpleNamespace(key='dock_mode', value='marker')]

    result = await adapter._action_registry.execute(action, adapter)
    assert result.status.value == 'FINISHED', result.description
    align.assert_awaited_once()
    assert align.await_args.kwargs['marker_target_mode'] == 'marker'
    charge.assert_not_awaited()
    vehicle.io.set_do.assert_not_awaited()


async def drain(task, release):
    release.set()
    if not task.done() and not task.cancelling():
        task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass


@pytest.mark.asyncio
@pytest.mark.parametrize('registered', [False, True])
@pytest.mark.parametrize('already_cancelling', [False, True])
async def test_live_handoff_finds_direct_preview_and_never_cancels_cleanup_twice(
        monkeypatch, registered, already_cancelling):
    import seer_client.docking_action as runtime
    vehicle = SimpleNamespace(control=object())
    adapter = adapter_for(vehicle)
    adapter._seer_active_instant_tasks = {}
    entered, closing, release, closed = (asyncio.Event() for _ in range(4))

    async def preview():
        entered.set()
        try:
            await asyncio.Event().wait()
        finally:
            closing.set()
            await release.wait()
            closed.set()
            adapter._seer_active_instant_tasks.pop('preview', None)
            if adapter._seer_camera_dock_task is asyncio.current_task():
                adapter._seer_camera_dock_task = None
                adapter._seer_camera_dock_action_id = ''

    old = asyncio.create_task(preview())
    adapter._seer_camera_dock_task = old
    adapter._seer_camera_dock_action_id = 'preview'
    adapter._seer_camera_dock_live = False
    if registered:
        adapter._seer_active_instant_tasks['preview'] = {'task': old, 'action_type': 'seerCameraDockPreview'}
    await entered.wait()
    if already_cancelling:
        old.cancel()
        await closing.wait()

    async def camera(*args, **kwargs):
        assert closed.is_set() and old.done()
        return SimpleNamespace(success=True, phase='DOCKED', message='offline handoff complete')

    monkeypatch.setattr(runtime, 'run_camera_docking', camera)
    action_task = asyncio.create_task(adapter._action_registry.execute(live_action(), adapter))
    try:
        await asyncio.wait_for(closing.wait(), timeout=.5)
        await asyncio.sleep(.01)
        assert old.cancelling() == 1 and not action_task.done()
        release.set()
        result = await action_task
        assert result.status.value == 'FINISHED', result.description
        assert closed.is_set() and old.cancelled()
    finally:
        await drain(old, release)
        if not action_task.done():
            action_task.cancel()
            await asyncio.gather(action_task, return_exceptions=True)


@pytest.mark.asyncio
async def test_direct_live_owner_is_protected_when_instant_registry_is_empty(monkeypatch):
    import seer_client.docking_action as runtime
    adapter = adapter_for(SimpleNamespace(control=object()))
    adapter._seer_active_instant_tasks = {}
    entered, release = asyncio.Event(), asyncio.Event()

    async def owner():
        entered.set()
        await release.wait()

    old = asyncio.create_task(owner())
    adapter._seer_camera_dock_task = old
    adapter._seer_camera_dock_action_id = 'old-live'
    adapter._seer_camera_dock_live = True
    await entered.wait()
    camera = AsyncMock()
    monkeypatch.setattr(runtime, 'run_camera_docking', camera)
    try:
        result = await adapter._action_registry.execute(live_action(), adapter)
        assert result.status.value == 'FAILED' and 'LIVE is already active' in result.description
        assert old.cancelling() == 0 and not camera.await_count
    finally:
        await drain(old, release)


@pytest.mark.asyncio
async def test_existing_monitor_cleanup_is_not_cancelled_a_second_time(monkeypatch):
    import seer_client.docking_action as runtime
    adapter = adapter_for(SimpleNamespace(control=object()))
    entered, closing, release, closed = (asyncio.Event() for _ in range(4))

    async def monitor():
        entered.set()
        try:
            await asyncio.Event().wait()
        finally:
            closing.set()
            await release.wait()
            closed.set()

    old = asyncio.create_task(monitor())
    adapter._seer_camera_postdock_task = old
    await entered.wait()
    old.cancel()
    await closing.wait()

    async def camera(*args, **kwargs):
        assert closed.is_set()
        return SimpleNamespace(success=True, phase='DOCKED', message='offline')

    monkeypatch.setattr(runtime, 'run_camera_docking', camera)
    action_task = asyncio.create_task(adapter._action_registry.execute(live_action(), adapter))
    try:
        await asyncio.sleep(.01)
        assert not action_task.done() and old.cancelling() == 1
        release.set()
        result = await action_task
        assert result.status.value == 'FINISHED', result.description
        assert closed.is_set() and old.cancelled()
    finally:
        await drain(old, release)
        if not action_task.done():
            action_task.cancel()
            await asyncio.gather(action_task, return_exceptions=True)


@pytest.mark.asyncio
@pytest.mark.parametrize('request_live', [False, True])
async def test_rejected_preview_or_competing_live_preserves_contact_observer(monkeypatch, request_live):
    import seer_client.docking_action as runtime
    adapter = adapter_for(SimpleNamespace(control=object()))
    adapter._seer_active_instant_tasks = {}
    gate = asyncio.Event()
    observer = asyncio.create_task(gate.wait())
    owner = asyncio.create_task(gate.wait()) if request_live else None
    adapter._seer_camera_postdock_task = observer
    if owner is not None:
        adapter._seer_camera_dock_task = owner
        adapter._seer_camera_dock_action_id = 'existing-live'
        adapter._seer_camera_dock_live = True
    camera = AsyncMock()
    monkeypatch.setattr(runtime, 'run_camera_docking', camera)
    action = live_action() if request_live else SimpleNamespace(
        action_id='new-preview', action_type='seerCameraDockPreview', action_parameters=[])
    try:
        result = await adapter._action_registry.execute(action, adapter)
        assert result.status.value == 'FAILED'
        assert adapter._seer_camera_postdock_task is observer
        assert observer.cancelling() == 0 and not camera.await_count
        if owner is not None:
            assert owner.cancelling() == 0
    finally:
        gate.set()
        await asyncio.gather(observer, *([owner] if owner is not None else []))
