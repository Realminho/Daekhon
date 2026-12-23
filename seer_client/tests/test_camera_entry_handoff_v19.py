"""Actual camera runtime PREVIEW -> LIVE handoff without an Adapter registry."""
import asyncio

import pytest

from test_camera_cleanup_v19 import _start_camera_case, _entered, _drain_test_task


@pytest.mark.asyncio
@pytest.mark.parametrize('already_cancelling', [False, True])
async def test_common_runtime_waits_for_preview_read_close_and_lease_before_live_open(
        monkeypatch, tmp_path, already_cancelling):
    import seer_client.docking_action as runtime
    real_runner = runtime.run_camera_docking

    # Reuse the fake native-worker fixture, but run an actual PREVIEW rather
    # than its default post-dock observer. There is no Adapter registry here.
    async def preview_runner(*args, **kwargs):
        kwargs.update(live=False, dock_mode='classic', postdock_monitor=False)
        return await real_runner(*args, **kwargs)

    monkeypatch.setattr(runtime, 'run_camera_docking', preview_runner)
    case = _start_camera_case(monkeypatch, tmp_path, blocked='read')
    live = None
    try:
        await _entered(case.phases['read'])
        case.phases['close'].released.clear()
        if already_cancelling:
            case.task.cancel()
            await asyncio.sleep(.01)

        async def live_preflight(*args, **kwargs):
            case.events.append('live_preflight')
            assert case.phases['close'].finished.is_set()
            assert case.counts['release'] == 1 and case.task.done()
            return {}, {}, ''

        monkeypatch.setattr(runtime, '_live_control_preflight', live_preflight)
        live = asyncio.create_task(real_runner(case.vehicle, live=True, dock_mode='classic',
            action_id='direct-auto-live', config_path=tmp_path / 'config.json'))
        await asyncio.sleep(.03)
        assert not live.done() and case.task.cancelling() == 1
        assert case.counts['open'] == 1 and case.counts['release'] == 0
        case.phases['read'].released.set()
        await _entered(case.phases['close'])
        assert not live.done() and 'live_preflight' not in case.events
        assert case.counts['release'] == 0
        case.phases['close'].released.set()
        result = await asyncio.wait_for(asyncio.shield(live), 2.)
        # Deliberately end the fake LIVE at its first read, after proving it
        # actually acquired/opened the camera. This is not a hardware failure.
        assert not result.success and 'OFFLINE_READ_ENDED' in result.message
        assert case.counts['open'] == case.counts['close'] == case.counts['release'] == 2
        assert case.events.index('close_end') < case.events.index('release') < case.events.index('live_preflight')
        first_open = case.events.index('open_begin')
        second_open = case.events.index('open_begin', first_open + 1)
        assert case.events.index('live_preflight') < second_open
        assert not case.session_registry
    finally:
        await _drain_test_task(case)
        if live is not None and not live.done():
            live.cancel()
            try:
                await asyncio.wait_for(asyncio.shield(live), 2.)
            except (asyncio.CancelledError, Exception):
                pass
