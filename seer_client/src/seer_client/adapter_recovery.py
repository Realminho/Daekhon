"""Watch managed Adapter services independently of browser polling."""

import logging
import time

from .status import read_controller_status_cache


CHECK_INTERVAL_S = 2.
BOOT_GRACE_S = 25.
OFFLINE_HOLD_S = 12.
RETRY_BACKOFF_S = (30.,)
EXIT_RETRY_BACKOFF_S = (2., 5., 10., 30.)
_BUSY_DOCK = {'accepted', 'initializing', 'running'}
_logger = logging.getLogger(__name__)


def safe_idle(snapshot, state):
    """Positive proof only. Stale BUSY is unknown, never permission to kill."""
    stamp = getattr(snapshot, 'state_ts', None)
    status_at = state.get('updated_at')
    if (type(stamp) not in (int,float) or type(status_at) not in (int,float)
            or not 0. <= time.time()-stamp <= 3. or not 0. <= time.time()-status_at <= 3.):
        return False
    safety = state.get('recovery_safety') or {}
    if (getattr(snapshot, 'driving', None) is not False or safety.get('stopped') is not True
            or safety.get('task_idle') is not True or safety.get('busy') is not False
            or state.get('task_status') not in {0,4}):
        return False
    for name in ('action_states','instant_action_states'):
        for action in getattr(snapshot,name,()) or ():
            if not isinstance(action,dict) or str(action.get('actionStatus',action.get('action_status',''))).upper() not in {'FINISHED','FAILED'}:
                return False
    if getattr(snapshot,'node_states',None) or getattr(snapshot,'edge_states',None):
        return False
    return not (getattr(snapshot,'active_action_type',None) or getattr(snapshot,'active_step_action_type',None)
                or str((state.get('dock_charge') or {}).get('state','')).lower() in _BUSY_DOCK
                or state.get('auto_charge_work_active') or state.get('motor_recovery_hold'))


def check_services(web, shutdown):
    """Observe the same local AMR link used for the WebUI ONLINE indicator."""
    for key, controller in getattr(web, '_controllers', {}).items():
        if shutdown.is_set():
            return
        recover = getattr(controller, 'recover_offline', None)
        if not callable(recover):
            continue
        try:
            snapshot = web._monitor_snapshot(key)
            path = controller.controller_status_path
            state = read_controller_status_cache(path, max_age_sec=15.) if path is not None else None
            state = state or {}
            dock = state.get('dock_charge') or {}
            busy = (getattr(snapshot, 'driving', None) is True
                or state.get('task_status') in {1,2,3}
                or str(dock.get('state') or '').lower() in _BUSY_DOCK
                or bool(state.get('auto_charge_work_active') or state.get('motor_recovery_hold')))
            started = getattr(controller, '_started_wall_at', None)
            safe = (safe_idle(snapshot, state) and not busy and started is not None
                    and state.get('updated_at',0.) >= started
                    and getattr(snapshot,'state_ts',0.) >= started)
            # The existing Adapter has its own non-destructive socket recovery.
            # While safety is unknown, let it recover rather than terminate it.
            from .watchdog_bridge import update_observation
            update_observation(controller, snapshot, state, safe=safe)
            telemetry = bool(started is not None and type(state.get('updated_at')) in (int,float)
                and started <= state['updated_at'] <= time.time()
                and time.time()-state['updated_at'] <= 15.)
            recover(snapshot, busy=busy or not safe, shutdown=shutdown, telemetry_fresh=telemetry)
        except Exception:
            _logger.exception('Adapter recovery check failed for %s', key)


def run(web, shutdown):
    while not shutdown.wait(CHECK_INTERVAL_S):
        check_services(web, shutdown)
