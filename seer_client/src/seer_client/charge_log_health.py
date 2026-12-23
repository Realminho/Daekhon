"""Observe the Adapter's persisted charging timeline from the WebUI process."""

from functools import lru_cache
import logging
import math
from pathlib import Path
import time

from .charge_log_view import read_records, time_kst

LOG_GAP_S = 60.
HEARTBEAT_S = 15.
_logger = logging.getLogger(__name__)


@lru_cache(maxsize=64)
def _last_event(path, size, modified_ns):
    # Read only the tail, and ignore an unfinished line while the writer appends.
    with path.open('rb') as stream:
        offset = max(0, size - 128 * 1024)
        stream.seek(offset)
        if offset:
            stream.readline()
        lines = stream.read(max(0, size - stream.tell())).splitlines(keepends=True)
    for event in read_records(line for line in reversed(lines) if line.endswith(b'\n')):
        stamp = event.get('at')
        if type(stamp) in (float, int) and math.isfinite(stamp) and stamp > 0.:
            return event
    return None


def last_log_event(status_path):
    if not status_path:
        return None
    folder = Path(status_path).parent
    day = time_kst(time.time())[:10]
    current = folder / f'charge-watch.{day}.jsonl'
    try:
        stat = current.stat()
        event = _last_event(current, stat.st_size, stat.st_mtime_ns)
        if event:
            return event
    except FileNotFoundError:
        pass
    dated = sorted(folder.glob('charge-watch.????-??-??.jsonl'), reverse=True)
    for path in (*dated, folder / 'charge-watch.jsonl', folder / 'charge-watch.previous.jsonl'):
        if path == current:
            continue
        try:
            stat = path.stat()
            event = _last_event(path, stat.st_size, stat.st_mtime_ns)
        except FileNotFoundError:
            continue
        if event:
            return event
    return None


def live_status(status_path, *, now=None):
    try:
        event = last_log_event(status_path)
    except OSError as exc:
        return dict(state='READ_ERROR', message=f'충전 로그 읽기 실패 · {exc}')
    if not event:
        return dict(state='WAIT_FIRST_LOG', message='충전 로그 첫 기록 대기')
    age = max(0., (time.time() if now is None else now) - event['at'])
    is_gap = age >= LOG_GAP_S
    label = '충전 로그 기록 중단 감지' if is_gap else '충전 로그 기록 정상'
    return dict(state='GAP' if is_gap else 'OK', last_record_at=event['at'], age_s=round(age, 1),
        message=f"{label} · 마지막 기록 {time_kst(event['at'])} · {age:.0f}초 경과")


def watch(web, shutdown):
    """Warn while the Adapter writer is silent, including with no browser open."""
    previous = {}
    while not shutdown.wait(5.):
        for key, controller in tuple(getattr(web, '_controllers', {}).items()):
            path = getattr(controller, 'controller_status_path', None)
            state = live_status(path)
            signature = state['state']
            if signature in {'GAP', 'READ_ERROR'} and signature != previous.get(key):
                _logger.warning('%s · %s', key, state['message'])
            previous[key] = signature
