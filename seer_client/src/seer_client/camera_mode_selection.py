"""Per-AMR UI choices and a non-driving PREVIEW target-selection mailbox."""
from __future__ import annotations
import math
import re
import threading
import time
import uuid
from pathlib import Path

from .marker_target import MODE_FOLDERS
from .runtime_mailbox import atomic_write_json, read_json_snapshot

FILENAME = 'seer-docking-mode-selection.json'
LIVE_MODES = ('classic', 'marker', 'marker_charge_creep', 'marker_pin_insert',
              'marker_two_stage', 'marker_reapproach', 'marker_heading_align')
_LOCK = threading.RLock()


def load_selection(runtime, *, robot_ip):
    path = Path(runtime) / FILENAME
    if not path.is_file():
        return dict(preview_target_mode='marker', live_dock_mode='classic', preview_revision='', updated_at=0.)
    data = read_json_snapshot(path)
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('robot_ip') != str(robot_ip):
        raise ValueError('카메라 선택 설정의 형식/AMR IP가 다릅니다')
    if data.get('preview_target_mode') not in MODE_FOLDERS or data.get('live_dock_mode') not in LIVE_MODES:
        raise ValueError('지원하지 않는 카메라 선택 설정입니다')
    return dict(data)


def save_selection(runtime, *, robot_ip, preview_target_mode=None, live_dock_mode=None):
    if preview_target_mode is not None and preview_target_mode not in MODE_FOLDERS:
        raise ValueError('잘못된 미리보기/저장 정답 방식')
    if live_dock_mode is not None and live_dock_mode not in LIVE_MODES:
        raise ValueError('잘못된 LIVE 도킹 방식')
    with _LOCK:
        data = load_selection(runtime, robot_ip=robot_ip)
        if preview_target_mode is not None:
            data.update(preview_target_mode=preview_target_mode, preview_revision=uuid.uuid4().hex)
        if live_dock_mode is not None:
            data['live_dock_mode'] = live_dock_mode
        data.update(schema=1, robot_ip=str(robot_ip), updated_at=time.time())
        atomic_write_json(Path(runtime) / FILENAME, data)
        return dict(data)


class PreviewSelection:
    """Only PREVIEW calls this. LIVE goals never read changing UI preferences."""
    def __init__(self, runtime, *, robot_ip, initial_revision=None):
        self.runtime, self.robot_ip = Path(runtime), str(robot_ip)
        try:
            current = load_selection(runtime, robot_ip=robot_ip)
        except (ValueError, OSError, TimeoutError):
            current = {}
        self.revision = current.get('preview_revision', '') if initial_revision is None else str(initial_revision)

    def poll(self):
        data = load_selection(self.runtime, robot_ip=self.robot_ip)
        revision = data.get('preview_revision', '')
        if revision == self.revision:
            return None
        self.revision = revision
        return data['preview_target_mode']


def fresh_age(value, *, maximum=1.5):
    """Zero is a fresh sample; missing, nonfinite and negative ages are not."""
    try:
        age = float(value)
        return math.isfinite(age) and 0. <= age <= maximum
    except (TypeError, ValueError, OverflowError):
        return False


def render_selected(html, name, value):
    """Mark only the named control in our server-rendered camera forms."""
    pattern = re.compile(r'(<select\b[^>]*\bname="' + re.escape(name) + r'"[^>]*>)(.*?)(</select>)', re.S)
    def field(match):
        def option(found):
            tag = re.sub(r'\s+selected\b(?:="[^"]*")?', '', found.group())
            return tag[:-1] + ' selected>' if f'value="{value}"' in tag else tag
        return match[1] + re.sub(r'<option\b[^>]*>', option, match[2]) + match[3]
    return pattern.sub(field, html)
