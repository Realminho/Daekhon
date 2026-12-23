import csv
import io
import json
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import parse_qsl, urlencode, urlsplit

from seer_client.charge_watch_log import download, record, write_download
from seer_client.docking_action import DockingSessionRecorder
from test_charge_log_view_v53 import EARLIER, LATER, web_ui
from test_post_charge_speed_ui_v13 import Handler


def test_charger_logs_keep_legacy_and_both_dates_across_korea_midnight(monkeypatch, tmp_path):
    cache = tmp_path/'status.json'
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH', str(cache))
    old_file = tmp_path/'charge-watch.previous.jsonl'
    old_line = json.dumps(dict(at=LATER-0.1, kind='LEGACY'))+'\n'
    old_file.write_text(old_line, encoding='utf-8')
    old_current = tmp_path/'charge-watch.jsonl'
    old_current.write_bytes(b'{"incomplete":')

    robot = SimpleNamespace(auto_charge=SimpleNamespace(), _battery=49.)
    clock = iter((EARLIER, LATER, LATER+1))
    monkeypatch.setattr('seer_client.charge_watch_log.time.time', lambda: next(clock))
    for label in ('BEFORE_MIDNIGHT', 'AFTER_MIDNIGHT', 'SAME_DAY'):
        record(robot, label, {})

    assert old_file.read_text(encoding='utf-8') == old_line
    assert old_current.read_bytes() == b'{"incomplete":'
    assert sorted(path.name for path in tmp_path.glob('charge-watch.????-??-??.jsonl')) == [
        'charge-watch.2026-11-25.jsonl', 'charge-watch.2026-11-26.jsonl',
    ]
    raw = [json.loads(line)['kind'] for line in download(cache).splitlines()]
    assert raw == ['LEGACY', 'BEFORE_MIDNIGHT', 'AFTER_MIDNIGHT', 'SAME_DAY']

    csv_file = io.BytesIO()
    assert write_download(csv_file, cache, as_csv=True) == 'OK'
    rows = csv.DictReader(io.StringIO(csv_file.getvalue().decode('utf-8-sig')))
    assert [row['이벤트'] for row in rows] == ['BEFORE_MIDNIGHT', 'LEGACY', 'AFTER_MIDNIGHT', 'SAME_DAY']


def test_charger_log_over_the_v59_size_limit_is_appended_and_exported(monkeypatch, tmp_path):
    cache = tmp_path/'status.json'
    path = tmp_path/'charge-watch.2026-11-26.jsonl'
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH', str(cache))
    monkeypatch.setattr('seer_client.charge_watch_log.time.time', lambda: LATER)
    line = (json.dumps(dict(at=LATER, kind='LARGE_LOG', detail={'message':'x'*1000}))+'\n').encode()
    with path.open('wb') as out:
        for _ in range(9000):
            out.write(line)
    size = path.stat().st_size
    assert size > 8*1024*1024+65536
    robot = SimpleNamespace(auto_charge=SimpleNamespace(), _battery=49.)
    record(robot, 'APPENDED', {})
    assert path.stat().st_size > size
    assert not (tmp_path/'charge-watch.previous.jsonl').exists()
    output = io.BytesIO()
    assert write_download(output, cache) == 'OK'
    assert len(output.getbuffer()) == path.stat().st_size
    assert json.loads(output.getvalue().splitlines()[-1])['kind'] == 'APPENDED'


class RecordingHandler(Handler):
    def __init__(self, path):
        super().__init__(path)
        self.status = None
        self.wfile = io.BytesIO()

    def _query(self):
        return dict(parse_qsl(urlsplit(self.path).query))

    def send_response(self, status):
        self.status = status

    def send_header(self, name, value):
        pass

    def end_headers(self):
        pass


def test_docking_archives_use_kst_and_webui_reads_old_and_new_folders(web_ui):
    _, web = web_ui
    runtime = Path(web._seer_member_bindings['seer:R1']['runtime_dir'])
    root = runtime/'seer-docking-recordings'
    flat = root/'20261124-235859_live_abc001'
    flat.mkdir(parents=True)
    (flat/'telemetry.csv').write_bytes(b'legacy-recording\n')
    (flat/'camera_commands.avi').write_bytes(b'placeholder-legacy')
    names = [flat.name]
    for index, (stamp, day) in enumerate(((EARLIER, '2026-11-25'), (LATER, '2026-11-26'))):
        recorder = DockingSessionRecorder(root, session_id=f'session-{index:03d}', started_at=stamp,
            robot_ip='192.0.2.24', action_id='dock-test', run_mode='MARKER_LIVE', config={'enabled':True})
        recorder.log_telemetry({'timestamp_epoch_s':stamp, 'phase':'DOCKED'})
        recorder.finish(status='finished', phase='DOCKED', message='ok')
        assert recorder.session_dir.parent == root/day
        meta = json.loads(recorder.meta_path.read_text(encoding='utf-8'))
        assert meta['started_at_iso'].startswith(day) and meta['started_at_iso'].endswith('+09:00')
        recorder.video_path.write_bytes(b'placeholder-dated')
        names.append(recorder.session_name)

    query = dict(robot='seer:R1')
    listing = RecordingHandler('/seer/docking/recordings.json?'+urlencode(query))
    web._dispatch_get(listing)
    assert [entry['session'] for entry in listing.response[1]['entries']] == list(reversed(names))
    for session in names:
        download_query = urlencode(dict(query, session=session, name='telemetry.csv'))
        handler = RecordingHandler('/seer/docking/recording/file?'+download_query)
        web._dispatch_get(handler)
        assert handler.status == 200 and handler.wfile.getvalue()
        replay = RecordingHandler('/seer/docking/replay?'+urlencode(dict(query, session=session)))
        web._dispatch_get(replay)
        assert replay.response[0] == 200
