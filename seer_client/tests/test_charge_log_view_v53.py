import csv
from datetime import datetime, timezone
import io
import json
from types import SimpleNamespace

from seer_client.charge_log_view import CSV_HEADERS, csv_export, time_kst
from seer_client.charge_watch_log import record
from test_post_charge_dz_ui_v14 import ui as web_ui
from test_post_charge_speed_ui_v13 import Handler


EARLIER = datetime(2026,11,25,14,59,59,123000,tzinfo=timezone.utc).timestamp()
LATER = datetime(2026,11,25,15,0,0,45000,tzinfo=timezone.utc).timestamp()


def test_old_log_is_sorted_across_midnight_and_retains_milliseconds():
    first = dict(at=EARLIER, kind='DO2_FEEDBACK', detail=dict(state=False, message='접점 상태 대기'))
    last = dict(at=LATER, kind='CHARGER_COMM', source='AUTO_CHARGE',
                detail=dict(request_at=EARLIER, requested_mode='MANUAL', start_requested=True, error='=UNTRUSTED()'),
                context=dict(amr_charge=dict(charging=False,current_a=-2.37,observed_at=LATER),
                             do2=dict(state=True,observed_at=LATER,fresh=True),
                             charger=dict(mode='MANUAL',status=dict(output_current=0,charging_signal=False))))
    raw = (json.dumps(last)+'\n{malformed}\n'+json.dumps(first)+'\n').encode()
    payload = csv_export(raw)
    assert payload.startswith(b'\xef\xbb\xbf')
    reader = csv.DictReader(io.StringIO(payload.decode('utf-8-sig')))
    assert tuple(reader.fieldnames) == CSV_HEADERS
    earlier, later = list(reader)
    assert earlier['기록 시각 (KST)'] == '2026-11-25 23:59:59.123 KST'
    assert earlier['DO2 실출력'] == 'OFF'
    assert earlier['사유 / 메시지'] == '접점 상태 대기'
    assert later['기록 시각 (KST)'] == '2026-11-26 00:00:00.045 KST'
    assert later['요청 시각 (KST)'] == earlier['기록 시각 (KST)']
    assert later['요청 모드'] == 'MANUAL' and later['START 요청'] == 'ON'
    assert later['출력 전류 (A)'] == '0' and later['배터리 전류 (A)'] == '-2.37'
    assert later['DO2 실출력'] == 'ON' and later['충전기 신호'] == 'OFF'
    assert later['사유 / 메시지'] == "'=UNTRUSTED()"


def test_new_jsonl_has_both_epoch_and_readable_kst(monkeypatch, tmp_path):
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'status.json'))
    vehicle = SimpleNamespace(auto_charge=SimpleNamespace(), _battery=21.)
    record(vehicle,'AUTO_POLICY',{'message':'충전 재시도 대기'})
    logfile = next(tmp_path.glob('charge-watch.????-??-??.jsonl'))
    written = json.loads(logfile.read_text(encoding='utf-8'))
    assert written['at_kst'] == time_kst(written['at'])
    assert written['at_kst'].endswith(' KST')
    assert logfile.name == f"charge-watch.{written['at_kst'][:10]}.jsonl"


def test_csv_button_is_above_diagnostics_and_downloads_csv(web_ui,monkeypatch,tmp_path):
    from seer_client import webui
    _,web=web_ui
    (tmp_path/'charge-watch.jsonl').write_text(json.dumps(dict(at=LATER,kind='CHARGER_COMM'))+'\n',encoding='utf-8')
    monkeypatch.setitem(webui._SEER_MAP_VIEWS,'seer:R1',{'controller_status_path':tmp_path/'status.json'})
    page=Handler('/auto-charge')
    web._dispatch_get(page)
    html=page.response[1]
    assert html.index('자동충전 로그 다운로드 (CSV)') < html.index('data-ac-charge-log')
    assert '기록 시각 (KST)' in html and '원본 JSONL' in html
    assert '/seer/auto-charge/log?key=seer%3AR1&amp;format=csv' in html

    class DownloadHandler(Handler):
        def _query(self):return {'key':'seer:R1','format':'csv'}
        def send_response(self,status):self.status=status
        def send_header(self,name,value):self.headers_sent[name]=value
        def end_headers(self):pass

    handler=DownloadHandler('/seer/auto-charge/log?key=seer%3AR1&format=csv')
    handler.wfile,handler.headers_sent=io.BytesIO(),{}
    web._dispatch_get(handler)
    assert handler.status==200
    assert handler.headers_sent['Content-Disposition']=='attachment; filename="auto-charge-KST.csv"'
    assert '2026-11-26 00:00:00.045 KST' in handler.wfile.getvalue().decode('utf-8-sig')
