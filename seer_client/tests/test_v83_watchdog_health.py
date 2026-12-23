"""Watchdog-only tests; loopback HTTP, no AMR or charger commands."""
import http.client
import os
from pathlib import Path
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import run_watchdog as wd
from seer_client import watchdog_bridge as bridge


@pytest.fixture
def web(tmp_path,monkeypatch):
    monkeypatch.setenv('SEER_WATCHDOG_ROOT',str(tmp_path))
    monkeypatch.setenv('SEER_WATCHDOG_HEALTH_TOKEN','test-token')
    calls=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def do_GET(self):
            calls.append(('GET',self.path)); self.send_response(401); self.end_headers()
        def do_POST(self):
            calls.append(('POST',self.path)); self.send_response(401); self.end_headers()
    server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    w=SimpleNamespace(_server=server,port=server.server_port,_controllers={},calls=calls)
    assert bridge.install_health_probe(w)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    try: yield w
    finally: server.shutdown();server.server_close();thread.join()


def request(web,method,path,headers=None):
    c=http.client.HTTPConnection('127.0.0.1',web.port,timeout=2.)
    try:
        c.request(method,path,headers=headers or {});r=c.getresponse()
        return r.status,r.read()
    finally: c.close()


def test_health_probe_auth_and_no_control_routes(web):
    assert bridge.probe_http(web.port,'127.0.0.1','test-token')=='OK'
    assert bridge.probe_http(web.port,'127.0.0.1','wrong')=='REJECTED'
    assert request(web,'HEAD',bridge.HEALTH_PATH)==(404,b'')
    assert request(web,'HEAD','/')[0]==501
    assert web.calls==[]
    assert request(web,'GET','/')[0]==401
    assert request(web,'GET',bridge.HEALTH_PATH,{bridge.HEALTH_HEADER:'test-token'})[0]==401
    assert request(web,'POST',bridge.HEALTH_PATH,{bridge.HEALTH_HEADER:'test-token'})[0]==401
    assert web.calls==[('GET','/'),('GET',bridge.HEALTH_PATH),('POST',bridge.HEALTH_PATH)]


@pytest.mark.parametrize('fresh,http_state,expected',[
    (True,'OK','WEBUI_HEALTHY'),(True,'UNAVAILABLE','WEBUI_HTTP_DEGRADED'),
    (True,'SERVER_ERROR','WEBUI_HTTP_DEGRADED'),(True,'REJECTED','WEBUI_HEALTH_PROBE_UNVERIFIED'),
    (False,'OK','WEBUI_HEARTBEAT_STALE'),(False,'REJECTED','WEBUI_HEALTH_PROBE_UNVERIFIED'),
    (False,'NO_ENDPOINT','WEBUI_HEALTH_PROBE_UNVERIFIED'),(False,'UNAVAILABLE','WEBUI_UNRESPONSIVE'),
    (False,'SERVER_ERROR','WEBUI_UNRESPONSIVE')])
def test_health_matrix(fresh,http_state,expected):
    assert wd.health_state(fresh,http_state)==expected


def test_stale_heartbeat_still_probes_current_child(web):
    stamp=time.time()-60
    assert wd.webui_health(dict(pid=9,at=stamp,port=web.port),9,time.time(),'test-token')==(False,'OK')
    assert wd.webui_health(dict(pid=8,at=stamp,port=web.port),9,time.time(),'test-token')==(False,'NO_ENDPOINT')
    assert wd.webui_health(dict(pid=9,at=time.time(),port=web.port),9,time.time(),'test-token')==(True,'OK')


def test_recovered_http_blocks_pending_recovery(web,tmp_path):
    bridge.write(tmp_path/'recover-request.json',dict(pid=os.getpid(),at=time.time()))
    # Would otherwise be permitted if all adapters were stopped.
    web._controllers={'demo':SimpleNamespace(_process=None)}
    assert not bridge.recovery_requested(web)


def test_http_unavailable_requires_positive_safety(web,tmp_path,monkeypatch):
    bridge.write(tmp_path/'recover-request.json',dict(pid=os.getpid(),at=time.time()))
    monkeypatch.setattr(bridge,'probe_http',lambda *a:'UNAVAILABLE')
    web._controllers={'demo':SimpleNamespace(_process=object())}
    web._monitor_snapshot=lambda key: None
    monkeypatch.setattr(bridge,'safe_now',lambda *a:False)
    assert not bridge.recovery_requested(web)
    monkeypatch.setattr(bridge,'safe_now',lambda *a:True)
    assert bridge.recovery_requested(web)


def test_real_watchdog_child_healthy_without_basic_auth(tmp_path,monkeypatch):
    monkeypatch.setattr(wd,'ROOT',tmp_path)
    monkeypatch.setattr(wd,'POLL_S',.025)
    monkeypatch.setattr(wd,'BOOT_GRACE_S',0.)
    monkeypatch.setattr(wd,'HTTP_FAILURE_S',.05)
    monkeypatch.delenv('SEER_WATCHDOG_ALERT_URL',raising=False)
    child=tmp_path/'run_webui.py'
    child.write_text('''import os,time,pathlib,threading
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from types import SimpleNamespace
from seer_client import watchdog_bridge as b
class H(BaseHTTPRequestHandler):
 def log_message(self,*a):pass
 def do_GET(self):self.send_response(401);self.end_headers()
s=ThreadingHTTPServer(('127.0.0.1',0),H)
w=SimpleNamespace(_server=s,port=s.server_port)
b.install_health_probe(w)
threading.Thread(target=s.serve_forever,daemon=True).start()
for i in range(20):
 b.heartbeat(w);time.sleep(.03)
(b.root()/'operator-stop.json').write_text('{}')
s.shutdown()
''')
    # Exiting the HTTP server after the operator marker is intentional.
    assert wd.run([],tmp_path/'watch')==0
    logs=(tmp_path/'watch'/'watchdog.jsonl').read_text()
    assert 'WEBUI_HEALTHY' in logs
    assert 'WEBUI_UNRESPONSIVE' not in logs
    assert not (tmp_path/'watch'/'recover-request.json').exists()


@pytest.mark.parametrize('status,expected',[(401,'REJECTED'),(403,'REJECTED'),(501,'REJECTED'),(503,'SERVER_ERROR'),(204,'REJECTED')])
def test_http_response_status_not_confused_with_health(monkeypatch,status,expected):
    class Connection:
        def __init__(self,*a,**kw): pass
        def request(self,*a,**kw): pass
        def getresponse(self): return SimpleNamespace(status=status,getheader=lambda name:None)
        def close(self): pass
    monkeypatch.setattr(bridge.http.client,'HTTPConnection',Connection)
    assert bridge.probe_http(1234,'127.0.0.1','test-token')==expected
