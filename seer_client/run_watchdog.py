"""Independent WebUI/Adapter watchdog. Start via the normal START_WEBUI BATs.

No control packets are sent here. A WebUI hang is detected even if its
internal threads stop. Restart only after the old WebUI and all its managed
Adapter PIDs are gone and recent positive safety evidence exists. Otherwise
keep the Adapter (and its charge loop) running and raise a critical alert.
"""
from __future__ import annotations
import json
import os
from pathlib import Path
import signal
import secrets
import queue
import threading
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'src'))
from seer_client.watchdog_bridge import read, write, probe_http

POLL_S = 5.
BOOT_GRACE_S = 90.
HEARTBEAT_STALE_S = 20.
HTTP_FAILURE_S = 30.
OFFLINE_CRITICAL_S = 60.
REPEAT_ALERT_S = 120.
RESTART_BACKOFF_S = (5.,15.,30.,60.)


def pid_alive(pid):
    """Conservative: any ambiguous PID/access failure is treated as alive."""
    if type(pid) is not int or pid <= 0:
        return True
    if os.name == 'nt':
        import ctypes
        from ctypes import wintypes
        k = ctypes.WinDLL('kernel32',use_last_error=True)
        k.OpenProcess.argtypes = (wintypes.DWORD,wintypes.BOOL,wintypes.DWORD)
        k.OpenProcess.restype = wintypes.HANDLE
        k.GetExitCodeProcess.argtypes = (wintypes.HANDLE,ctypes.POINTER(wintypes.DWORD))
        k.GetExitCodeProcess.restype = wintypes.BOOL
        k.CloseHandle.argtypes = (wintypes.HANDLE,)
        handle=k.OpenProcess(0x1000,False,pid)
        if not handle:
            return ctypes.get_last_error() != 87  # ERROR_INVALID_PARAMETER: no such PID
        try:
            code=wintypes.DWORD()
            return not k.GetExitCodeProcess(handle,ctypes.byref(code)) or code.value == 259
        finally:
            k.CloseHandle(handle)
    try:
        os.kill(pid,0)
        return True
    except ProcessLookupError:
        return False
    except OSError:
        return True


def lock_root(base):
    """OS file lock, not a stale PID file. Keep the handle open for lifetime."""
    base.mkdir(parents=True,exist_ok=True)
    stream=(base/'watchdog.lock').open('a+b')
    if stream.tell()==0:
        stream.write(b'0');stream.flush()
    stream.seek(0)
    try:
        if os.name=='nt':
            import msvcrt
            msvcrt.locking(stream.fileno(),msvcrt.LK_NBLCK,1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
    except OSError:
        stream.close()
        raise RuntimeError('다른 Watchdog 실행 중: 중복 실행 금지')
    return stream


def registry(base):
    return [read(p) for p in sorted(base.glob('adapter-*.json'))]


def safe_record(row, now):
    stamp=row.get('safe_at')
    return (row.get('safe') is True and type(stamp) in (float,int) and 0. <= now-stamp <= 3.)


def restart_allowed(rows, *, now, alive=pid_alive, proof_max_age=10.):
    if not rows:
        return False,'Adapter 소유권 기록 없음'
    for row in rows:
        if not row or row.get('phase') not in {'running','stopping','stopped','exited'}:
            return False,'Adapter 시작/소유권 상태 불명'
        pid=row.get('pid')
        if row.get('phase') in {'running','stopping'} and (pid is None or alive(pid)):
            return False,'기존 Adapter 생존 또는 PID 미확인 · 중복 실행 금지'
        if row.get('requested') is True:
            stamp=row.get('safe_at')
            if (row.get('safe') is not True or type(stamp) not in (int,float)
                    or not 0. <= now-stamp <= proof_max_age):
                return False,'최근 실제 정지/작업 상태 증거 없음 · 자동 재시작 보류'
        elif row.get('requested') is not False:
            return False,'운영자 실행 의도 미확인'
    return True,'기존 프로세스 종료 및 최근 정지 상태 확인'


class Alerts:
    def __init__(self,base,*,clock=time.time):
        self.base=base; self.clock=clock; self.last={}
        # Optional only. An external endpoint is never assumed configured.
        self.webhook=os.getenv('SEER_WATCHDOG_ALERT_URL','').strip()
        self.queue=queue.Queue(maxsize=32)
        self.log_lock=threading.Lock()
        if self.webhook:
            threading.Thread(target=self._deliver,daemon=True,name='seer-watchdog-alerts').start()

    def log(self,code,message,**detail):
        event=dict(at=self.clock(),code=code,message=message,**detail)
        path=self.base/'watchdog.jsonl'
        try:
            with self.log_lock:
                if path.exists() and path.stat().st_size>=5*1024*1024:
                    path.replace(path.with_name('watchdog.previous.jsonl'))
                with path.open('a',encoding='utf-8') as out:
                    out.write(json.dumps(event,ensure_ascii=False)+'\n')
        except OSError as exc:
            print('Watchdog log write error:',exc,flush=True)
        print(time.strftime('%Y-%m-%d %H:%M:%S'),code,message,flush=True)
        return event

    def alert(self,key,message,**detail):
        now=self.clock()
        if now-self.last.get(key,-1e20)<REPEAT_ALERT_S:
            return
        self.last[key]=now
        event=self.log(key,message,severity='CRITICAL',**detail)
        # Durable, separate queue for site alert consumers; never claim delivery
        # if no external endpoint is configured or delivery fails.
        try:
            path=self.base/'alerts.jsonl'
            if path.exists() and path.stat().st_size>=5*1024*1024:
                path.replace(path.with_name('alerts.previous.jsonl'))
            with path.open('a',encoding='utf-8') as out:
                out.write(json.dumps(event,ensure_ascii=False)+'\n')
        except OSError as exc:
            self.log('ALERT_WRITE_FAILED',str(exc))
        if self.webhook:
            try:
                self.queue.put_nowait(event)
            except queue.Full:
                self.log('ALERT_DELIVERY_DEFERRED',key,error='delivery queue full')

    def _deliver(self):
        while True:
            event=self.queue.get()
            try:
                request=urllib.request.Request(self.webhook,data=json.dumps(event,ensure_ascii=False).encode('utf-8'),
                    headers={'Content-Type':'application/json'},method='POST')
                with urllib.request.urlopen(request,timeout=2.) as response:
                    if not 200 <= response.status < 300:
                        raise RuntimeError('HTTP '+str(response.status))
                self.log('ALERT_DELIVERED',event['code'])
            except Exception as exc:
                self.log('ALERT_DELIVERY_FAILED',event['code'],error=type(exc).__name__)
            finally:
                self.queue.task_done()

    def clear(self,key):
        if key in self.last:
            self.last.pop(key,None)
            self.log('RECOVERED',key)


def webui_health(hb,pid,now,token,*,probe=probe_http):
    """Only a current-child heartbeat can supply the target endpoint.

    Probe a known endpoint even when heartbeat is stale, independently.
    A rejected probe is not proof of a server outage.
    """
    if hb.get('pid')!=pid:
        return False,'NO_ENDPOINT'
    stamp=hb.get('at')
    fresh=type(stamp) in (int,float) and 0.<=now-stamp<=HEARTBEAT_STALE_S
    return fresh,probe(hb.get('port'),hb.get('host','127.0.0.1'),token)


def health_state(hb_ok,http_state):
    if hb_ok and http_state=='OK':
        return 'WEBUI_HEALTHY'
    if not hb_ok and http_state in {'UNAVAILABLE','SERVER_ERROR'}:
        return 'WEBUI_UNRESPONSIVE'
    if not hb_ok and http_state=='OK':
        return 'WEBUI_HEARTBEAT_STALE'
    if http_state in {'REJECTED','NO_ENDPOINT'}:
        return 'WEBUI_HEALTH_PROBE_UNVERIFIED'
    return 'WEBUI_HTTP_DEGRADED'


HEALTH_ALERTS={
    'WEBUI_UNRESPONSIVE':'WebUI heartbeat 및 전용 HTTP 응답 동시 장기 실패 · 독립 감시 중',
    'WEBUI_HEARTBEAT_STALE':'WebUI HTTP 정상 · heartbeat 갱신 지연 · 자동 재시작 보류',
    'WEBUI_HEALTH_PROBE_UNVERIFIED':'WebUI 전용 상태 확인 미검증 · 인증/경로/heartbeat 확인 필요 · 자동 재시작 보류',
    'WEBUI_HTTP_DEGRADED':'WebUI heartbeat 정상 · 전용 HTTP 응답 지연 · 자동 재시작 보류',
}


def monitor_adapters(base,alerts,offline_since,now):
    for row in registry(base):
        if row.get('requested') is not True:
            continue
        name=row.get('name','unknown')
        status_path=row.get('status_path')
        state=read(status_path) if status_path else {}
        stamp=state.get('updated_at')
        state_fresh=type(stamp) in (int,float) and 0. <= now-stamp <= 15. and stamp >= (row.get('started_at') or now)
        vda_path=row.get('vda_path')
        vda=read(vda_path) if vda_path else {}
        vda_at=vda.get('updated_at')
        errors=vda.get('errors')
        linked=(isinstance(errors,list) and all(isinstance(e,dict) and
                str(e.get('errorType') or e.get('error_type') or '').upper() not in
                {'JIBOT_CONNECTION_LOST','SEER_CONNECTION_LOST','VEHICLE_LINK_LOST'} for e in errors))
        online=(row.get('phase')=='running' and pid_alive(row.get('pid')) and state_fresh and linked
                and type(vda_at) in (int,float) and 0. <= now-vda_at<=15.
                and vda_at >= (row.get('started_at') or now))
        # The VDA and direct controller files are produced by the Adapter,
        # independently of the WebUI process and its polling threads.
        key='ADAPTER_OFFLINE:'+name
        if online:
            offline_since.pop(key,None);alerts.clear(key)
        elif now-offline_since.setdefault(key,now)>=OFFLINE_CRITICAL_S:
            alerts.alert(key,'Adapter ONLINE/최신 AMR 상태 장기 미확인',last_soc=row.get('last_soc'),
                         last_soc_at=row.get('last_soc_at'),direct_cache_fresh=state_fresh)
        soc=state.get('auto_charge_soc_status') or {}
        soc_value=soc.get('value')
        soc_age=soc.get('age_s')
        soc_valid=(state_fresh and soc.get('fresh') is True and type(soc_age) in (int,float)
                   and 0. <= soc_age+now-stamp <= 15. and type(soc_value) in (int,float))
        key='BATTERY_LOW:'+name
        if soc_valid and soc_value <= 20:
            alerts.alert(key,'배터리 저전력 위험',soc=soc_value)
        elif soc_valid and soc_value > 22:
            alerts.clear(key)
        active_alerts=(state.get('discharge_alerts') or {}) if state_fresh else {}
        for code in ('AMR_STATE_UNAVAILABLE','CHARGE_UNCONFIRMED','CHARGER_COMM_FAULT','BATTERY_CRITICAL','BATTERY_DANGER'):
            key=code+':'+name
            entry=active_alerts.get(code,{})
            if entry.get('severity')=='CRITICAL':
                alerts.alert(key,entry.get('message',code),soc=entry.get('soc'),soc_fresh=entry.get('soc_fresh'))
            elif state_fresh and not entry:
                alerts.clear(key)
        # Separate logfile heartbeat: check mtime only (not parsing large logs).
        if status_path:
            folder=Path(status_path).parent
            try:
                from seer_client.charge_log_health import last_log_event
                last=last_log_event(status_path)
                newest=last.get('at') if last else None
                age=now-newest if newest else now-(row.get('started_at') or now)
                key='CHARGE_LOG_GAP:'+name
                if age>=60.:
                    alerts.alert(key,'충전 로그 60초 이상 갱신 없음',age_s=round(age,1))
                else:
                    alerts.clear(key)
            except (OSError,ValueError,TypeError):
                alerts.alert('CHARGE_LOG_READ:'+name,'충전 로그 상태 확인 실패')


def run(argv,base):
    lock=lock_root(base)
    alerts=Alerts(base)
    stop=False
    child=None
    def on_stop(signum,frame):
        nonlocal stop
        stop=True
    previous_handlers={}
    for name in ('SIGINT','SIGTERM','SIGBREAK'):
        sig=getattr(signal,name,None)
        if sig is not None:
            previous_handlers[sig]=signal.getsignal(sig)
            signal.signal(sig,on_stop)
    try:
        old_launch=read(base/'webui-launch.json')
        old_pid=old_launch.get('pid')
        if ((base/'registry-fault').exists() or ((base/'webui-launch.json').exists() and not old_launch)
                or old_launch.get('phase')=='starting' or (old_launch.get('phase')=='running' and pid_alive(old_pid))):
            alerts.alert('ORPHAN_WEBUI','기존 WebUI 생존/시작 상태 불명 · 중복 실행 차단')
            return 2
        for row in registry(base):
            if not row or row.get('phase')=='starting' or (row.get('phase') in {'running','stopping'} and pid_alive(row.get('pid'))):
                alerts.alert('ORPHAN_ADAPTER','이전 Adapter 생존/소유권 불명 · 신규 실행 차단')
                return 2
        # A new intentional launch follows the regular user-selected settings.
        # Automatic resume below retains the prior run/stop intent instead.
        for p in base.glob('adapter-*.json'):
            p.unlink()
        for name in ('operator-stop.json','recover-request.json','heartbeat.json','registry-fault'):
            (base/name).unlink(missing_ok=True)
        resume=False; attempt=0; offline_since={}
        while not stop:
            env=os.environ.copy()
            health_token=secrets.token_urlsafe(32)
            env.update(SEER_WATCHDOG_ROOT=str(base),SEER_WATCHDOG_RESUME='1' if resume else '0',
                       SEER_WATCHDOG_HEALTH_TOKEN=health_token)
            (base/'heartbeat.json').unlink(missing_ok=True)
            (base/'recover-request.json').unlink(missing_ok=True)
            write(base/'webui-launch.json',dict(phase='starting',at=time.time()))
            try:
                child=subprocess.Popen([sys.executable,str(ROOT/'run_webui.py'),*argv],cwd=str(ROOT),env=env,
                    creationflags=subprocess.CREATE_NEW_PROCESS_GROUP if os.name=='nt' else 0)
            except OSError as exc:
                write(base/'webui-launch.json',dict(phase='exited',at=time.time()))
                alerts.alert('WEBUI_START_FAILED',str(exc));return 2
            write(base/'webui-launch.json',dict(phase='running',pid=child.pid,at=time.time()))
            alerts.log('WEBUI_STARTED','WebUI 감시 시작',pid=child.pid,resume=resume)
            launched=time.monotonic();bad_since=None;last_health=None; exit_at=None
            while child.poll() is None:
                if stop:
                    # Explicit stop, not a watchdog fault. Request a graceful
                    # stop; never use a blind force-kill of the control tree.
                    write(base/'operator-stop.json',dict(at=time.time(),pid=child.pid))
                    try:
                        child.send_signal(signal.CTRL_BREAK_EVENT if os.name=='nt' else signal.SIGTERM)
                    except (OSError,ValueError):
                        pass
                    try:
                        child.wait(timeout=20.)
                    except subprocess.TimeoutExpired:
                        alerts.alert('STOP_TIMEOUT','WebUI 종료 미확인 · 강제 종료하지 않음')
                        return 2
                    break
                now=time.time()
                monitor_adapters(base,alerts,offline_since,now)
                hb=read(base/'heartbeat.json')
                # Read wall clock AFTER heartbeat to avoid a normal concurrent
                # heartbeat write appearing to come from the future.
                hb_ok,http_state=webui_health(hb,child.pid,time.time(),health_token)
                current=health_state(hb_ok,http_state)
                if current!=last_health:
                    bad_since=None
                    for code in HEALTH_ALERTS:
                        if code!=current:
                            alerts.clear(code)
                    if current=='WEBUI_HEALTHY':
                        alerts.log(current,'WebUI heartbeat/전용 HTTP 정상',pid=child.pid)
                    last_health=current
                if current!='WEBUI_UNRESPONSIVE':
                    # Never leave a pending recovery request behind after a
                    # healthy response or a merely ambiguous/single failure.
                    try:
                        (base/'recover-request.json').unlink(missing_ok=True)
                    except OSError:
                        # A concurrent Windows reader may temporarily hold
                        # the file. The child also revalidates HTTP before
                        # accepting a request; retry removal on next poll.
                        pass
                if current=='WEBUI_HEALTHY':
                    bad_since=None;attempt=0
                elif time.monotonic()-launched>=BOOT_GRACE_S:
                    if bad_since is None:bad_since=time.monotonic()
                    if time.monotonic()-bad_since>=HTTP_FAILURE_S:
                        alerts.alert(current,HEALTH_ALERTS[current],heartbeat_ok=hb_ok,http_state=http_state)
                        # A single failure or an authentication/route rejection
                        # must never trigger a restart. Preserve all existing
                        # ownership and positive safety checks for dual failure.
                        if current=='WEBUI_UNRESPONSIVE':
                            rows=registry(base)
                            if rows and not (base/'registry-fault').exists() and all(
                                    r.get('requested') is False or safe_record(r,time.time()) for r in rows):
                                write(base/'recover-request.json',dict(pid=child.pid,at=time.time()))
                time.sleep(POLL_S)
            exit_at=time.time()
            rc=child.poll()
            write(base/'webui-launch.json',dict(phase='exited',pid=None,at=exit_at,returncode=rc))
            if stop or (base/'operator-stop.json').exists():
                alerts.log('OPERATOR_STOP','운영자 정지 · 자동 재실행 금지');return 0
            alerts.alert('WEBUI_EXITED','WebUI 비정상 종료/서버 종료',returncode=rc)
            rows=registry(base)
            allowed,why=restart_allowed(rows,now=exit_at)
            if (base/'registry-fault').exists():allowed,why=False,'소유권 기록 오류'
            if not allowed:
                # Keep observing surviving Adapter and logs, even without UI.
                while not stop:
                    alerts.alert('RECOVERY_BLOCKED',why)
                    monitor_adapters(base,alerts,offline_since,time.time())
                    time.sleep(POLL_S)
                return 2
            delay=RESTART_BACKOFF_S[min(attempt,len(RESTART_BACKOFF_S)-1)]
            attempt+=1
            alerts.log('WEBUI_RESTART_PENDING',why,retry_in_s=delay)
            until=time.monotonic()+delay
            while not stop and time.monotonic()<until:
                time.sleep(min(.2,max(0.,until-time.monotonic())))
            if stop:return 0
            # No new automatic recovery based on expired safety proof. During
            # the short backoff no process may have appeared or changed owner.
            allowed,why=restart_allowed(registry(base),now=time.time(),proof_max_age=10.)
            if not allowed or (base/'operator-stop.json').exists():
                while not stop:
                    alerts.alert('RECOVERY_BLOCKED',why)
                    monitor_adapters(base,alerts,offline_since,time.time())
                    time.sleep(POLL_S)
                return 2
            resume=True
    finally:
        for sig,handler in previous_handlers.items():
            signal.signal(sig,handler)
        lock.close()
    return 0


if __name__=='__main__':
    raise SystemExit(run(sys.argv[1:],ROOT/'runtime'/'watchdog'))
