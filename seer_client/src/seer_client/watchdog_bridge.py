"""Atomic, local supervision records. Inactive outside the watchdog launcher.

No motion, charger or DO commands are sent by this bridge. A running Adapter is
never deliberately recycled on stale telemetry. The WebUI is the sole owner of
Adapter start/stop and its existing interlocks.
"""
from pathlib import Path
import hashlib
import hmac
import http.client
import json
import logging
import os
import time
import uuid

_logger = logging.getLogger(__name__)


def root():
    value = os.environ.get('SEER_WATCHDOG_ROOT')
    return Path(value) if value else None


def read(path):
    try:
        value = json.loads(Path(path).read_text(encoding='utf-8'))
        return value if isinstance(value,dict) else {}
    except (OSError, ValueError, TypeError):
        return {}


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        tmp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding='utf-8')
        # Windows antivirus/reader may hold a file momentarily.
        for i in range(3):
            try:
                os.replace(tmp,path)
                break
            except PermissionError:
                if i == 2:
                    raise
                time.sleep(.02)
    finally:
        tmp.unlink(missing_ok=True)


def _path(controller):
    base = root()
    if base is None:
        return None
    identity = os.path.normcase(str(Path(controller._log_path).resolve()))
    key = hashlib.sha256(identity.encode('utf-8')).hexdigest()[:20]
    return base / ('adapter-'+key+'.json')


def _write(path, value, *, required=False):
    try:
        write(path,value)
        return True
    except (OSError,ValueError,TypeError):
        _logger.exception('Watchdog supervision record failed: %s',path)
        try:
            (root()/'registry-fault').touch()
        except OSError:
            pass
        if required:
            raise RuntimeError('Watchdog ownership registry unavailable; new process launch blocked')
        return False


def publish_process(controller, phase, *, required=False):
    path = _path(controller)
    if path is None:
        return True
    old = read(path)
    process = controller._process
    running = phase in {'running','stopping'} and process is not None
    value = dict(name=Path(controller._log_path).parent.name,
        phase=phase, pid=process.pid if running else None,
        requested=bool(controller._run_requested), at=time.time(),
        status_path=str(controller.controller_status_path or ''),
        vda_path=str(getattr(controller,'_watchdog_vda_path','') or ''),
        started_at=controller._started_wall_at,
        owner=os.getpid())
    if phase in {'stopping','stopped','exited'}:
        # Preserve last positive proof only for the *same* process, and retain
        # its original timestamp. Never refresh it at shutdown.
        for key in ('safe_at','safe','last_soc','last_soc_at','online','observation_at'):
            if key in old:
                value[key] = old[key]
    return _write(path,value,required=required)


def update_observation(controller, snapshot, state, *, safe):
    path = _path(controller)
    if path is None:
        return
    with controller._lock:
        old = read(path)
        process = controller._process
        if process is None or old.get('phase') != 'running' or old.get('pid') != process.pid:
            return
        now = time.time()
        start = controller._started_wall_at
        stamp = state.get('updated_at')
        state_fresh = (type(stamp) in (int,float) and start is not None
                       and start <= stamp <= now and now-stamp <= 15.)
        vda_stamp = getattr(snapshot,'state_ts',None)
        online = (state_fresh and type(vda_stamp) in (float,int) and start <= vda_stamp <= now
                  and now-vda_stamp <= 15. and getattr(snapshot,'connection_state',None)=='ONLINE')
        old.update(safe=bool(safe and state_fresh),safe_at=min(stamp,vda_stamp) if safe and state_fresh else None,
                   online=bool(online),observation_at=now,requested=bool(controller._run_requested))
        soc = state.get('auto_charge_soc_status') or {}
        if state_fresh and soc.get('fresh') is True and soc.get('value') is not None:
            age = soc.get('age_s')
            if type(age) in (int,float) and 0 <= age <= 15.:
                old.update(last_soc=soc['value'],last_soc_at=stamp-age)
        _write(path,old)


def startup_requested(controller, default):
    path = _path(controller)
    if path is None or os.environ.get('SEER_WATCHDOG_RESUME') != '1':
        return default
    old = read(path)
    # Only the previously saved run intent is resumed. A manually stopped
    # Adapter must stay stopped on an automatic WebUI recovery.
    return old.get('requested') is True


def mark_operator_stop():
    base = root()
    if base is not None:
        _write(base/'operator-stop.json',dict(at=time.time(),pid=os.getpid()))


HEALTH_PATH = '/__seer_watchdog_health'
HEALTH_HEADER = 'X-SEER-Watchdog-Token'
HEALTH_RESPONSE = 'X-SEER-Watchdog-Health'


def endpoint(web):
    address=getattr(getattr(web,'_server',None),'server_address',None)
    host=address[0] if isinstance(address,tuple) and address else '127.0.0.1'
    host={'0.0.0.0':'127.0.0.1','::':'::1','':'127.0.0.1'}.get(host,host)
    return host,getattr(web,'port',None)


def install_health_probe(web):
    """A dedicated, read-only HEAD route, authenticated by a per-launch token.

    No ordinary GET/POST, Basic authentication, CSRF or robot route is altered.
    No data/credentials are returned; no access log is generated for the probe.
    """
    token=os.environ.get('SEER_WATCHDOG_HEALTH_TOKEN','')
    server=getattr(web,'_server',None)
    if root() is None or not token or server is None:
        return False
    handler=server.RequestHandlerClass
    if getattr(handler,'_seer_watchdog_health_installed',False):
        return True
    original_head=getattr(handler,'do_HEAD',None)
    def do_HEAD(self):
        if self.path != HEALTH_PATH:
            if original_head is not None:
                return original_head(self)
            self.send_error(501, 'Unsupported method (HEAD)')
            return
        supplied=self.headers.get(HEALTH_HEADER,'')
        valid=hmac.compare_digest(supplied.encode('utf-8'),token.encode('utf-8'))
        self.send_response(204 if valid else 404)
        if valid:
            self.send_header(HEALTH_RESPONSE,'ready')
        self.send_header('Cache-Control','no-store')
        self.end_headers()
    handler.do_HEAD=do_HEAD
    handler._seer_watchdog_health_installed=True
    return True


def probe_http(port,host,token):
    """Separate a transport/server failure from a reachable, rejected probe."""
    if (type(port) is not int or not 1<=port<=65535 or not isinstance(host,str)
            or not host or not token):
        return 'NO_ENDPOINT'
    conn=None
    try:
        conn=http.client.HTTPConnection(host,port,timeout=1.)
        conn.request('HEAD',HEALTH_PATH,headers={HEALTH_HEADER:token})
        response=conn.getresponse()
        if response.status==204 and response.getheader(HEALTH_RESPONSE)=='ready':
            return 'OK'
        if 500<=response.status<600 and response.status!=501:
            return 'SERVER_ERROR'
        return 'REJECTED'
    except (OSError,http.client.HTTPException):
        return 'UNAVAILABLE'
    except (ValueError,TypeError):
        return 'NO_ENDPOINT'
    finally:
        if conn is not None:
            conn.close()


def heartbeat(web):
    base = root()
    if base is None:
        return
    host,port=endpoint(web)
    _write(base/'heartbeat.json',dict(at=time.time(),pid=os.getpid(),port=port,host=host))


def safe_now(controller, snapshot=None):
    from .adapter_recovery import safe_idle
    from .status import read_controller_status_cache
    path = controller.controller_status_path
    if path is None:
        return False
    state = read_controller_status_cache(path,max_age_sec=3.) or {}
    started = controller._started_wall_at
    return bool(started is not None and type(state.get('updated_at')) in (float,int)
                and state['updated_at'] >= started and safe_idle(snapshot,state)
                and getattr(snapshot,'state_ts',0.) >= started)


def recovery_requested(web):
    base = root()
    if base is None or not (base/'recover-request.json').exists() or (base/'operator-stop.json').exists():
        return False
    request = read(base/'recover-request.json')
    if request.get('pid') != os.getpid():
        return False
    at = request.get('at')
    if type(at) not in (int,float) or not 0 <= time.time()-at <= 15.:
        return False
    host,port=endpoint(web)
    if probe_http(port,host,os.environ.get('SEER_WATCHDOG_HEALTH_TOKEN','')) not in {'UNAVAILABLE','SERVER_ERROR'}:
        # HTTP recovered (or probe identity is uncertain): do not honor an old
        # recovery request. The independent supervisor will reassess.
        return False
    controllers = tuple(getattr(web,'_controllers',{}).items())
    if not controllers:
        return False
    # Revalidate current motion/ownership rather than using watchdog's cache.
    for key, controller in controllers:
        if getattr(controller,'_process',None) is not None and not safe_now(controller,web._monitor_snapshot(key)):
            return False
    return True


def preserve_requests(web):
    base = root()
    if base is None or (base/'operator-stop.json').exists():
        return
    for key,controller in tuple(getattr(web,'_controllers',{}).items()):
        with controller._lock:
            controller._watchdog_preserve_request = True
            if controller._process is not None:
                try:
                    safe = safe_now(controller,web._monitor_snapshot(key))
                except Exception:
                    safe = False
                controller._watchdog_leave_running = not safe
                if safe:
                    from .status import read_controller_status_cache
                    snapshot=web._monitor_snapshot(key)
                    state=read_controller_status_cache(controller.controller_status_path,max_age_sec=3.) or {}
                    update_observation(controller,snapshot,state,safe=safe_now(controller,snapshot))


def shutdown_controller(controller, web=None):
    base = root()
    if base is not None and getattr(controller,'_watchdog_preserve_request',False) and not (base/'operator-stop.json').exists():
        with controller._lock:
            if controller._process is not None:
                key=next((k for k,c in getattr(web,'_controllers',{}).items() if c is controller),None)
                try:
                    snapshot=web._monitor_snapshot(key) if key is not None else None
                    safe=safe_now(controller,snapshot)
                except Exception:
                    safe=False
                if not safe or getattr(controller,'_watchdog_leave_running',False):
                    return True, 'Watchdog: AMR 작업/안전 상태 미확인 · Adapter를 강제 종료하지 않음'
                from .status import read_controller_status_cache
                state=read_controller_status_cache(controller.controller_status_path,max_age_sec=3.) or {}
                update_observation(controller,snapshot,state,safe=True)
            return controller.stop()
    return controller.stop()
