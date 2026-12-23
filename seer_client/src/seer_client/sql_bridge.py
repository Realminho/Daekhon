"""MS-SQL bridge for database-driven SEER AMR dispatch.

The bridge deliberately keeps the database contract small:

* Daekhon owns ``amr_move``, ``amr_targetP`` and ``amr_docking``;
* Lab2M/AMR owns ``amr_moving``, ``amr_move_complete``, ``amr_currentP`` and ``amr_charge``;
* when a valid command arrives with ``amr_docking=0`` this process sends one SEER Path Nav command;
* after confirmed arrival, Lab2M holds ``amr_move_complete=1`` until Daekhon acknowledges by
  writing ``amr_move=0`` and clearing ``amr_targetP``; only then does Lab2M return complete to 0.
* an accepted Dock that fails cannot be reissued from the same held SQL request.

``pyodbc`` is imported lazily so the rest of the WebUI can still start on a
machine where the optional MS-SQL dependency/ODBC driver is not installed.
"""

from __future__ import annotations

import importlib
import json
import os
import re
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Mapping, Optional


_IDENTIFIER = re.compile(r"^[A-Za-z_][A-Za-z0-9_]{0,127}$")
_MSSQL_DEPENDENCY_LOCK = threading.Lock()


def _repository_root() -> Path:
    # .../seer_client/src/seer_client/sql_bridge.py -> repository root
    return Path(__file__).resolve().parents[3]


def _load_pyodbc(*, auto_install: bool = True):
    """Import pyodbc, installing it into the *running* WebUI Python if needed.

    This deliberately runs here as well as in the Windows launcher because the
    WebUI may be started by ``python seer_client\\run_webui.py`` or another
    existing launcher.  Installing into ``sys.executable`` guarantees that the
    interpreter which serves the SQL menu receives the module.
    """

    try:
        return importlib.import_module("pyodbc")
    except Exception as first_exc:  # noqa: BLE001
        if not auto_install or os.name != "nt":
            raise RuntimeError(
                f"pyodbc import 실패 (Python={sys.executable}): {first_exc}"
            ) from first_exc

    with _MSSQL_DEPENDENCY_LOCK:
        # Another request/thread may have completed the install while waiting.
        try:
            return importlib.import_module("pyodbc")
        except Exception:
            pass

        cmd = [
            sys.executable,
            "-m",
            "pip",
            "install",
            "--disable-pip-version-check",
            "--upgrade",
            "pyodbc>=5.1,<6",
        ]
        result = subprocess.run(
            cmd,
            cwd=str(_repository_root()),
            text=True,
            capture_output=True,
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "pip install failed").strip()
            if len(detail) > 1200:
                detail = detail[-1200:]
            raise RuntimeError(
                "pyodbc 자동 설치 실패 · WebUI Python="
                f"{sys.executable} · pip 오류: {detail}"
            ) from first_exc

        importlib.invalidate_caches()
        try:
            return importlib.import_module("pyodbc")
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                "pyodbc 설치 후 import 실패 · WebUI Python="
                f"{sys.executable} · 오류: {exc}"
            ) from exc


def _ensure_sql_server_driver(pyodbc_module) -> list[str]:
    """Return SQL Server ODBC drivers, installing Driver 18 on Windows if absent."""

    try:
        drivers = list(pyodbc_module.drivers())
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(f"Windows ODBC Driver 목록 조회 실패: {exc}") from exc

    if any(("sql server" in str(name).lower() or "freetds" in str(name).lower()) for name in drivers):
        return drivers
    if os.name != "nt":
        return drivers

    with _MSSQL_DEPENDENCY_LOCK:
        # Re-check after acquiring the installer lock.
        drivers = list(pyodbc_module.drivers())
        if any(("sql server" in str(name).lower() or "freetds" in str(name).lower()) for name in drivers):
            return drivers

        installer = _repository_root() / "INSTALL_MSSQL_ODBC_DRIVER.bat"
        if not installer.is_file():
            raise RuntimeError(
                f"SQL Server ODBC Driver가 없고 자동 설치 파일도 없습니다: {installer}"
            )
        result = subprocess.run(
            ["cmd.exe", "/d", "/c", str(installer)],
            cwd=str(_repository_root()),
            text=True,
            capture_output=True,
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "ODBC installer failed").strip()
            if len(detail) > 1200:
                detail = detail[-1200:]
            raise RuntimeError(
                "Microsoft ODBC Driver 18 자동 설치 실패. "
                "Windows 관리자 권한/UAC 승인과 인터넷 연결을 확인하세요. "
                f"오류: {detail}"
            )

        # pyodbc.drivers() reads the ODBC registry each call, so no process
        # restart is normally required after the MSI has registered the driver.
        drivers = list(pyodbc_module.drivers())
        if not any(("sql server" in str(name).lower() or "freetds" in str(name).lower()) for name in drivers):
            raise RuntimeError(
                "ODBC 설치는 완료되었지만 현재 WebUI에서 SQL Server ODBC Driver를 찾지 못했습니다. "
                "WebUI를 한 번 종료 후 START_WEBUI.bat로 다시 실행하세요."
            )
        return drivers


def _safe_identifier(value: str, *, label: str) -> str:
    text = str(value or "").strip()
    if not _IDENTIFIER.fullmatch(text):
        raise ValueError(f"{label} must contain only letters, numbers, and underscore")
    return text


def _quoted(schema: str, table: str) -> str:
    schema_name = _safe_identifier(schema, label="schema")
    table_name = _safe_identifier(table, label="table")
    return f"[{schema_name}].[{table_name}]"


def _odbc_value(value: object) -> str:
    """Escape one ODBC connection-string value with braces."""

    return "{" + str(value or "").replace("}", "}}") + "}"


def _as_bool(value: object) -> bool:
    """Normalize SQL Server BIT / bool-like values to a real Python bool."""

    if isinstance(value, bool):
        return value
    if value is None:
        return False
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in {"1", "true", "yes", "on"}


@dataclass
class SqlBridgeConfig:
    server: str = r"localhost\SQLEXPRESS"
    port: int = 1433
    database: str = "DB_AMR"
    username: str = ""
    windows_auth: bool = True
    driver: str = "ODBC Driver 18 for SQL Server"
    schema: str = "dbo"
    table: str = "TB_AMR"
    robot_key: str = ""
    robot_id: str = "Lab2m"
    peer_robot_id: str = ""
    poll_interval_sec: float = 0.25
    command_timeout_sec: float = 900.0
    encrypt: bool = True
    trust_server_certificate: bool = True
    lock_webui: bool = False
    auto_connect: bool = False
    startup_clear_commands: bool = False
    camera_dock_mode: str = "marker_charge_creep"

    @classmethod
    def from_mapping(cls, raw: Mapping[str, object]) -> "SqlBridgeConfig":
        def flag(name: str, default: bool) -> bool:
            value = raw.get(name, default)
            if isinstance(value, bool):
                return value
            return str(value or "").strip().lower() in {"1", "true", "yes", "on"}

        cfg = cls(
            server=str(raw.get("server", "") or "").strip(),
            port=int(raw.get("port", 1433) or 1433),
            database=str(raw.get("database", "DB_AMR") or "DB_AMR").strip(),
            username=str(raw.get("username", "") or "").strip(),
            windows_auth=flag("windows_auth", True),
            driver=str(raw.get("driver", cls.driver) or cls.driver).strip(),
            schema=str(raw.get("schema", "dbo") or "dbo").strip(),
            table=(
                "TB_AMR"
                if str(raw.get("table", "TB_AMR") or "TB_AMR").strip().upper() == "AMR_ROBOT_IO"
                else str(raw.get("table", "TB_AMR") or "TB_AMR").strip()
            ),
            robot_key=str(raw.get("robot_key", "") or "").strip(),
            # DB contract is intentionally fixed to one Lab2M handshake row.
            # Ignore legacy/persisted AMR01 or operator-entered IDs.
            robot_id="Lab2m",
            peer_robot_id=str(raw.get("peer_robot_id", "") or "").strip(),
            poll_interval_sec=float(raw.get("poll_interval_sec", 0.25) or 0.25),
            command_timeout_sec=float(raw.get("command_timeout_sec", 900.0) or 900.0),
            encrypt=flag("encrypt", True),
            trust_server_certificate=flag("trust_server_certificate", True),
            lock_webui=False,
            auto_connect=False,
            startup_clear_commands=flag("startup_clear_commands", False),
            camera_dock_mode=str(raw.get("camera_dock_mode", "marker_charge_creep") or "marker_charge_creep"),
        )
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.camera_dock_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"):
            raise ValueError("SQL camera docking must select mode 3 or 4")
        if not self.server:
            raise ValueError("SQL Server 주소가 필요합니다")
        if not 1 <= int(self.port) <= 65535:
            raise ValueError("SQL Server port must be 1..65535")
        if not self.database:
            raise ValueError("database 이름이 필요합니다")
        if not self.windows_auth and not self.username:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 계정이 필요합니다")
        if not self.driver:
            raise ValueError("ODBC driver 이름이 필요합니다")
        _safe_identifier(self.schema, label="schema")
        _safe_identifier(self.table, label="table")
        if not self.robot_id or len(self.robot_id) > 64:
            raise ValueError("ROBOT_ID는 1~64자여야 합니다")
        if self.peer_robot_id and len(self.peer_robot_id) > 64:
            raise ValueError("상대 ROBOT_ID는 64자 이하여야 합니다")
        if not 0.2 <= float(self.poll_interval_sec) <= 60.0:
            raise ValueError("poll interval은 0.2~60초여야 합니다")
        if not 10.0 <= float(self.command_timeout_sec) <= 86400.0:
            raise ValueError("command timeout은 10~86400초여야 합니다")

    def persisted(self) -> dict[str, object]:
        return asdict(self)


class SqlBridge:
    """Background SQL polling bridge with a small thread-safe status API."""

    def __init__(
        self,
        *,
        config_path: Path,
        state_provider: Callable[[str], Mapping[str, object]],
        command_sender: Callable[[str, str], tuple[bool, str, str]],
        departure_sender: Optional[Callable[[str], tuple[bool, str]]] = None,
        cancel_sender: Optional[Callable[[str], tuple[bool, str]]] = None,
        release_sender: Optional[Callable[[str], tuple[bool, str]]] = None,
        dock_sender: Optional[Callable[[str], tuple[bool, str, str]]] = None,
        dock_cancel_sender: Optional[Callable[[str], tuple[bool, str, str]]] = None,
    ) -> None:
        self.config_path = Path(config_path)
        self._state_provider = state_provider
        self._command_sender = command_sender
        self._departure_sender = departure_sender
        self._cancel_sender = cancel_sender
        self._release_sender = release_sender
        self._dock_sender = dock_sender
        self._dock_cancel_sender = dock_cancel_sender
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._failed_dock_command: dict[str, object] = {}
        self._config = self._load_config()
        self._password = ""
        self._enabled = False
        self._connected = False
        self._last_error = ""
        self._last_message = "설정 후 Connect를 누르세요."
        self._last_cycle_at = 0.0
        self._active: Optional[dict[str, object]] = None
        self._last_row: dict[str, object] = {}
        self._peer_row: dict[str, object] = {}
        self._events = deque(maxlen=300)
        self._last_synced_feedback: dict[str, object] = {}
        # SQL bridge survives an Adapter restart. Keep the last accepted SOC here
        # so a one-frame startup fallback (for example 86 -> 100 -> 86) cannot
        # leak into TB_AMR when AutoCharge settings restart only the Adapter.
        self._stable_charge: Optional[float] = None
        self._charge_candidate: Optional[float] = None
        self._charge_candidate_count = 0
        self._charge_candidate_since = 0.0
        self._ignored_command_target = ""
        self._ignored_command_info = {}
        self._last_command_row = {}
        self._last_command_failure = {}
        self._completed_dock_waiting_ack = False
        self._startup_clear_pending = False
        self._await_neutral_command = True
        self._release_after_commit_reason = ""
        self._sql_move_hold_owned = False
        self._neutral_release_at = 0.
        self._log_dir = self.config_path.parent / "sql-bridge-logs"
        self._last_event_signature = ""
        self._last_event_at = 0.0
        self._record_event("INIT", f"SQL Bridge 준비 · config={self.config_path}")

    def _load_config(self) -> SqlBridgeConfig:
        try:
            raw = json.loads(self.config_path.read_text(encoding="utf-8"))
            if isinstance(raw, Mapping):
                failed_dock = raw.get("failed_dock_command")
                if isinstance(failed_dock, dict):
                    self._failed_dock_command = failed_dock
                return SqlBridgeConfig.from_mapping(raw)
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            pass
        return SqlBridgeConfig()

    def _save_config(self) -> None:
        self.config_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.config_path.with_suffix(self.config_path.suffix + ".tmp")
        data = self._config.persisted()
        if self._failed_dock_command:
            data["failed_dock_command"] = self._failed_dock_command
        tmp.write_text(
            json.dumps(data, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        tmp.replace(self.config_path)

    @staticmethod
    def _select_sql_server_driver(configured: str, drivers: list[str]) -> str:
        """Return an installed SQL Server ODBC driver.

        Prefer the configured driver, then newer Microsoft drivers, and finally
        the legacy Windows SQL Server driver.  This makes the WebUI resilient
        when a PC has Driver 17 instead of Driver 18 installed.
        """

        available = [str(item).strip() for item in drivers if str(item).strip()]
        by_lower = {item.lower(): item for item in available}
        requested = str(configured or "").strip()
        if requested and requested.lower() in by_lower:
            return by_lower[requested.lower()]

        preferred = (
            "ODBC Driver 18 for SQL Server",
            "ODBC Driver 17 for SQL Server",
            "ODBC Driver 13 for SQL Server",
            "SQL Server Native Client 11.0",
            "SQL Server",
        )
        for name in preferred:
            if name.lower() in by_lower:
                return by_lower[name.lower()]
        for item in available:
            lower = item.lower()
            if "sql server" in lower or "freetds" in lower:
                return item
        raise RuntimeError(
            "SQL Server용 ODBC Driver가 설치되어 있지 않습니다. "
            "Microsoft ODBC Driver 18 또는 17 for SQL Server를 설치한 뒤 다시 시도하세요. "
            f"현재 감지된 ODBC Driver: {', '.join(available) if available else '없음'}"
        )

    @staticmethod
    def dependency_status() -> tuple[bool, str]:
        try:
            pyodbc = _load_pyodbc(auto_install=True)
            drivers = _ensure_sql_server_driver(pyodbc)
            selected = SqlBridge._select_sql_server_driver("ODBC Driver 18 for SQL Server", drivers)
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)
        return True, (
            f"pyodbc {getattr(pyodbc, 'version', '')} OK · "
            f"WebUI Python: {sys.executable} · "
            f"사용 SQL Driver: {selected}"
        )

    @property
    def config(self) -> SqlBridgeConfig:
        with self._lock:
            # Return a detached copy without re-validating an incomplete form.
            return SqlBridgeConfig(**self._config.persisted())

    def start(self) -> None:
        self._clear_dock_snapshot()
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop.clear()
            # Starting WebUI is not an operator motion authorization.
            # Even legacy auto_connect=true settings must not arm SQL.
            self._enabled = False
            self._connected = False
            self._await_neutral_command = True
            self._startup_clear_pending = False
            self._last_message = "SQL 자동 연결 OFF · Connect 후 중립 명령 확인 필요"
            self._thread = threading.Thread(target=self._run, name="seer-sql-bridge", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._clear_dock_snapshot()
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)
        with self._lock:
            self._thread = None
            self._connected = False

    def is_control_lock_active(self) -> bool:
        # Legacy API retained for older WebUI code/tests. SQL no longer locks
        # navigation; manual robot commands are guarded by a confirmation that
        # disconnects SQL before the manual command is sent.
        return False

    def _record_event(self, event: str, message: str, *, level: str = "INFO") -> None:
        now = time.time()
        signature = f"{event}|{message}"
        with self._lock:
            if event == "MOVE_WAIT" and signature == self._last_event_signature and now - self._last_event_at < 5.0:
                return
            self._last_event_signature = signature
            self._last_event_at = now
        row = {
            "time": datetime.fromtimestamp(now).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            "event": str(event or "EVENT")[:64],
            "level": str(level or "INFO")[:16],
            "message": str(message or "")[:2000],
        }
        with self._lock:
            self._events.append(row)
            if self._ignored_command_target and event in {
                    'MOVE_REJECT_DOCKING','DOCK_SEND_ERROR',
                    'MOVE_DEPARTURE_TIMEOUT','MOVE_SEND_ERROR','MOVE_ERROR','MOVE_TIMEOUT','MOVE_HOLD_ERROR'}:
                info=dict(target=self._ignored_command_target,reason=event,message=message,
                    received_row=dict(self._last_command_row),at=now,
                    robot_state=dict(getattr(self,'_last_dock_robot_state',{}) or {}),
                    retry_at=0. if event=='MOVE_REJECT_DOCKING' else now+5.)
                self._ignored_command_info=info
                self._last_command_failure=dict(info)
        try:
            self._log_dir.mkdir(parents=True, exist_ok=True)
            log_path = self._log_dir / (datetime.fromtimestamp(now).strftime("sql-bridge-%Y-%m-%d") + ".log")
            with log_path.open("a", encoding="utf-8") as fh:
                fh.write(f"{row['time']} [{row['level']}] {row['event']} {row['message']}\n")
        except OSError:
            pass

    def recent_events(self, *, limit: int = 100) -> list[dict[str, str]]:
        count = max(1, min(300, int(limit)))
        with self._lock:
            return [dict(item) for item in list(self._events)[-count:]][::-1]

    def current_log_path(self) -> str:
        return str(self._log_dir / (datetime.now().strftime("sql-bridge-%Y-%m-%d") + ".log"))

    def _set_ignored_command(self,target):
        """Keep failure evidence; it never overrides the next live SQL row."""
        with self._lock:
            self._ignored_command_target=str(target or '')
            if not target:self._ignored_command_info={};return
            event=self._events[-1] if self._events else {}
            reason=event.get('event','COMMAND_FAILED')
            info=dict(target=str(target),reason=reason,message=event.get('message','명령 처리 실패'),
                received_row=dict(self._last_command_row),at=time.time(),retry_at=time.time()+5.)
            self._ignored_command_info=info
            self._last_command_failure=dict(info)

    def record_operator_event(self, event: str, message: str, *, level: str = "INFO") -> None:
        self._record_event(event, message, level=level)

    def _failed_dock_for(self, cfg: SqlBridgeConfig) -> dict[str, object]:
        with self._lock:
            if self._failed_dock_command.get("scope") == self._dock_command_scope(cfg):
                return dict(self._failed_dock_command)
        return {}

    def _dock_command_scope(self, cfg: SqlBridgeConfig) -> list[str]:
        return [value.casefold() for value in (
            self._server_target(cfg), cfg.database, cfg.schema, cfg.table, cfg.robot_id, cfg.robot_key
        )]

    def _save_failed_dock_state(self, failure: dict[str, object]) -> None:
        with self._lock:
            self._failed_dock_command = failure
            try:
                self._save_config()
            except OSError as exc:
                self._record_event("DOCK_FAILURE_SAVE_ERROR", f"실패 요청 상태 저장 실패 · {exc}", level="ERROR")

    def _record_failed_dock(self, cfg: SqlBridgeConfig, reason: str, message: str) -> None:
        self._save_failed_dock_state({
            "scope": self._dock_command_scope(cfg),
            "reason": reason,
            "message": message,
            "at": time.time(),
        })
        self._record_event(reason, f"{message} · 동일 Dock 재전송 차단 · 명령 초기화 또는 다른 목표 도착 후 새 Dock 대기",
                           level="ERROR")

    def _record_move_after_failed_dock(self, cfg: SqlBridgeConfig, target: str) -> None:
        failure = self._failed_dock_for(cfg)
        if failure and failure.get("completed_move_target") != target:
            failure["completed_move_target"] = target
            self._save_failed_dock_state(failure)
            self._record_event("MOVE_CONFIRMED_AFTER_DOCK_FAILURE",
                               f"이전 Dock 실패 후 {target} 도착/정지 확인 · targetP=Dock 변경 시 새 Dock 수락 가능")

    def _accept_dock_after_move(self, cfg: SqlBridgeConfig) -> None:
        failure = self._failed_dock_for(cfg)
        if failure.get("completed_move_target"):
            self._save_failed_dock_state({})
            self._record_event("DOCK_AFTER_MOVE_ACCEPTED",
                               f"{failure['completed_move_target']} 도착 후 새 SQL Dock 수락")

    @staticmethod
    def _write_incomplete_dock_feedback(cursor: Any, cfg: SqlBridgeConfig, row: dict[str, object],
                                        state: Mapping[str, object]) -> None:
        moving = bool(state.get("driving") or state.get("camera_dock_live_active"))
        cursor.execute(
            f"UPDATE {_quoted(cfg.schema, cfg.table)} SET amr_moving=?, amr_move_complete=0 WHERE amr_id=?",
            (moving, cfg.robot_id),
        )
        row.update(amr_moving=moving, amr_move_complete=False)

    def status(self) -> dict[str, object]:
        with self._lock:
            cfg = self._config.persisted()
            return {
                "enabled": self._enabled,
                "connected": self._connected,
                "last_error": self._last_error,
                "last_message": self._last_message,
                "last_cycle_at": self._last_cycle_at,
                "active": dict(self._active or {}),
                "ignored_command_target": str(self._ignored_command_target or ""),
                "command_failure": dict(self._ignored_command_info),
                "failed_dock_command": self._failed_dock_for(self._config),
                "last_command_failure": dict(self._last_command_failure),
                "last_received_row": dict(self._last_command_row),
                "auto_dock_sync": dict(getattr(self,'_auto_dock_watch',None) or getattr(self,'_auto_dock_complete',None) or {}),
                "row": dict(self._last_row),
                "peer_row": dict(self._peer_row),
                "config": cfg,
                "control_lock": False,
                "await_neutral_command": self._await_neutral_command,
                "events": [dict(item) for item in list(self._events)[-100:]][::-1],
                "log_path": self.current_log_path(),
            }

    def _clear_daekhon_command_fields(self, conn: Any, cfg: SqlBridgeConfig, *, reason: str) -> None:
        """Clear only Daekhon-owned command fields for restart/reconnect safety.

        Status/feedback fields (docking, moving, complete, currentP, charge) belong
        to Lab2M/AMR and are intentionally untouched here.
        """

        cursor = conn.cursor()
        self._ensure_robot_row(cursor, cfg, cfg.robot_id)
        table = _quoted(cfg.schema, cfg.table)
        cursor.execute(
            f"UPDATE {table} SET amr_move=0, amr_targetP=N'' WHERE amr_id=?",
            (cfg.robot_id,),
        )
        conn.commit()
        with self._lock:
            self._active = None
        self._record_event(
            "STARTUP_COMMAND_CLEAR",
            f"{reason} · amr_move=0 · amr_targetP clear · feedback fields preserved",
            level="WARN",
        )

    def configure(self, raw: Mapping[str, object], *, password: str) -> SqlBridgeConfig:
        cfg = SqlBridgeConfig.from_mapping(raw)
        supplied_password = str(password or "")
        if not cfg.windows_auth and not supplied_password:
            with self._lock:
                supplied_password = self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        # Validate connectivity before enabling the background loop.
        conn = self._open_connection(cfg, supplied_password, timeout=5)
        try:
            cursor = conn.cursor()
            cursor.execute("SELECT 1")
            cursor.fetchone()
            # Strict ownership: connection/configuration must not mutate
            # Daekhon-owned amr_move/amr_targetP/amr_docking.
        finally:
            conn.close()
        with self._lock:
            self._config = cfg
            self._password = supplied_password
            self._enabled = True
            self._connected = True
            self._last_error = ""
            self._last_message = "MS-SQL 연결 확인 완료 · 기존 명령 중립 확인 후 새 명령 허용"
            self._await_neutral_command = True
            self._active = None
            self._startup_clear_pending = False
            self._save_config()
        self._record_event("CONNECT", f"MS-SQL 자동동기화 시작 · {cfg.server} / {cfg.database} / {cfg.schema}.{cfg.table} / AMR={cfg.robot_id}")
        self._wake.set()
        return cfg

    @property
    def _dock_snapshot_path(self) -> Path:
        return self.config_path.parent / "seer-sql-dock-live.json"

    def _clear_dock_snapshot(self) -> None:
        try:
            self._dock_snapshot_path.unlink(missing_ok=True)
        except OSError:
            pass

    def _publish_dock_snapshot(self, cfg: SqlBridgeConfig, row: Mapping[str, object], state: Mapping[str, object]) -> None:
        """One read-only, atomic and expiring SQL observation for the Adapter."""
        path = self._dock_snapshot_path
        data = {
            "connected": True,
            "sampled_at": time.time(),
            "poll_interval_sec": float(cfg.poll_interval_sec),
            "robot_ip": str(state.get("robot_ip", "") or ""),
            "online": bool(state.get("online", False)),
            "amr_currentP": str(row.get("amr_currentP", "") or ""),
            "amr_docking": _as_bool(row.get("amr_docking", False)),
        }
        try:
            # Synchronize with disconnect(): an in-flight SQL cycle must not
            # recreate an ON snapshot after the operator disables the bridge.
            with self._lock:
                if not self._enabled or not self._connected:
                    return
                path.parent.mkdir(parents=True, exist_ok=True)
                temp_path = path.with_suffix(".json.tmp")
                temp_path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
                temp_path.replace(path)
        except OSError as exc:
            self._record_event("DOCK_SNAPSHOT_ERROR", f"SQL DO5 snapshot write failed: {exc}", level="WARN")

    def disconnect(self, *, reason: str = "MS-SQL 자동 제어 연결 해제") -> None:
        with self._lock:
            was_enabled = bool(self._enabled)
            self._enabled = False
            self._connected = False
            self._active = None
            self._await_neutral_command = True
            self._last_message = str(reason or "MS-SQL 자동 제어 연결 해제")
            self._last_error = ""
            self._clear_dock_snapshot()
        if was_enabled:
            self._record_event("DISCONNECT", self._last_message)
        self._wake.set()

    @staticmethod
    def _server_target(cfg: SqlBridgeConfig) -> str:
        # Named instances such as DESKTOP-03G32E5\\SQLEXPRESS must be passed
        # without an appended TCP port so SQL Server Browser / the ODBC driver
        # can resolve the instance's actual port.  Explicit server,port values
        # are also left untouched.
        server = str(cfg.server or "").strip()
        if "\\" in server or "," in server:
            return server
        return f"{server},{int(cfg.port)}"

    def _open_connection(self, cfg: SqlBridgeConfig, password: str, *, timeout: int = 5, autocommit: bool = False):
        pyodbc = _load_pyodbc(auto_install=True)
        installed_drivers = _ensure_sql_server_driver(pyodbc)
        driver = self._select_sql_server_driver(cfg.driver, installed_drivers)
        auth = (
            "Trusted_Connection=yes;"
            if cfg.windows_auth
            else f"UID={_odbc_value(cfg.username)};PWD={_odbc_value(password)};"
        )
        conn_str = (
            f"DRIVER={_odbc_value(driver)};"
            f"SERVER={_odbc_value(self._server_target(cfg))};"
            f"DATABASE={_odbc_value(cfg.database)};"
            f"{auth}"
            f"Encrypt={'yes' if cfg.encrypt else 'no'};"
            f"TrustServerCertificate={'yes' if cfg.trust_server_certificate else 'no'};"
            f"Connection Timeout={int(timeout)};"
        )
        return pyodbc.connect(conn_str, autocommit=bool(autocommit), timeout=int(timeout))

    def remember_config(self, raw: Mapping[str, object], *, password: str = "") -> SqlBridgeConfig:
        """Persist operator-entered SQL settings without starting auto control.

        Passwords are intentionally never written to disk.  For SQL authentication,
        a supplied password is kept only in memory so table browsing/tests can reuse it
        during the current WebUI session.
        """

        cfg = SqlBridgeConfig.from_mapping(raw)
        supplied_password = str(password or "")
        with self._lock:
            self._config = cfg
            if supplied_password:
                self._password = supplied_password
            self._save_config()
        return cfg

    def preview_table(
        self,
        raw: Optional[Mapping[str, object]] = None,
        *,
        password: str = "",
        schema: str = "",
        table: str = "",
        limit: int = 100,
    ) -> dict[str, object]:
        """Return a read-only preview of any visible base table."""

        cfg = SqlBridgeConfig.from_mapping(raw) if raw is not None else self._config
        supplied_password = str(password or "") or self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        schema_name = _safe_identifier(schema or cfg.schema, label="schema")
        table_name = _safe_identifier(table or cfg.table, label="table")
        count = max(1, min(500, int(limit)))
        quoted_table = _quoted(schema_name, table_name)
        conn = self._open_connection(cfg, supplied_password, timeout=5)
        try:
            cursor = conn.cursor()
            cursor.execute(
                "SELECT 1 FROM INFORMATION_SCHEMA.TABLES "
                "WHERE TABLE_TYPE='BASE TABLE' AND TABLE_SCHEMA=? AND TABLE_NAME=?",
                (schema_name, table_name),
            )
            if cursor.fetchone() is None:
                raise ValueError(f"테이블을 찾을 수 없습니다: {schema_name}.{table_name}")
            cursor.execute(f"SELECT TOP {count} * FROM {quoted_table}")
            columns = [str(item[0]) for item in (cursor.description or [])]
            rows = []
            for row in cursor.fetchall():
                values = []
                for value in row:
                    if value is None:
                        values.append("")
                    elif isinstance(value, (bytes, bytearray, memoryview)):
                        raw_bytes = bytes(value)
                        hex_text = raw_bytes[:64].hex().upper()
                        values.append("0x" + hex_text + ("…" if len(raw_bytes) > 64 else ""))
                    else:
                        text_value = str(value)
                        values.append(text_value[:1000] + ("…" if len(text_value) > 1000 else ""))
                rows.append(values)
            return {
                "schema": schema_name,
                "table": table_name,
                "columns": columns,
                "rows": rows,
                "limit": count,
            }
        finally:
            conn.close()

    def test_connection(self, raw: Mapping[str, object], *, password: str) -> str:
        cfg = SqlBridgeConfig.from_mapping(raw)
        supplied_password = str(password or "") or self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        conn = self._open_connection(cfg, supplied_password, timeout=5)
        try:
            cursor = conn.cursor()
            cursor.execute("SELECT @@SERVERNAME, DB_NAME()")
            row = cursor.fetchone()
            server = row[0] if row else cfg.server
            database = row[1] if row and len(row) > 1 else cfg.database
            return f"연결 성공: {server} / {database}"
        finally:
            conn.close()

    def list_tables(self, raw: Optional[Mapping[str, object]] = None, *, password: str = "") -> list[tuple[str, str]]:
        cfg = SqlBridgeConfig.from_mapping(raw) if raw is not None else self._config
        supplied_password = str(password or "") or self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        conn = self._open_connection(cfg, supplied_password, timeout=5)
        try:
            cursor = conn.cursor()
            cursor.execute(
                "SELECT TABLE_SCHEMA, TABLE_NAME FROM INFORMATION_SCHEMA.TABLES "
                "WHERE TABLE_TYPE='BASE TABLE' ORDER BY TABLE_SCHEMA, TABLE_NAME"
            )
            return [(str(row[0]), str(row[1])) for row in cursor.fetchall()]
        finally:
            conn.close()

    def create_test_database_and_table(self, raw: Mapping[str, object], *, password: str) -> str:
        """Create DB_AMR (or configured DB) and the Daekhon TB_AMR test table."""

        cfg = SqlBridgeConfig.from_mapping(raw)
        supplied_password = str(password or "") or self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        database_name = _safe_identifier(cfg.database, label="database")
        master_cfg = SqlBridgeConfig(**cfg.persisted())
        master_cfg.database = "master"
        conn = self._open_connection(master_cfg, supplied_password, timeout=8, autocommit=True)
        try:
            cursor = conn.cursor()
            cursor.execute("SELECT DB_ID(?)", (database_name,))
            row = cursor.fetchone()
            if row is None or row[0] is None:
                cursor.execute(f"CREATE DATABASE [{database_name}]")
                self._record_event("DB_CREATE", f"Database 생성: {database_name}")
        finally:
            conn.close()

        # The table creator connects to the newly-created database.
        message = self.create_default_table(raw, password=supplied_password)
        return f"Database {database_name} 준비 완료 · {message}"

    def create_default_table(self, raw: Mapping[str, object], *, password: str) -> str:
        cfg = SqlBridgeConfig.from_mapping(raw)
        supplied_password = str(password or "") or self._password
        if not cfg.windows_auth and not supplied_password:
            raise ValueError("SQL 로그인 인증을 사용할 때는 SQL 비밀번호를 입력하세요")
        table = _quoted(cfg.schema, cfg.table)
        object_name = f"{cfg.schema}.{cfg.table}".replace("'", "''")
        conn = self._open_connection(cfg, supplied_password, timeout=8)
        try:
            cursor = conn.cursor()
            cursor.execute(
                f"""
IF OBJECT_ID(N'{object_name}', N'U') IS NULL
BEGIN
    CREATE TABLE {table} (
        amr_id VARCHAR(50) NOT NULL PRIMARY KEY,
        amr_docking BIT NOT NULL CONSTRAINT DF_{cfg.table}_docking DEFAULT(0),
        amr_move BIT NOT NULL CONSTRAINT DF_{cfg.table}_move DEFAULT(0),
        amr_moving BIT NOT NULL CONSTRAINT DF_{cfg.table}_moving DEFAULT(0),
        amr_move_complete BIT NOT NULL CONSTRAINT DF_{cfg.table}_complete DEFAULT(0),
        amr_currentP NVARCHAR(128) NOT NULL CONSTRAINT DF_{cfg.table}_currentP DEFAULT(N''),
        amr_targetP NVARCHAR(128) NOT NULL CONSTRAINT DF_{cfg.table}_targetP DEFAULT(N''),
        amr_charge DECIMAL(5,2) NOT NULL CONSTRAINT DF_{cfg.table}_charge DEFAULT(0)
    );
END
"""
            )
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)
            conn.commit()
            self._record_event("TABLE_READY", f"{cfg.schema}.{cfg.table} 준비 · amr_id={cfg.robot_id}")
            return f"{cfg.schema}.{cfg.table} 준비 완료 · amr_id={cfg.robot_id}"
        except Exception:
            conn.rollback()
            raise
        finally:
            conn.close()

    def write_test_move(self, target: str) -> str:
        """Simulate Daekhon by writing targetP + move=1 to the configured TB_AMR row.

        This intentionally does not call the AMR command sender directly. The normal
        SQL polling loop must observe the row and deliver the Path Nav command, so
        operators can validate the real DB -> bridge -> AMR path end to end.
        """

        target_text = str(target or "").strip()
        if not target_text:
            raise ValueError("테스트 목적지(targetP)를 입력하세요")
        with self._lock:
            cfg = self._config
            password = self._password
        if not cfg.server:
            raise ValueError("먼저 SQL Server 설정을 저장하거나 Connect 하세요")
        if not cfg.windows_auth and not password:
            raise ValueError("SQL 로그인 비밀번호가 메모리에 없습니다. 다시 Connect 하세요")
        table = _quoted(cfg.schema, cfg.table)
        conn = self._open_connection(cfg, password, timeout=5)
        try:
            cursor = conn.cursor()
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)
            cursor.execute(
                f"UPDATE {table} SET amr_targetP=?, amr_move=1 WHERE amr_id=?",
                (target_text, cfg.robot_id),
            )
            conn.commit()
        except Exception:
            conn.rollback()
            raise
        finally:
            conn.close()
        self._record_event(
            "DAEKHON_TEST",
            f"DB 테스트 명령 입력 · amr_id={cfg.robot_id} · targetP={target_text} · amr_move=1",
        )
        return f"TB_AMR 테스트 명령 입력 완료 · {cfg.robot_id} -> {target_text} · amr_move=1"

    def reset_lab2m_row(self, *, remove_other_rows: bool = True) -> str:
        """Reset the fixed Lab2m handshake row to the neutral test state.

        When ``remove_other_rows`` is true this also removes legacy rows such as
        ``AMR01`` so the dedicated DB_AMR test table contains only Lab2m.
        """

        with self._lock:
            cfg = self._config
            password = self._password
        if not cfg.server:
            raise ValueError("먼저 SQL Server 설정을 저장하거나 Connect 하세요")
        table = _quoted(cfg.schema, cfg.table)
        conn = self._open_connection(cfg, password, timeout=5)
        try:
            cursor = conn.cursor()
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)
            if remove_other_rows:
                cursor.execute(f"DELETE FROM {table} WHERE amr_id<>?", (cfg.robot_id,))
            cursor.execute(
                f"UPDATE {table} SET amr_move=0, amr_targetP=N'' WHERE amr_id=?",
                (cfg.robot_id,),
            )
            conn.commit()
        except Exception:
            conn.rollback()
            raise
        finally:
            conn.close()
        with self._lock:
            self._active = None
            self._last_row = {}
        self._record_event(
            "DAEKHON_COMMAND_RESET",
            "Daekhon 명령 필드 초기화 · move=0 · targetP clear · Lab2M feedback preserved",
        )
        return "Daekhon 명령 필드만 초기화했습니다. (move=0, targetP=빈값)"

    def update_lab2m_row(self, values: Mapping[str, object]) -> str:
        """Write operator-supplied test values to the fixed Lab2m row."""

        with self._lock:
            cfg = self._config
            password = self._password
        if not cfg.server:
            raise ValueError("먼저 SQL Server 설정을 저장하거나 Connect 하세요")

        def bit(name: str) -> int:
            try:
                value = int(str(values.get(name, 0) or 0).strip())
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name}은 0 또는 1이어야 합니다") from exc
            if value not in {0, 1}:
                raise ValueError(f"{name}은 0 또는 1이어야 합니다")
            return value

        docking = bit("amr_docking")
        move = bit("amr_move")
        moving = bit("amr_moving")
        complete = bit("amr_move_complete")
        current_p = str(values.get("amr_currentP", "") or "").strip() or None
        target_p = str(values.get("amr_targetP", "") or "").strip() or None
        try:
            charge = float(values.get("amr_charge", 0) or 0)
        except (TypeError, ValueError) as exc:
            raise ValueError("amr_charge는 숫자여야 합니다") from exc
        if not 0.0 <= charge <= 100.0:
            raise ValueError("amr_charge는 0~100 범위여야 합니다")

        table = _quoted(cfg.schema, cfg.table)
        conn = self._open_connection(cfg, password, timeout=5)
        try:
            cursor = conn.cursor()
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)
            cursor.execute(
                f"UPDATE {table} SET amr_docking=?, amr_move=?, amr_moving=?, "
                "amr_move_complete=?, amr_currentP=?, amr_targetP=?, amr_charge=? WHERE amr_id=?",
                (docking, move, moving, complete, current_p, target_p, round(charge, 2), cfg.robot_id),
            )
            conn.commit()
        except Exception:
            conn.rollback()
            raise
        finally:
            conn.close()
        self._record_event(
            "LAB2M_TEST_EDIT",
            f"수동 테스트 값 적용 · docking={docking} move={move} moving={moving} complete={complete} "
            f"currentP={current_p or '-'} targetP={target_p or '-'} charge={charge:.2f}",
        )
        return "Lab2m 테스트 값을 DB에 적용했습니다."

    def fetch_rows(self, *, limit: int = 100) -> list[dict[str, object]]:
        with self._lock:
            cfg = self._config
            password = self._password
        if not cfg.server or (not cfg.windows_auth and not password):
            return []
        table = _quoted(cfg.schema, cfg.table)
        count = max(1, min(500, int(limit)))
        conn = self._open_connection(cfg, password, timeout=5)
        try:
            cursor = conn.cursor()
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)
            conn.commit()
            cursor.execute(
                f"SELECT TOP {count} amr_id, amr_docking, amr_move, amr_moving, "
                f"amr_move_complete, amr_currentP, amr_targetP, amr_charge "
                f"FROM {table} WHERE amr_id=? ORDER BY amr_id",
                (cfg.robot_id,),
            )
            columns = [str(item[0]) for item in cursor.description]
            rows: list[dict[str, object]] = []
            for raw_row in cursor.fetchall():
                item = dict(zip(columns, raw_row))
                for key in ("amr_docking", "amr_move", "amr_moving", "amr_move_complete"):
                    if key in item:
                        item[key] = _as_bool(item.get(key))
                rows.append(item)
            return rows
        finally:
            conn.close()

    @staticmethod
    def _ensure_required_columns(cursor: Any, cfg: SqlBridgeConfig) -> list[str]:
        """Add only missing TB_AMR handshake columns without deleting existing data."""

        table = _quoted(cfg.schema, cfg.table)
        cursor.execute(
            "SELECT COLUMN_NAME FROM INFORMATION_SCHEMA.COLUMNS "
            "WHERE TABLE_SCHEMA=? AND TABLE_NAME=?",
            (cfg.schema, cfg.table),
        )
        existing = {str(row[0]).casefold() for row in cursor.fetchall()}
        if not existing:
            raise RuntimeError(
                f"{cfg.schema}.{cfg.table} 테이블을 찾을 수 없습니다. "
                "SQL 화면의 '기본 테이블 생성'을 먼저 실행하세요."
            )
        if "amr_id" not in existing:
            raise RuntimeError(
                f"{cfg.schema}.{cfg.table}에 필수 컬럼 amr_id가 없습니다. 기존 테이블 구조를 확인하세요."
            )
        specs = (
            ("amr_docking", "BIT NOT NULL DEFAULT(0) WITH VALUES"),
            ("amr_move", "BIT NOT NULL DEFAULT(0) WITH VALUES"),
            ("amr_moving", "BIT NOT NULL DEFAULT(0) WITH VALUES"),
            ("amr_move_complete", "BIT NOT NULL DEFAULT(0) WITH VALUES"),
            ("amr_currentP", "NVARCHAR(128) NOT NULL DEFAULT(N'') WITH VALUES"),
            ("amr_targetP", "NVARCHAR(128) NOT NULL DEFAULT(N'') WITH VALUES"),
            ("amr_charge", "DECIMAL(5,2) NOT NULL DEFAULT(0) WITH VALUES"),
        )
        added: list[str] = []
        object_name = f"{cfg.schema}.{cfg.table}".replace("'", "''")
        for name, ddl in specs:
            if name.casefold() in existing:
                continue
            cursor.execute(
                f"IF COL_LENGTH(N'{object_name}', N'{name}') IS NULL "
                f"BEGIN ALTER TABLE {table} ADD [{name}] {ddl}; END"
            )
            added.append(name)
        return added

    @staticmethod
    def _ensure_robot_row(cursor: Any, cfg: SqlBridgeConfig, robot_id: str) -> None:
        table = _quoted(cfg.schema, cfg.table)
        SqlBridge._ensure_required_columns(cursor, cfg)
        cursor.execute(f"SELECT 1 FROM {table} WHERE amr_id=?", (robot_id,))
        if cursor.fetchone() is None:
            cursor.execute(
                f"INSERT INTO {table} "
                "(amr_id, amr_docking, amr_move, amr_moving, amr_move_complete) "
                "VALUES (?, 0, 0, 0, 0)",
                (robot_id,),
            )

    def _set_connection_state(self, connected: bool, *, message: str = "", error: str = "") -> None:
        with self._lock:
            self._connected = bool(connected)
            if not connected:
                self._clear_dock_snapshot()
            if message:
                self._last_message = str(message)
            self._last_error = str(error or "")

    def _run(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                enabled = self._enabled
                cfg = self._config
                password = self._password
            if not enabled:
                self._wake.wait(0.5)
                self._wake.clear()
                continue
            if not cfg.windows_auth and not password:
                self._set_connection_state(False, error="SQL 로그인 비밀번호가 메모리에 없습니다. Disconnect 후 다시 Connect 하세요.")
                self._wake.wait(1.0)
                self._wake.clear()
                continue
            conn = None
            try:
                conn = self._open_connection(cfg, password, timeout=5)
                # Preserve in-flight work ownership across a short SQL transport loss.
                # If idle, a reconnect must observe a neutral command before dispatch.
                with self._lock:
                    if not self._active:
                        self._await_neutral_command = True
                    self._startup_clear_pending = False
                self._set_connection_state(True, message="MS-SQL 연결됨")
                while not self._stop.is_set():
                    with self._lock:
                        if not self._enabled:
                            break
                        current_cfg = self._config
                    if current_cfg != cfg:
                        break
                    self._cycle(conn, cfg)
                    self._wake.wait(max(0.2, float(cfg.poll_interval_sec)))
                    self._wake.clear()
            except Exception as exc:  # noqa: BLE001 - background status is operator-facing
                self._set_connection_state(False, error=f"{type(exc).__name__}: {exc}")
                self._wake.wait(2.0)
                self._wake.clear()
            finally:
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass

    def _filter_charge_for_sql(self, raw_charge: object, *, now: Optional[float] = None) -> Optional[float]:
        """Return a restart-safe SOC value for the SQL mirror.

        The SEER Adapter can briefly report a fallback 100% immediately after a
        process restart. AutoCharge settings currently restart only that Adapter,
        while this SQL bridge stays alive. Preserve the last SQL-stable SOC and
        require a large jump to remain stable before accepting it. Small normal
        changes are passed through immediately.
        """

        if raw_charge is None:
            return None
        try:
            candidate = round(float(raw_charge), 2)
        except (TypeError, ValueError):
            return None
        if not 0.0 <= candidate <= 100.0:
            return None
        stamp = time.monotonic() if now is None else float(now)
        with self._lock:
            previous = self._stable_charge
            if previous is None:
                self._stable_charge = candidate
                self._charge_candidate = None
                self._charge_candidate_count = 0
                self._charge_candidate_since = 0.0
                return candidate

            # Normal SOC motion is slow. Pass small changes immediately and also
            # clear any pending large-jump candidate when telemetry returns.
            if abs(candidate - previous) <= 3.0:
                self._stable_charge = candidate
                self._charge_candidate = None
                self._charge_candidate_count = 0
                self._charge_candidate_since = 0.0
                return candidate

            pending = self._charge_candidate
            if pending is not None and abs(candidate - pending) <= 0.5:
                self._charge_candidate_count += 1
            else:
                self._charge_candidate = candidate
                self._charge_candidate_count = 1
                self._charge_candidate_since = stamp

            # Accept a genuine large correction only after it has remained
            # stable for at least 2 seconds and has been seen repeatedly. This
            # blocks the short 86 -> 100 -> 86 startup fallback even when SQL is
            # polling quickly (five samples can otherwise arrive in < 2 s).
            stable_for = stamp - float(self._charge_candidate_since or stamp)
            if self._charge_candidate_count >= 3 and stable_for >= 2.0:
                self._stable_charge = candidate
                self._charge_candidate = None
                self._charge_candidate_count = 0
                self._charge_candidate_since = 0.0
                return candidate
            return previous

    def _cycle(self, conn: Any, cfg: SqlBridgeConfig) -> None:
        table = _quoted(cfg.schema, cfg.table)
        state = dict(self._state_provider(cfg.robot_key) or {})
        cursor = conn.cursor()
        try:
            self._ensure_robot_row(cursor, cfg, cfg.robot_id)

            battery = state.get("battery")
            charge = self._filter_charge_for_sql(battery)
            position = str(state.get("current_position", "") or "").strip() or None
            with self._lock:
                sql_dock_active = bool(self._active and self._active.get("phase") in {"docking", "canceling_dock"})
            # SQL Dock represents the *whole* Camera mode-3 + dock_charge job,
            # not each 0.5 mm drive pulse. Keep moving high across pauses.
            # Read the DB completion latch BEFORE writing feedback: after a
            # successful Dock the controller may still report driving=True for
            # a few ticks, but completed SQL work must stay moving=0 until ACK.
            cursor.execute(
                f"SELECT amr_move_complete FROM {table} WHERE amr_id=?",
                (cfg.robot_id,),
            )
            complete_sample = cursor.fetchone()
            completed_sql_job = bool(complete_sample and _as_bool(complete_sample[0]))
            moving = (bool(state.get("driving", False)) or sql_dock_active) and not completed_sql_job
            # amr_docking is a Daekhon-owned movement interlock. Lab2M must not
            # overwrite it from DO5/charging feedback; Daekhon may change it only
            # while amr_currentP is CP4. Lab2M owns only live feedback fields.
            cursor.execute(
                f"UPDATE {table} SET amr_moving=?, "
                "amr_currentP=COALESCE(?, amr_currentP), "
                "amr_charge=COALESCE(?, amr_charge) WHERE amr_id=?",
                (moving, position, charge, cfg.robot_id),
            )
            cursor.execute(
                f"SELECT amr_docking, amr_move, amr_moving, amr_move_complete, "
                f"amr_currentP, amr_targetP, amr_charge FROM {table} WHERE amr_id=?",
                (cfg.robot_id,),
            )
            command = cursor.fetchone()
            if command is None:
                raise RuntimeError(f"amr_id {cfg.robot_id!r} row could not be created")
            row_dict = {
                "amr_id": cfg.robot_id,
                "amr_docking": _as_bool(command[0]),
                "amr_move": _as_bool(command[1]),
                "amr_moving": _as_bool(command[2]),
                "amr_move_complete": _as_bool(command[3]),
                "amr_currentP": command[4],
                "amr_targetP": command[5],
                "amr_charge": command[6],
            }

            feedback = {
                "amr_moving": row_dict["amr_moving"],
                "amr_currentP": row_dict["amr_currentP"],
                "amr_charge": row_dict["amr_charge"],
            }
            with self._lock:
                old_feedback = dict(self._last_synced_feedback)
                self._last_synced_feedback = dict(feedback)
            if old_feedback and feedback != old_feedback:
                changed = [
                    f"{key}:{old_feedback.get(key)!r}->{feedback.get(key)!r}"
                    for key in feedback if old_feedback.get(key) != feedback.get(key)
                ]
                self._record_event("FEEDBACK", " · ".join(changed))

            if self._startup_command_allowed(row_dict):
                self._handle_command(cursor, cfg, state, row_dict)
            conn.commit()
            self._flush_release_after_commit(cfg)
            cursor.execute(
                f"SELECT amr_docking, amr_move, amr_moving, amr_move_complete, "
                f"amr_currentP, amr_targetP, amr_charge FROM {table} WHERE amr_id=?",
                (cfg.robot_id,),
            )
            latest = cursor.fetchone()
            if latest is not None:
                row_dict = {
                    "amr_id": cfg.robot_id,
                    "amr_docking": _as_bool(latest[0]),
                    "amr_move": _as_bool(latest[1]),
                    "amr_moving": _as_bool(latest[2]),
                    "amr_move_complete": _as_bool(latest[3]),
                    "amr_currentP": latest[4],
                    "amr_targetP": latest[5],
                    "amr_charge": latest[6],
                }
            with self._lock:
                self._last_cycle_at = time.time()
                self._last_row = dict(row_dict)
                self._peer_row = {}
                self._connected = True
                self._last_error = ""
            self._publish_dock_snapshot(cfg, row_dict, state)
        except Exception:
            conn.rollback()
            raise

    def _startup_command_allowed(self, row):
        """A command already present at Connect is never a fresh motion request.

        Daekhon owns move/target/docking: do not erase them. Require a neutral
        command observation; only a subsequent request can reach dispatch.
        amr_docking is a position interlock, not a new move command by itself.
        """
        with self._lock:
            if not self._enabled:
                return False
            if not self._await_neutral_command:
                return True
            neutral = (not _as_bool(row.get('amr_move'))
                and not str(row.get('amr_targetP') or '').strip()
                and not _as_bool(row.get('amr_moving')))
            message = ('SQL 중립 명령 확인 · 이후 새 이동/도킹 명령만 허용' if neutral else
                       'SQL 잔존 명령 실행 차단 · Daekhon move=0 / targetP=빈값 대기')
            changed = message != self._last_message
            self._last_message = message
            if neutral:
                self._await_neutral_command = False
            self._last_command_row = dict(row)
        if changed:
            self._record_event('SQL_COMMAND_ARMED' if neutral else 'SQL_STARTUP_COMMAND_BLOCKED', message)
        # Even the neutral sample itself is not dispatched.
        return False

    def _schedule_autocharge_release(self, reason: str) -> None:
        with self._lock:
            self._release_after_commit_reason = str(reason or "external move handshake finished")

    def _prepare_external_move(self,cfg):
        result=self._departure_sender(cfg.robot_key)
        if result[0]:self._sql_move_hold_owned=True
        return result

    def _flush_release_after_commit(self, cfg: SqlBridgeConfig) -> None:
        with self._lock:
            reason = str(self._release_after_commit_reason or "")
            self._release_after_commit_reason = ""
        if not reason or self._release_sender is None:
            return
        ok, message = self._release_sender(cfg.robot_key)
        if ok:
            self._sql_move_hold_owned=False
            self._record_event("AUTO_CHARGE_RELEASE", f"SQL 이동 종료/ACK 확인 후 Auto Charge 재개 허용 · {reason}")
        else:
            self._record_event(
                "AUTO_CHARGE_RELEASE_ERROR",
                f"Auto Charge 재개 허용 실패 · {reason} · {message}",
                level="ERROR",
            )

    @staticmethod
    def _idle_enough(state: Mapping[str, object]) -> bool:
        if bool(state.get("driving", False)):
            return False
        working = str(state.get("status", "") or "").strip().upper()
        if working in {"DRIVING", "ACTING", "PAUSED", "BLOCKED"}:
            return False
        try:
            task_status = int(state.get("task_status")) if state.get("task_status") is not None else None
        except (TypeError, ValueError):
            task_status = None
        return task_status not in {1, 2, 3}

    @staticmethod
    def _at_target(state: Mapping[str, object], target: str) -> bool:
        current = str(state.get("current_position", "") or "").strip()
        return bool(current and current.casefold() == str(target or "").strip().casefold())

    def _write_handshake(
        self,
        cursor: Any,
        cfg: SqlBridgeConfig,
        *,
        move: Optional[int] = None,
        complete: Optional[int] = None,
        target: Optional[str] = None,
    ) -> None:
        table = _quoted(cfg.schema, cfg.table)
        assignments: list[str] = []
        values: list[object] = []
        if move is not None:
            assignments.append("amr_move=?")
            values.append(_as_bool(move))
        if complete is not None:
            assignments.append("amr_move_complete=?")
            values.append(_as_bool(complete))
        if target is not None:
            assignments.append("amr_targetP=?")
            values.append(str(target))
        if not assignments:
            return
        values.append(cfg.robot_id)
        cursor.execute(
            f"UPDATE {table} SET " + ", ".join(assignments) + " WHERE amr_id=?",
            tuple(values),
        )

    def _start_path_order(
        self,
        cursor: Any,
        cfg: SqlBridgeConfig,
        row: dict[str, object],
        *,
        target: str,
        now: float,
        force_docking_low: bool,
        departure_started_at: float = 0.0,
    ) -> bool:
        """Send one Path Nav order and register it as the active SQL command."""

        ok, message, order_id = self._command_sender(cfg.robot_key, target)
        if not ok:
            self._record_event("MOVE_SEND_ERROR", f"target={target} · {message}", level="ERROR")
            return False
        active = {
            "target": target,
            "order_id": str(order_id or ""),
            "started_at": now,
            "seen_order": False,
            "message": str(message or ""),
            "phase": "moving",
            "force_docking_low": bool(force_docking_low),
            "departure_started_at": float(departure_started_at or 0.0),
        }
        with self._lock:
            self._active = active
        self._record_event("MOVE_SENT", f"AMR Path Nav 전송 · target={target} · order={order_id or '-'}")
        return True

    def _handle_command(
        self,
        cursor: Any,
        cfg: SqlBridgeConfig,
        state: Mapping[str, object],
        row: dict[str, object],
    ) -> None:
        now = time.time()
        move = _as_bool(row.get("amr_move", False))
        complete = _as_bool(row.get("amr_move_complete", False))
        target = str(row.get("amr_targetP", "") or "").strip()
        with self._lock:self._last_command_row=json.loads(json.dumps(row,ensure_ascii=False,default=str))
        self._last_dock_robot_state={k:state.get(k) for k in ('auto_charge_runtime_enabled','dock_coordination','charger_preflight','external_move_hold','external_move_hold_reason','driving','emergency','motor_recovery_wait')}
        failed_dock = self._failed_dock_for(cfg)
        if failed_dock and not move and not target:
            self._save_failed_dock_state({})
            self._record_event("DOCK_FAILURE_ACK", "move=False + targetP=빈값 확인 · 새 Dock 요청 대기")
            failed_dock = {}
        dock_requested = move and target.casefold() == "dock"
        dock_after_move = bool(dock_requested and failed_dock.get("completed_move_target"))
        held_failed_dock = bool(failed_dock and dock_requested and not dock_after_move)
        from .sql_auto_dock import sync as sync_auto_dock
        if sync_auto_dock(self, cursor, cfg, state, row, held_failed_dock=held_failed_dock):
            return
        complete = _as_bool(row.get('amr_move_complete',False))

        # Ownership/ACK handshake:
        #   Daekhon -> move / targetP / docking
        #   AMR     -> moving / complete / currentP / charge
        # Arrival completion is normally held until Daekhon clears move and
        # targetP. After a failed Dock, a new Dock may replace a confirmed move.
        if complete:
            if (dock_after_move and not self._active and not self._completed_dock_waiting_ack
                    and not _as_bool(row.get("amr_docking")) and self._idle_enough(state)
                    and state.get("online", False)
                    and str(state.get("emergency") or "").strip().upper() in {"", "NONE", "FALSE", "0"}
                    and not state.get("camera_dock_live_active") and not state.get("motor_recovery_wait")):
                # Commit the previous move's feedback before handing the same
                # SQL row to the fresh Dock request on the next poll.
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                self._record_event("DOCK_AFTER_MOVE_HANDOFF",
                                   f"{failed_dock['completed_move_target']} 완료 다음 새 Dock 수신 · 이전 complete=False 반영")
                return
            known_sql_hold = self._sql_move_hold_owned or (state.get('external_move_hold') is True
                and state.get('external_move_hold_reason') == 'Daekhon SQL move')
            if (known_sql_hold and not self._active and not self._completed_dock_waiting_ack
                    and target.casefold() != 'dock' and self._idle_enough(state)
                    and state.get('online', False) and str(state.get('emergency') or '').upper() in {'', 'NONE', 'FALSE', '0'}
                    and not state.get('camera_dock_live_active') and not state.get('motor_recovery_wait')
                    and now >= self._neutral_release_at):
                self._neutral_release_at = now + 2.
                self._schedule_autocharge_release('SQL 이동 완료 · ACK와 분리하여 Low SOC 자동충전 허용')
                self._record_event('MOVE_COMPLETE_AUTO_CHARGE_RELEASE',
                    'complete=True 유지 · COMMIT 후 실제 정지 확인하여 자동충전 잠금 해제')
            if (not move) and (not target):
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                with self._lock:
                    self._set_ignored_command('')
                    self._active = None
                # Dock does not acquire the external-departure/AutoCharge hold.
                # Releasing that hold after charge success could disturb DO2/DO5.
                with self._lock:
                    dock_ack = self._completed_dock_waiting_ack
                    self._completed_dock_waiting_ack = False
                if not dock_ack:
                    self._schedule_autocharge_release("Daekhon complete ACK received")
                self._record_event(
                    "MOVE_COMPLETE_ACK",
                    "Daekhon ACK 확인 · amr_move=False · amr_targetP=빈값 · amr_move_complete True→False",
                )
            else:
                self._record_event(
                    "MOVE_COMPLETE_HOLD",
                    f"완료 ACK 대기 · complete=True 유지 · move={move} · target={target or '-'}",
                )
            return

        if not move:
            with self._lock:
                self._set_ignored_command('')

        with self._lock:
            active = dict(self._active or {})
        if held_failed_dock and not active:
            return

        # An external all-False reset may lower complete before this bridge
        # reads its normal True->ACK edge. Release the previous SQL move hold
        # after COMMIT; the Adapter independently verifies task/safety/standstill.
        known_sql_hold=(self._sql_move_hold_owned or (state.get('external_move_hold') is True
            and state.get('external_move_hold_reason')=='Daekhon SQL move'))
        if (not active and not move and not target and not complete
                and not _as_bool(row.get('amr_docking')) and known_sql_hold
                and not self._completed_dock_waiting_ack and self._idle_enough(state)
                and state.get('online',False) and str(state.get('emergency') or '').upper() in {'','NONE','FALSE','0'}
                and not state.get('camera_dock_live_active') and not state.get('motor_recovery_wait')
                and now>=self._neutral_release_at):
            self._neutral_release_at=now+2.
            self._schedule_autocharge_release('SQL 모두 False 초기화 · 이전 SQL 이동 잠금 해제')
            self._record_event('SQL_NEUTRAL_MOVE_RELEASE','모두 False 초기화 확인 · COMMIT 후 이전 이동 잠금 해제/실정지 확인 요청')

        # Keep the DB request pending while the immediate motor recovery runs.
        # Do not send a VDA order that will be rejected by its transient fault,
        # and do not lower Daekhon's move/target fields. A cancelled DB request
        # still follows the normal cancellation path immediately.
        waiting_for_motor = bool(move and target
            and (not active or active.get('phase') == 'departing')
            and state.get('motor_recovery_wait',False))
        if waiting_for_motor:
            if not getattr(self,'_motor_wait_started_at',0.):self._motor_wait_started_at=now
            self._write_handshake(cursor,cfg,complete=0)
            row['amr_move_complete']=False
            self._record_event('MOVE_MOTOR_RECOVERY_WAIT',
                f"모터 해제 실확인 대기 · target={target} · {state.get('motor_recovery_message','')}")
            return
        motor_wait_started=getattr(self,'_motor_wait_started_at',0.)
        if motor_wait_started:
            if active.get('phase')=='departing':
                active['departure_started_at']=float(active.get('departure_started_at',now))+max(0.,now-motor_wait_started)
                with self._lock:self._active=dict(active)
            self._motor_wait_started_at=0.

        if active:
            active_target = str(active.get("target", "") or "")
            phase = str(active.get("phase", "moving") or "moving")

            # SQL targetP=Dock runs the *same* seerCameraDock LIVE action as
            # Camera menu option 3 (dock_mode=marker_charge_creep). This bridge
            # observes only the action result; it does not implement docking.
            if phase in {"docking", "canceling_dock"}:
                action_id = str(active.get("dock_action_id", "") or "")
                observed_actions = state.get("instant_action_states") or ()
                dock_action = next((item for item in reversed(observed_actions)
                                    if isinstance(item, Mapping)
                                    and str(item.get("actionId", "") or "") == action_id), None)
                action_status = (str(dock_action.get("actionStatus", "") or "").upper()
                                 if dock_action is not None else "")
                action_status = action_status.rsplit(".", 1)[-1]
                # VDA5050 v3 publishes the action outcome as ``actionResult``;
                # legacy 2.0 states use ``resultDescription`` instead.
                result_description = (str(dock_action.get("actionResult")
                                          or dock_action.get("resultDescription") or "")
                                      if dock_action else "")
                # This is the completion proof returned by the *same* Camera
                # mode-3 dock_charge action after a fresh charging=true check.
                # Avoid depending on a second, possibly delayed state snapshot.
                from .dock_coordination import charging_complete
                dock_verified = action_status == "FINISHED" and charging_complete(result_description)
                cancel_id = str(active.get("cancel_action_id", "") or "")
                cancel_action = next((item for item in reversed(observed_actions)
                                      if isinstance(item, Mapping)
                                      and str(item.get("actionId", "") or "") == cancel_id), None) if cancel_id else None
                cancel_status = (str(cancel_action.get("actionStatus", "") or "").upper().rsplit(".", 1)[-1]
                                 if cancel_action is not None else "")
                stopped = not bool(state.get("camera_dock_live_active", False))
                if phase == "docking" and not move:
                    # Cancellation does not acknowledge a successful docking.
                    # seerCancelActiveAction is the Camera menu stop path; the
                    # navigation cancelOrder cannot stop API2010 creep motion.
                    if self._dock_cancel_sender is None:
                        self._record_event("DOCK_CANCEL_ERROR", "카메라 도킹 취소 transport 없음", level="ERROR")
                        return
                    ok, message, cancel_id = self._dock_cancel_sender(cfg.robot_key)
                    if not ok or not cancel_id:
                        self._record_event("DOCK_CANCEL_ERROR", message, level="ERROR")
                        return
                    active["phase"] = "canceling_dock"
                    active["cancel_started_at"] = now
                    active["cancel_action_id"] = cancel_id
                    with self._lock:
                        self._active = dict(active)
                    self._record_event("DOCK_CANCEL_REQUEST", f"Camera 3번 도킹 정지 요청 · {message}", level="WARN")
                    return
                if phase == "canceling_dock":
                    # Do not trust the *docking* FINISHED marker as a stop ACK:
                    # generic Camera Stop sets that marker before the actual
                    # controller safe-stop action has completed.
                    if stopped and cancel_status == "FINISHED":
                        with self._lock:
                            self._active = None
                        self._write_incomplete_dock_feedback(cursor, cfg, row, state)
                        self._record_event("DOCK_CANCELLED", "카메라 도킹 종료 확인 · complete=0", level="WARN")
                        return
                    if now - float(active.get("cancel_started_at", now)) >= 8.0 and self._dock_cancel_sender:
                        ok, message, retry_id = self._dock_cancel_sender(cfg.robot_key)
                        active["cancel_started_at"] = now
                        if ok and retry_id:
                            active["cancel_action_id"] = retry_id
                        with self._lock:
                            self._active = dict(active)
                        self._record_event("DOCK_CANCEL_RETRY" if ok else "DOCK_CANCEL_ERROR", message,
                                           level="WARN" if ok else "ERROR")
                    return
                if action_status == "FAILED" or (action_status == "FINISHED" and not dock_verified):
                    self._record_failed_dock(cfg, "DOCK_FAILED", f"카메라 도킹 미완료/취소 · {result_description}")
                    with self._lock:
                        self._active = None
                    self._write_incomplete_dock_feedback(cursor, cfg, row, state)
                    return
                if dock_verified:
                    replacement=bool(move and target and target.casefold()!=active_target.casefold())
                    if replacement:
                        # Complete the camera/charging transaction first. A
                        # newer location request must not inherit its complete=1.
                        cursor.execute(f"UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=0 WHERE amr_id=?",(cfg.robot_id,))
                        row.update(amr_moving=False,amr_move_complete=False)
                        with self._lock:self._active=None;self._completed_dock_waiting_ack=False
                        self._record_event('DOCK_COMPLETE_NEXT_MOVE',f'도킹/충전 완료 확인 · 새 목표 {target} 출발 준비는 다음 현재 행에서 처리')
                        return
                    # SQL Dock success is atomic: both feedback bits change
                    # in the same UPDATE; wait for Daekhon move=0/target='' ACK.
                    cursor.execute(
                        f"UPDATE {_quoted(cfg.schema, cfg.table)} SET amr_moving=0, amr_move_complete=1 WHERE amr_id=?",
                        (cfg.robot_id,),
                    )
                    row["amr_moving"] = False
                    row["amr_move_complete"] = True
                    with self._lock:
                        self._active = None
                        self._completed_dock_waiting_ack = True
                    self._record_event("DOCK_COMPLETE", "Camera 3번 도킹 완료 · 충전 확인 · complete=True / Daekhon ACK 대기")
                    return
                if now - float(active.get("started_at", now)) > float(cfg.command_timeout_sec):
                    # Fail closed: request the Camera Stop action, *never* report
                    # success from the mere fact that the timer has elapsed.
                    if self._dock_cancel_sender is not None:
                        ok, message, stop_id = self._dock_cancel_sender(cfg.robot_key)
                        if not ok or not stop_id:
                            self._record_event("DOCK_TIMEOUT_STOP_ERROR", message, level="ERROR")
                            return
                        active["phase"] = "canceling_dock"
                        active["cancel_started_at"] = now
                        active["cancel_action_id"] = stop_id
                        with self._lock:
                            self._active = dict(active)
                    else:
                        self._record_event("DOCK_TIMEOUT_STOP_ERROR", "카메라 도킹 정지 transport 없음", level="ERROR")
                        return
                    self._record_failed_dock(cfg, "DOCK_TIMEOUT", "SQL 도킹 감시 시간 초과 · 정지 요청")
                return

            # Daekhon cancel handshake: Daekhon clears move/targetP.  During
            # departure preparation no Path Nav has been sent yet, so simply
            # abandon the pending departure.  During motion convert the same DB
            # edge into a real cancelOrder so the AMR stops.
            if phase == "departing" and move == 0 and complete == 0:
                with self._lock:
                    self._active = None
                self._schedule_autocharge_release("Daekhon cancel during departure")
                self._record_event(
                    "MOVE_CANCELLED",
                    f"출발 준비 중 Daekhon 취소 · target={active_target} · Path Nav 미전송",
                    level="WARN",
                )
                return

            if phase == "moving" and move == 0 and complete == 0:
                if self._cancel_sender is None:
                    self._record_event(
                        "MOVE_CANCEL_ERROR",
                        f"Daekhon 취소 감지했지만 AMR cancel transport 없음 · target={active_target}",
                        level="ERROR",
                    )
                    return
                ok, message = self._cancel_sender(cfg.robot_key)
                if not ok:
                    self._record_event(
                        "MOVE_CANCEL_ERROR",
                        f"Daekhon 취소 전송 실패 · target={active_target} · {message}",
                        level="ERROR",
                    )
                    return
                active["phase"] = "canceling"
                active["cancel_started_at"] = now
                active["message"] = str(message or "")
                with self._lock:
                    self._active = dict(active)
                self._record_event(
                    "MOVE_CANCEL_REQUEST",
                    f"Daekhon 동작 취소 → cancelOrder 전송 · target={active_target}",
                    level="WARN",
                )
                return

            if phase == "canceling":
                if self._idle_enough(state):
                    self._write_handshake(cursor, cfg, complete=0)
                    row["amr_move_complete"] = False
                    with self._lock:
                        self._active = None
                    self._schedule_autocharge_release("Daekhon cancel completed")
                    self._record_event(
                        "MOVE_CANCELLED",
                        f"AMR 정지 확인 · target={active_target} · complete=0",
                        level="WARN",
                    )
                    return
                cancel_started_at = float(active.get("cancel_started_at", now) or now)
                if now - cancel_started_at >= 8.0 and self._cancel_sender is not None:
                    ok, message = self._cancel_sender(cfg.robot_key)
                    active["cancel_started_at"] = now
                    active["cancel_action_id"] = cancel_id
                    with self._lock:
                        self._active = dict(active)
                    self._record_event(
                        "MOVE_CANCEL_RETRY" if ok else "MOVE_CANCEL_RETRY_ERROR",
                        f"cancelOrder 재전송 · target={active_target} · {message}",
                        level="WARN" if ok else "ERROR",
                    )
                return

            # Physical charge/dock release is a two-phase sequence, but the SQL
            # amr_docking interlock remains Daekhon-owned. We never change it
            # automatically here. Path Nav starts only after physical DO5 OFF
            # feedback is confirmed.
            if phase == "departing":
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                dock_actual = state.get("docking_actual")
                departure_started_at = float(active.get("departure_started_at", now) or now)
                released = dock_actual is False
                # If this installation has no trustworthy DO feedback at all,
                # a successful OFF request plus a short settle is enough to
                # continue.  A fresh, known-TRUE DO5 is never bypassed.
                if dock_actual is None and now - departure_started_at >= 1.5:
                    released = True

                if not released:
                    # The local VDA transport acknowledges delivery, not handler
                    # completion.  If the first release action was queued/delayed,
                    # retry it while DO5 is still physically reported ON.
                    last_request_at = float(active.get("last_departure_request_at", departure_started_at) or departure_started_at)
                    attempts = int(active.get("departure_attempts", 1) or 1)
                    if self._departure_sender is not None and now - last_request_at >= 1.0:
                        ok, message = self._prepare_external_move(cfg)
                        attempts += 1
                        active["last_departure_request_at"] = now
                        active["departure_attempts"] = attempts
                        active["message"] = str(message or active.get("message", ""))
                        with self._lock:
                            self._active = dict(active)
                        if ok:
                            self._record_event(
                                "MOVE_DEPARTURE_RETRY",
                                f"Charge DO/DO5 OFF 재요청 #{attempts} · target={active_target}",
                            )
                        else:
                            self._record_event(
                                "MOVE_DEPARTURE_RETRY_ERROR",
                                f"충전/도킹 해제 재요청 실패 #{attempts} · target={active_target} · {message}",
                                level="ERROR",
                            )

                    # Departure release should never occupy the full navigation
                    # timeout (often 900 s).  Fail closed after a short bounded
                    # window and clear the command so Daekhon can retry.
                    departure_timeout = min(float(cfg.command_timeout_sec), 15.0)
                    if now - departure_started_at > departure_timeout:
                        self._write_handshake(cursor, cfg, complete=0)
                        row["amr_move_complete"] = False
                        with self._lock:
                            self._active = None
                            self._set_ignored_command(active_target)
                        self._schedule_autocharge_release("departure DO5 timeout")
                        self._record_event(
                            "MOVE_DEPARTURE_TIMEOUT",
                            f"DO5 OFF 확인 timeout {departure_timeout:g}s · target={active_target} · Daekhon ACK/새 명령 대기",
                            level="ERROR",
                        )
                    else:
                        self._record_event(
                            "MOVE_DEPARTURE_WAIT",
                            f"DO5 OFF 확인 대기 · target={active_target} · actual={dock_actual!r}",
                            level="INFO",
                        )
                    return
                self._record_event(
                    "MOVE_DEPARTURE_READY",
                    f"amr_docking=0 인터록 유지 / DO5 OFF 확인 · Path Nav 시작 · target={active_target}",
                )
                if not self._start_path_order(
                    cursor, cfg, row, target=active_target, now=now,
                    force_docking_low=True,
                    departure_started_at=departure_started_at,
                ):
                    self._write_handshake(cursor, cfg, complete=0)
                    row["amr_move_complete"] = False
                    with self._lock:
                        self._active = None
                        self._set_ignored_command(active_target)
                    self._schedule_autocharge_release("Path Nav send failed after departure release")
                return

            order_id = str(active.get("order_id", "") or "")
            if str(state.get("order_id", "") or "") == order_id and order_id:
                active["seen_order"] = True
            target_seen = (
                str(state.get("target_id", "") or "").strip().casefold()
                == active_target.strip().casefold()
            ) if active_target else False
            if target_seen:
                active["seen_order"] = True
            try:
                task_status_num = int(state.get("task_status")) if state.get("task_status") is not None else None
            except (TypeError, ValueError):
                task_status_num = None

            if task_status_num in {5, 6} and bool(active.get("seen_order")):
                label = "FAILED" if task_status_num == 5 else "CANCELED"
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                with self._lock:
                    self._active = None
                    self._set_ignored_command(active_target)
                self._schedule_autocharge_release(f"SEER task {label}")
                self._record_event("MOVE_ERROR", f"SEER task {label} · target={active_target}", level="ERROR")
                return

            at_active_target = self._at_target(state, active_target)
            if at_active_target:
                reached_since = float(active.get("target_reached_since", 0.0) or 0.0)
                if reached_since <= 0.0:
                    active["target_reached_since"] = now
                    active["target_reached_samples"] = 1
                    self._record_event(
                        "MOVE_TARGET_REACHED",
                        f"Current Point가 target 도달 · target={active_target} · 완료 안정화 확인 중",
                    )
                else:
                    active["target_reached_samples"] = int(active.get("target_reached_samples", 1) or 1) + 1
            else:
                active.pop("target_reached_since", None)
                active.pop("target_reached_samples", None)

            target_reached_samples = int(active.get("target_reached_samples", 0) or 0)
            target_stable = at_active_target and target_reached_samples >= 2
            # Completion remains visible for the host ACK, independently of
            # the motion hold. Resume Low SOC policy only after this stopped
            # arrival update commits and the Adapter verifies live standstill.
            if at_active_target and target_stable and self._idle_enough(state):
                dock_queued = bool(failed_dock and dock_requested)
                # If Dock is already in the row, publishing the navigation
                # completion as complete=1 would report a false Dock success.
                self._write_handshake(cursor, cfg, complete=int(not dock_queued))
                row["amr_move_complete"] = not dock_queued
                row["amr_currentP"] = str(state.get("current_position", "") or active_target)
                self._record_move_after_failed_dock(cfg, active_target)
                with self._lock:
                    self._active = None
                self._schedule_autocharge_release('SQL 이동 도착/정지 확인 · complete COMMIT 후 자동충전 허용')
                if dock_queued:
                    self._record_event("DOCK_AFTER_MOVE_HANDOFF",
                                       f"{active_target} 도착/정지 확인 · 먼저 들어온 새 Dock을 다음 SQL 주기에 처리")
                else:
                    self._record_event(
                        "MOVE_COMPLETE",
                        f"도착 확인 · target={active_target} · samples={max(1, target_reached_samples)} · moving=False · complete=True 유지 / Daekhon ACK 대기",
                    )
                return

            started_at = float(active.get("started_at", now) or now)
            if now - started_at > float(cfg.command_timeout_sec):
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                with self._lock:
                    self._active = None
                    self._set_ignored_command(active_target)
                self._schedule_autocharge_release("navigation timeout")
                self._record_event(
                    "MOVE_TIMEOUT",
                    f"이동 timeout · target={active_target} · {cfg.command_timeout_sec:g}s",
                    level="ERROR",
                )
                return

            active["current_position"] = str(state.get("current_position", "") or "")
            active["task_status"] = task_status_num
            active["driving"] = bool(state.get("driving", False))
            with self._lock:
                self._active = active
            return

        if not move:
            return

        if not target:
            self._write_handshake(cursor, cfg, complete=0)
            row["amr_move_complete"] = False
            self._record_event("MOVE_REJECT", "amr_move=True 이지만 amr_targetP가 비어 있음 · Daekhon 명령 필드는 수정하지 않음", level="ERROR")
            return

        # Hard movement interlock.  docking=True means *ignore new commands*.
        # AMR never edits Daekhon-owned move/target/docking fields.
        # Pre-dispatch/ordinary move errors have a short retry backoff. Accepted
        # Dock failures are handled above, including a verified move handoff.
        docking = _as_bool(row.get("amr_docking", False))
        with self._lock:
            ignored_target = str(self._ignored_command_target or "")
        if ignored_target:
            info=dict(self._ignored_command_info)
            if (not docking and ignored_target.casefold()==target.casefold()
                    and info.get('reason')!='MOVE_REJECT_DOCKING' and now<float(info.get('retry_at',0.))):
                self._record_event('COMMAND_RETRY_WAIT',
                    f"현재 SQL행 재검사 대기 · target={target} · docking={docking} · 이전 {info.get('reason','실패')}: {info.get('message','')}",level='WARN')
                return
            if not docking:self._set_ignored_command('')
        if docking:
            with self._lock:
                self._set_ignored_command(target)
            self._record_event(
                "MOVE_REJECT_DOCKING",
                f"이동 명령 무시 · amr_docking=True · target={target} · SQL 명령값은 Daekhon 소유라 변경하지 않음",
                level="WARN",
            )
            return

        if not bool(state.get("online", False)):
            self._record_event("MOVE_WAIT", f"AMR OFFLINE · target={target}", level="WARN")
            return

        emergency = str(state.get("emergency", "") or "").strip().upper()
        if emergency and emergency not in {"NONE", "FALSE", "0"}:
            self._record_event("MOVE_WAIT", f"Emergency={emergency} · target={target}", level="WARN")
            return

        if target.casefold() == "dock":
            # Reserved SQL command, not a map point. Call the Camera menu's
            # unchanged third mode (never send a Path Nav order to 'Dock').
            if not self._idle_enough(state) or bool(state.get('camera_dock_live_active',False)):
                self._record_event("DOCK_WAIT", "기존 AMR 작업 종료 대기 · Camera 3번 도킹", level="WARN")
                return
            if self._dock_sender is None:
                self._set_ignored_command(target)
                self._record_event("DOCK_SEND_ERROR", "카메라 도킹 action sender가 연결되지 않았습니다", level="ERROR")
                return
            ok, message, action_id = self._dock_sender(cfg.robot_key)
            if not ok or not action_id:
                self._set_ignored_command(target)
                self._record_event("DOCK_SEND_ERROR", f"카메라 도킹 시작 실패 · {message}", level="ERROR")
                return
            with self._lock:
                self._active = {"target": target, "phase": "docking", "started_at": now,
                                "dock_action_id": str(action_id)}
            self._accept_dock_after_move(cfg)
            # Set moving=1 in the same commit as accepting the Dock command.
            # Subsequent feedback cycles keep it HIGH while the Dock Action is
            # active, regardless of alternating individual drive API pulses.
            cursor.execute(
                f"UPDATE {_quoted(cfg.schema, cfg.table)} SET amr_moving=1, amr_move_complete=0 WHERE amr_id=?",
                (cfg.robot_id,),
            )
            row["amr_moving"] = True
            row["amr_move_complete"] = False
            self._record_event("DOCK_SENT", f"Camera {cfg.camera_dock_mode} LIVE 실행 · action={action_id}")
            return

        if self._at_target(state, target) and self._idle_enough(state):
            if self._departure_sender is not None:
                ok, message = self._prepare_external_move(cfg)
                if not ok:
                    self._record_event(
                        "MOVE_HOLD_ERROR",
                        f"Auto Charge 억제 시작 실패 · target={target} · {message}",
                        level="ERROR",
                    )
                    return
            self._write_handshake(cursor, cfg, complete=1)
            row["amr_move_complete"] = True
            self._record_move_after_failed_dock(cfg, target)
            self._schedule_autocharge_release('SQL 이미 목표 위치/정지 · complete COMMIT 후 자동충전 허용')
            self._record_event("MOVE_COMPLETE", f"이미 목표 위치 · {target} · complete=True 유지 / Daekhon ACK 대기")
            return

        try:
            task_status_num = int(state.get("task_status")) if state.get("task_status") is not None else None
        except (TypeError, ValueError):
            task_status_num = None
        controller_target = str(state.get("target_id", "") or "").strip()
        if (
            controller_target
            and controller_target.casefold() == target.casefold()
            and (bool(state.get("driving", False)) or task_status_num in {1, 2, 3})
        ):
            if self._departure_sender is not None:
                ok, message = self._prepare_external_move(cfg)
                if not ok:
                    self._record_event(
                        "MOVE_HOLD_ERROR",
                        f"기존 이동 재부착 전 Auto Charge 억제 실패 · target={target} · {message}",
                        level="ERROR",
                    )
                    return
            active = {
                "target": target,
                "order_id": str(state.get("order_id", "") or ""),
                "started_at": now,
                "seen_order": True,
                "reattached": True,
            }
            with self._lock:
                self._active = active
            self._write_handshake(cursor, cfg, complete=0)
            row["amr_move_complete"] = False
            self._record_event("MOVE_REATTACH", f"기존 SEER 이동 작업에 재부착 · target={target}")
            return

        if not self._idle_enough(state):
            self._record_event("MOVE_WAIT", f"기존 AMR 작업 종료 대기 · target={target} · task={task_status_num}", level="WARN")
            return

        self._write_handshake(cursor, cfg, complete=0)
        row["amr_move_complete"] = False
        self._record_event("MOVE_REQUEST", f"DB 명령 수신 · amr_move=1 · target={target}")

        # Every Daekhon move owns the AMR until its completion pulse has fully
        # returned to 0. PrepareExternalDeparture doubles as the Auto Charge
        # hold even when the robot is not currently docked/charging.
        hold_message = ""
        if self._departure_sender is not None:
            ok, hold_message = self._prepare_external_move(cfg)
            if not ok:
                self._write_handshake(cursor, cfg, complete=0)
                row["amr_move_complete"] = False
                with self._lock:
                    self._set_ignored_command(target)
                self._record_event(
                    "MOVE_HOLD_ERROR",
                    f"Auto Charge 억제/충전 해제 준비 실패 · target={target} · {hold_message}",
                    level="ERROR",
                )
                return

        needs_departure = bool(state.get("docking", False)) or bool(state.get("charging", False))
        if needs_departure and self._departure_sender is not None:
            # amr_docking is already 0 (checked above). Keep that Daekhon-owned
            # SQL value untouched while requesting the physical DO2/DO5 release.
            message = hold_message
            active = {
                "target": target,
                "order_id": "",
                "started_at": now,
                "departure_started_at": now,
                "last_departure_request_at": now,
                "departure_attempts": 1,
                "seen_order": False,
                "message": str(message or ""),
                "phase": "departing",
                "force_docking_low": True,
            }
            with self._lock:
                self._active = active
            self._record_event(
                "MOVE_DEPARTURE",
                f"amr_docking=0 확인 · Charge/Dock DO OFF 요청 · target={target}",
            )
            return

        if not self._start_path_order(
            cursor, cfg, row, target=target, now=now, force_docking_low=False
        ):
            self._write_handshake(cursor, cfg, complete=0)
            row["amr_move_complete"] = False
            with self._lock:
                self._set_ignored_command(target)
            self._schedule_autocharge_release("Path Nav send failed")


DEFAULT_SCHEMA_SQL = """-- Daekhon / Lab2M AMR handshake test schema
-- Daekhon writes: amr_targetP='CP7', amr_move=1
-- Daekhon owns: amr_docking interlock (editable only at CP4); Lab2M mirrors moving/currentP/charge
-- On confirmed arrival Lab2M sets amr_move_complete=1 and keeps it high.
-- Daekhon ACKs by writing amr_move=0 and clearing amr_targetP; Lab2M then returns complete to 0.

IF DB_ID(N'DB_AMR') IS NULL
    CREATE DATABASE [DB_AMR];
GO
USE [DB_AMR];
GO
IF OBJECT_ID(N'dbo.TB_AMR', N'U') IS NULL
BEGIN
    CREATE TABLE dbo.TB_AMR (
        amr_id VARCHAR(50) NOT NULL PRIMARY KEY,
        amr_docking BIT NOT NULL DEFAULT(0),
        amr_move BIT NOT NULL DEFAULT(0),
        amr_moving BIT NOT NULL DEFAULT(0),
        amr_move_complete BIT NOT NULL DEFAULT(0),
        amr_currentP NVARCHAR(128) NOT NULL DEFAULT(N''),
        amr_targetP NVARCHAR(128) NOT NULL DEFAULT(N''),
        amr_charge DECIMAL(5,2) NOT NULL DEFAULT(0)
    );
END;
GO
IF NOT EXISTS (SELECT 1 FROM dbo.TB_AMR WHERE amr_id='Lab2m')
    INSERT INTO dbo.TB_AMR (amr_id) VALUES ('Lab2m');
GO
-- Test command:
-- UPDATE dbo.TB_AMR SET amr_targetP='CP7', amr_move_complete=0, amr_move=1 WHERE amr_id='Lab2m';
"""
