"""Start the original repository WebUI as a drop-in SEER dashboard."""

from __future__ import annotations

import argparse
import getpass
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import tomllib
from pathlib import Path


def _bootstrap_windows_runtime() -> None:
    """Use only a runnable local project venv, repairing moved environments."""
    if os.name != "nt" or os.getenv("SEER_WINDOWS_BOOTSTRAPPED") == "1":
        return
    import importlib.util
    repo_root = Path(__file__).resolve().parent.parent
    venv_python = repo_root / ".venv" / "Scripts" / "python.exe"
    helper = repo_root / "windows_runtime.py"
    if not helper.is_file():
        raise SystemExit("Windows runtime helper missing; extract the complete v25 package.")
    spec = importlib.util.spec_from_file_location("_seer_windows_runtime", helper)
    runtime = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runtime)
    status = runtime.probe_venv(repo_root)
    if not status['valid']:
        print("[SEER] Repairing missing/moved .venv: " + status['reason'], flush=True)
        installer = repo_root / "install_windows.bat"
        env = os.environ.copy()
        env["SEER_WINDOWS_BOOTSTRAPPED"] = "1"
        result = subprocess.run(["cmd.exe", "/d", "/c", str(installer)], cwd=str(repo_root), env=env)
        if result.returncode != 0 or not runtime.probe_venv(repo_root)['valid']:
            raise SystemExit("Windows runtime validation/repair failed; see the error above.")
    if Path(sys.executable).resolve() != venv_python.resolve():
        env = os.environ.copy()
        env["SEER_WINDOWS_BOOTSTRAPPED"] = "1"
        os.execve(str(venv_python), [str(venv_python), *sys.argv], env)


_bootstrap_windows_runtime()


def _ensure_windows_mssql_runtime() -> None:
    """Ensure pyodbc and a SQL Server ODBC driver exist on Windows.

    This is intentionally a no-op on non-Windows platforms.  On a fresh
    Windows PC it may show a UAC prompt while Microsoft's ODBC Driver 18 is
    installed.
    """

    if os.name != "nt":
        return

    try:
        import pyodbc  # type: ignore
    except Exception:
        print("[MSSQL] pyodbc가 없어 현재 Python 환경에 자동 설치합니다...")
        result = subprocess.run(
            [sys.executable, "-m", "pip", "install", "--upgrade", "pyodbc>=5.1,<6"]
        )
        if result.returncode != 0:
            raise SystemExit("pyodbc automatic installation failed.")
        try:
            import pyodbc  # type: ignore
        except Exception as exc:
            raise SystemExit(f"pyodbc import failed after installation: {exc}") from exc

    drivers = list(pyodbc.drivers())
    if any(("sql server" in name.lower() or "freetds" in name.lower()) for name in drivers):
        return

    installer = Path(__file__).resolve().parent.parent / "INSTALL_MSSQL_ODBC_DRIVER.bat"
    if not installer.is_file():
        raise SystemExit("SQL Server ODBC driver is missing and the automatic installer was not found.")

    print("[MSSQL] SQL Server ODBC Driver가 없어 Microsoft ODBC Driver 18을 자동 설치합니다...")
    result = subprocess.run(["cmd.exe", "/d", "/c", str(installer)], cwd=str(installer.parent))
    if result.returncode != 0:
        raise SystemExit("Microsoft ODBC Driver automatic installation failed.")

    drivers = list(pyodbc.drivers())
    if not any(("sql server" in name.lower() or "freetds" in name.lower()) for name in drivers):
        raise SystemExit("ODBC installation completed, but Python still cannot see a SQL Server ODBC driver.")


_ensure_windows_mssql_runtime()


# Keep the unchanged Adapter tree free of Python-generated __pycache__ files.
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"


SEER_CLIENT_ROOT = Path(__file__).resolve().parent
DEFAULT_CREDENTIALS_FILE = SEER_CLIENT_ROOT / "webui_credentials.toml"
DEFAULT_VEHICLE_IP = os.getenv("SEER_DEFAULT_VEHICLE_IP", "192.168.20.222").strip() or "192.168.20.222"


DEFAULT_MQTT_PORT = 1883
MOSQUITTO_START_TIMEOUT_SEC = 6.0


def _is_local_mqtt_host(host: str | None) -> bool:
    """Return True when an MQTT hostname points at this computer."""

    value = str(host or "").strip().lower()
    return value in {"127.0.0.1", "localhost", "::1"}


def _tcp_reachable(host: str, port: int, timeout: float = 0.35) -> bool:
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False


def _find_mosquitto_executable(explicit: Path | None = None) -> Path | None:
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit).expanduser())
    env_path = os.getenv("SEER_MOSQUITTO_EXE", "").strip()
    if env_path:
        candidates.append(Path(env_path).expanduser())
    found = shutil.which("mosquitto") or shutil.which("mosquitto.exe")
    if found:
        candidates.append(Path(found))
    if os.name == "nt":
        for base_var in ("ProgramFiles", "ProgramFiles(x86)"):
            base = os.getenv(base_var, "").strip()
            if base:
                candidates.append(Path(base) / "mosquitto" / "mosquitto.exe")
    else:
        candidates.extend((Path("/usr/sbin/mosquitto"), Path("/usr/local/sbin/mosquitto")))
    for candidate in candidates:
        try:
            if candidate.is_file():
                return candidate.resolve()
        except OSError:
            continue
    return None


def _find_mosquitto_config(executable: Path, explicit: Path | None = None) -> Path | None:
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit).expanduser())
    env_path = os.getenv("SEER_MOSQUITTO_CONFIG", "").strip()
    if env_path:
        candidates.append(Path(env_path).expanduser())
    candidates.append(executable.parent / "mosquitto.conf")
    if os.name != "nt":
        candidates.extend((Path("/etc/mosquitto/mosquitto.conf"), Path("/usr/local/etc/mosquitto/mosquitto.conf")))
    for candidate in candidates:
        try:
            if candidate.is_file():
                return candidate.resolve()
        except OSError:
            continue
    return None


def _tail_text(path: Path, max_chars: int = 2000) -> str:
    try:
        data = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    return data[-max_chars:].strip()


def _mosquitto_autostart_log_path(platform_name: str | None = None) -> Path:
    """Return a Mosquitto log path that never lives inside the repository.

    A detached Mosquitto process keeps its stdout log open. Keeping that file
    under ``seer_client/runtime`` makes Windows refuse to delete or replace the
    project directory while the broker is running. Use a per-user state/log
    directory instead. ``SEER_MOSQUITTO_LOG_PATH`` can override the location.
    """

    explicit = os.getenv("SEER_MOSQUITTO_LOG_PATH", "").strip()
    if explicit:
        return Path(explicit).expanduser().resolve()
    if (platform_name or os.name) == "nt":
        base = (
            os.getenv("LOCALAPPDATA", "").strip()
            or os.getenv("TEMP", "").strip()
            or tempfile.gettempdir()
        )
        return Path(base) / "SEER Client" / "logs" / "mosquitto-autostart.log"
    state_home = os.getenv("XDG_STATE_HOME", "").strip()
    base = Path(state_home).expanduser() if state_home else Path.home() / ".local" / "state"
    return base / "seer-client" / "mosquitto-autostart.log"


def _try_install_mosquitto_windows() -> Path | None:
    """Install Mosquitto with WinGet when local MQTT is requested and absent."""

    if os.name != "nt":
        return None
    installer = Path(__file__).resolve().parent.parent / "INSTALL_MQTT_MOSQUITTO.bat"
    if not installer.is_file():
        return None
    print("[MQTT] Local Mosquitto was not found. Attempting automatic Windows installation...")
    try:
        result = subprocess.run(
            ["cmd.exe", "/d", "/c", str(installer)],
            cwd=str(installer.parent),
        )
    except OSError as exc:
        print(f"WARNING: failed to launch Mosquitto installer: {exc}", file=sys.stderr)
        return None
    if result.returncode != 0:
        print("WARNING: Mosquitto automatic installation did not complete.", file=sys.stderr)
        return None
    return _find_mosquitto_executable()


def ensure_local_mqtt_broker(
    host: str | None,
    port: int | None,
    *,
    enabled: bool = True,
    executable: Path | None = None,
    config: Path | None = None,
) -> bool:
    """Start a detached local Mosquitto broker when the requested port is closed.

    The broker is intentionally left running when the WebUI exits so other local
    tools can keep using the same MQTT service. Remote MQTT hosts are never
    started or modified.
    """

    if not enabled or not _is_local_mqtt_host(host):
        return False
    mqtt_host = str(host).strip()
    mqtt_port = int(port or DEFAULT_MQTT_PORT)
    if _tcp_reachable(mqtt_host, mqtt_port):
        print(f"MQTT broker already online: {mqtt_host}:{mqtt_port}")
        return False

    mosquitto = _find_mosquitto_executable(executable)
    if mosquitto is None and os.name == "nt":
        mosquitto = _try_install_mosquitto_windows()
        if mosquitto is not None and _tcp_reachable(mqtt_host, mqtt_port):
            print(f"MQTT broker online after installation: {mqtt_host}:{mqtt_port}")
            return False
    if mosquitto is None:
        print(
            "WARNING: local MQTT is offline and mosquitto executable was not found. "
            "Install Mosquitto or set SEER_MOSQUITTO_EXE.",
            file=sys.stderr,
        )
        return False
    discovered_config = _find_mosquitto_config(mosquitto, config)
    explicit_config_requested = bool(
        config is not None or os.getenv("SEER_MOSQUITTO_CONFIG", "").strip()
    )
    mosquitto_config = discovered_config if explicit_config_requested else None

    log_path = _mosquitto_autostart_log_path()
    log_path.parent.mkdir(parents=True, exist_ok=True)
    command = [str(mosquitto)]
    if mosquitto_config is not None:
        command.extend(("-c", str(mosquitto_config)))
    else:
        # Without an explicitly requested config, launch a local-only broker on
        # exactly the port selected in WebUI/JSON. This also makes non-1883
        # local ports deterministic instead of inheriting an installed config.
        command.extend(("-p", str(mqtt_port)))
    command.append("-v")

    creationflags = 0
    popen_kwargs: dict[str, object] = {}
    if os.name == "nt":
        creationflags = int(getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
        creationflags |= int(getattr(subprocess, "DETACHED_PROCESS", 0))
        creationflags |= int(getattr(subprocess, "CREATE_NO_WINDOW", 0))
        popen_kwargs["creationflags"] = creationflags
    else:
        popen_kwargs["start_new_session"] = True

    try:
        with log_path.open("ab", buffering=0) as log_stream:
            subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log_stream,
                stderr=subprocess.STDOUT,
                close_fds=True,
                cwd=str(mosquitto.parent),
                **popen_kwargs,
            )
    except OSError as exc:
        print(f"WARNING: failed to auto-start Mosquitto: {exc}", file=sys.stderr)
        return False

    deadline = time.monotonic() + MOSQUITTO_START_TIMEOUT_SEC
    while time.monotonic() < deadline:
        if _tcp_reachable(mqtt_host, mqtt_port):
            config_note = f" · config={mosquitto_config}" if mosquitto_config else ""
            print(f"MQTT broker auto-started: {mqtt_host}:{mqtt_port}{config_note}")
            print(f"MQTT log: {log_path}")
            return True
        time.sleep(0.15)

    detail = _tail_text(log_path)
    print(
        f"WARNING: Mosquitto was launched but {mqtt_host}:{mqtt_port} did not open "
        f"within {MOSQUITTO_START_TIMEOUT_SEC:.0f}s. Log: {log_path}",
        file=sys.stderr,
    )
    if detail:
        print(detail, file=sys.stderr)
    return False
REPO_ROOT = SEER_CLIENT_ROOT.parent
for source in (
    SEER_CLIENT_ROOT / "src",
    REPO_ROOT,
    REPO_ROOT / "amr-client-contract" / "src",
    REPO_ROOT / "jibot-client" / "src",
    REPO_ROOT / "adaptor",
):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

from seer_client.launch_config import (  # pyright: ignore[reportMissingImports]  # noqa: E402
    load_launch_config,
    save_launch_config,
)

DEFAULT_LAUNCH_CONFIG = REPO_ROOT / "webui_launch_config.json"

from dataclasses import replace

from seer_client.fleet import (  # pyright: ignore[reportMissingImports]  # noqa: E402
    SeerFleetError,
    SeerRobotConfig,
    load_seer_fleet,
    merge_save_seer_fleet,
)
from seer_client.webui import (  # pyright: ignore[reportMissingImports]  # noqa: E402
    DropInPaths,
    SeerFleetWebUiApplication,
    SeerWebUiApplication,
)


_DIRECT_PERSISTED_FIELDS = (
    "auto_charge_enabled",
    "charger_auto_restore_enabled",
    "charger_ip",
    "auto_charge_mode",
    "dock_charge_landmark",
    "dock_charge_mode",
    "post_charge_push_distance_mm",
    "post_charge_push_speed_mps",
    "post_charge_target_dz_mm",
    "charge_cp",
    "low_soc",
    "high_soc",
    "charge_do",
    "docked_signal_do",
    "poll_interval_sec",
    "dock_confirm_count",
    "reconnect_delay_sec",
    "terminal_status_timeout_sec",
    "dock_position_tolerance_mm",
    "dock_angle_tolerance_deg",
    "dock_release_position_tolerance_mm",
    "dock_release_angle_tolerance_deg",
    "post_push_enabled",
    "post_push_sql_enabled",
    "post_push_path_nav_enabled",
    "post_push_distance_mm",
    "post_push_speed_mps",
)


def _runtime_fleet_path() -> Path:
    return SEER_CLIENT_ROOT / "runtime" / "robots.toml"


def _load_saved_direct_robots(path: Path | None = None) -> tuple[SeerRobotConfig, ...]:
    """Load the last WebUI-saved per-AMR settings without blocking startup.

    ``runtime/robots.toml`` is the operator-state manifest written by the Auto
    Charge page.  BAT/CLI launches used to ignore it and immediately overwrite
    it from argparse defaults, which made a restart appear to forget settings.
    Invalid/stale files are ignored with a warning so recovery remains possible.
    """

    target = Path(path) if path is not None else _runtime_fleet_path()
    if not target.is_file():
        return ()
    try:
        return tuple(load_seer_fleet(target))
    except (OSError, SeerFleetError, ValueError) as exc:
        print(f"[SEER PERSIST] saved AMR settings ignored: {exc}", file=sys.stderr)
        return ()


def _saved_operator_fields_by_ip(path: Path | None = None) -> dict[str, frozenset[str]]:
    """Return which operator-editable keys were actually present on disk.

    Old generated manifests contained only id/IP/network basics.  Treating
    dataclass defaults from those old files as user choices would incorrectly
    turn Auto Charge off on upgrade.  Presence tracking lets us reuse the old
    serial/runtime directory while restoring only values that were truly saved.
    """

    target = Path(path) if path is not None else _runtime_fleet_path()
    if not target.is_file():
        return {}
    try:
        with target.open("rb") as handle:
            data = tomllib.load(handle)
    except (OSError, tomllib.TOMLDecodeError):
        return {}
    rows = data.get("robot")
    if not isinstance(rows, list):
        return {}
    result: dict[str, frozenset[str]] = {}
    for row in rows:
        if not isinstance(row, dict):
            continue
        ip = str(row.get("vehicle_ip") or "").strip()
        if not ip:
            continue
        result[ip] = frozenset(name for name in _DIRECT_PERSISTED_FIELDS if name in row)
    return result


def _default_direct_robot(args, vehicle_ip: str, *, serial: str) -> SeerRobotConfig:
    return SeerRobotConfig(
        serial=serial,
        vehicle_ip=vehicle_ip,
        simulator=False,
        x=args.x,
        y=args.y,
        theta=args.theta,
        battery=args.battery,
        charging=args.charging,
        state_port=args.seer_state_port,
        control_port=args.seer_control_port,
        task_port=args.seer_task_port,
        config_port=args.seer_config_port,
        other_port=args.seer_other_port,
        motor_names=args.seer_motor_names,
        mqtt_host=args.mqtt_host,
        mqtt_port=args.mqtt_port,
        auto_start=not args.no_auto_start,
        auto_charge_enabled=args.auto_charge,
        charge_cp=args.charge_cp,
        low_soc=args.low_soc,
        high_soc=args.high_soc,
        charge_do=args.charge_do,
        docked_signal_do=args.docked_signal_do,
        poll_interval_sec=args.charge_poll_interval,
        dock_confirm_count=args.dock_confirm_count,
        reconnect_delay_sec=args.charge_reconnect_delay,
        terminal_status_timeout_sec=getattr(args, "charge_terminal_status_timeout", 3.0),
    )


def _restore_direct_robot_configs(args, vehicle_ips: tuple[str, ...]) -> tuple[SeerRobotConfig, ...]:
    """Build direct-IP robots while restoring WebUI-edited state by vehicle IP.

    The AMR IP entered in the BAT remains authoritative.  MQTT Host/Port remain
    authoritative from ``webui_launch_config.json``.  Operator-editable Auto
    Charge values and the previous robot serial are restored from the runtime
    manifest, so the same per-AMR runtime directory (Recipes/Actions, docking
    profile, SQL/runtime caches, etc.) is reused after every BAT restart.
    """

    saved = _load_saved_direct_robots()
    by_ip = {str(robot.vehicle_ip).strip(): robot for robot in saved if str(robot.vehicle_ip).strip()}
    present_fields = _saved_operator_fields_by_ip()
    restored: list[SeerRobotConfig] = []
    multiple = len(vehicle_ips) > 1
    for vehicle_ip in vehicle_ips:
        previous = by_ip.get(vehicle_ip)
        if previous is not None:
            serial = previous.serial
        elif multiple:
            serial = f"{args.id}-IP-{vehicle_ip.replace('.', '-').replace(':', '-')}"
        else:
            serial = args.id
        current = _default_direct_robot(args, vehicle_ip, serial=serial)
        if previous is not None:
            fields = present_fields.get(vehicle_ip, frozenset())
            persisted = {name: getattr(previous, name) for name in fields}
            if persisted:
                current = replace(current, **persisted)
                print(
                    f"[SEER PERSIST] restored {vehicle_ip} as {serial}: "
                    f"AutoCharge={current.auto_charge_enabled} "
                    f"SOC={current.low_soc:g}->{current.high_soc:g} "
                    f"CP={current.charge_cp} PostPush={current.post_push_enabled}"
                )
            else:
                print(
                    f"[SEER PERSIST] reused {vehicle_ip} identity {serial}; "
                    "legacy manifest has no saved Auto Charge values, so launch defaults are kept"
                )
        restored.append(current)
    return tuple(restored)


def _persist_direct_robot_manifest(robots: tuple[SeerRobotConfig, ...]) -> None:
    """Persist active profiles without altering inactive saved AMR rows."""

    if robots:
        merge_save_seer_fleet(_runtime_fleet_path(), robots)



def load_webui_credentials(path: Path) -> dict[str, str]:
    """Load username/password from a local TOML file when it exists."""

    credential_path = Path(path).expanduser()
    if not credential_path.is_file():
        return {}
    try:
        with credential_path.open("rb") as stream:
            document = tomllib.load(stream)
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise ValueError(f"cannot read WebUI credentials file {credential_path}: {exc}") from exc
    section = document.get("webui", document)
    if not isinstance(section, dict):
        raise ValueError("WebUI credentials file [webui] must be a TOML table")
    result: dict[str, str] = {}
    for key in ("username", "password"):
        value = section.get(key, "")
        if not isinstance(value, str):
            raise ValueError(f"WebUI credentials {key} must be a string")
        result[key] = value
    return result


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=(
            "Run the repository's unchanged WebUI with a drop-in SEER "
            "real/simulator adapter."
        )
    )
    parser.add_argument(
        "--fleet",
        "--fleet-config",
        type=Path,
        help=(
            "SEER fleet TOML with one or more [[robot]] entries. "
            "When set, per-robot --id/--vehicle-ip/--simulator options are ignored."
        ),
    )
    parser.add_argument("--simulator", action="store_true")
    parser.add_argument("--id", default="SEER-SIM-001")
    parser.add_argument(
        "--vehicle-ip",
        action="append",
        default=[],
        help=(
            "SEER controller IP. Repeat this option to show multiple AMRs in one WebUI. "
            "With one IP the original single-AMR control path is used unchanged."
        ),
    )
    parser.add_argument(
        "--vehicle-ips",
        default="",
        help=(
            "Comma/semicolon/space separated SEER controller IP list. "
            "This is convenient for interactive Windows BAT launchers."
        ),
    )
    parser.add_argument(
        "--launch-config",
        type=Path,
        help=(
            "JSON launch config containing amr_ips, mqtt_host and mqtt_port. "
            "When supplied, amr_ips are used unless --vehicle-ip/--vehicle-ips is given."
        ),
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9010)
    parser.add_argument(
        "--credentials-file",
        type=Path,
        default=Path(
            os.getenv("SEER_WEBUI_CREDENTIALS_FILE", str(DEFAULT_CREDENTIALS_FILE))
        ),
        help=(
            "TOML file containing [webui] username/password. "
            "CLI options take precedence over the file."
        ),
    )
    parser.add_argument("--username")
    parser.add_argument("--password")
    parser.add_argument("--mqtt-host")
    parser.add_argument("--mqtt-port", type=int)
    parser.add_argument(
        "--webui-vda-transport",
        choices=("local", "mqtt"),
        default=os.getenv("SEER_WEBUI_VDA_TRANSPORT", "mqtt").strip().lower() or "mqtt",
        help=(
            "WebUI command transport. 'local' (default) sends the same VDA5050 JSON "
            "to the Adapter over localhost TCP; 'mqtt' routes commands through the FMS broker."
        ),
    )
    parser.add_argument(
        "--no-auto-start-mqtt",
        action="store_true",
        help=(
            "Do not auto-start local Mosquitto when --mqtt-host is localhost/127.0.0.1. "
            "By default a missing local broker is started and left running."
        ),
    )
    parser.add_argument(
        "--mosquitto-exe",
        type=Path,
        help="Optional mosquitto executable path used for local MQTT auto-start.",
    )
    parser.add_argument(
        "--mosquitto-config",
        type=Path,
        help="Optional mosquitto.conf path used for local MQTT auto-start.",
    )
    parser.add_argument(
        "--remember-launch-ips",
        action="store_true",
        help="Save the manually entered direct AMR IP list back to webui_launch_config.json.",
    )
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--theta", type=float, default=0.0)
    parser.add_argument("--battery", type=float, default=70.0)
    parser.add_argument("--charging", action="store_true")
    parser.add_argument("--seer-state-port", type=int, default=19204)
    parser.add_argument("--seer-control-port", type=int, default=19205)
    parser.add_argument("--seer-task-port", type=int, default=19206)
    parser.add_argument("--seer-config-port", type=int, default=19207)
    parser.add_argument("--seer-other-port", type=int, default=19210)
    parser.add_argument("--seer-motor-names", default="")
    parser.add_argument(
        "--auto-charge",
        action="store_true",
        help="Enable autonomous low-SOC charging for direct --vehicle-ip mode.",
    )
    parser.add_argument("--charge-cp", default="CP1")
    parser.add_argument("--low-soc", type=float, default=70.0)
    parser.add_argument("--high-soc", type=float, default=80.0)
    parser.add_argument("--charge-do", type=int, default=2)
    parser.add_argument("--docked-signal-do", type=int, default=5)
    parser.add_argument("--charge-poll-interval", type=float, default=0.5)
    parser.add_argument("--dock-confirm-count", type=int, default=3)
    parser.add_argument("--charge-reconnect-delay", type=float, default=3.0)
    parser.add_argument("--charge-terminal-status-timeout", type=float, default=3.0)
    parser.add_argument(
        "--no-auto-start",
        action="store_true",
        help="Open WebUI with the adapter stopped; use its Start button later.",
    )
    args = parser.parse_args(argv)
    try:
        file_credentials = load_webui_credentials(args.credentials_file)
    except ValueError as exc:
        parser.error(str(exc))
    args.username = (
        args.username
        or file_credentials.get("username", "")
        or os.getenv("SEER_WEBUI_USERNAME", "")
        or "seer"
    )
    args.password = (
        args.password
        or file_credentials.get("password", "")
        or os.getenv("SEER_WEBUI_PASSWORD", "")
    )
    if not args.password and sys.stdin.isatty():
        args.password = getpass.getpass("SEER WebUI password (12+ characters): ")
    if not args.password:
        parser.error(
            "set [webui].password in webui_credentials.toml, "
            "set SEER_WEBUI_PASSWORD, or pass --password"
        )

    # Allow a launcher to pass a whole AMR list as one quoted argument while
    # preserving the existing repeatable --vehicle-ip interface.
    packed_vehicle_ips = str(args.vehicle_ips or "").replace(",", " ").replace(";", " ")
    if packed_vehicle_ips.strip():
        args.vehicle_ip = [*args.vehicle_ip, *packed_vehicle_ips.split()]
    args.vehicle_ip = list(
        dict.fromkeys(str(ip).strip() for ip in args.vehicle_ip if str(ip).strip())
    )

    # MQTT settings always inherit from the shared human-editable JSON when the
    # CLI does not override them. AMR IPs are read from JSON only for the
    # dedicated automatic-config launcher (explicit --launch-config), so the
    # normal START_WEBUI.bat remains interactive.
    args.launch_config_path = (
        Path(args.launch_config).expanduser().resolve()
        if args.launch_config is not None
        else DEFAULT_LAUNCH_CONFIG.resolve()
    )
    try:
        launch_cfg = load_launch_config(
            args.launch_config_path,
            missing_ok=args.launch_config is None,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if args.mqtt_host is None:
        args.mqtt_host = str(launch_cfg.get("mqtt_host", "127.0.0.1") or "127.0.0.1").strip()
    if args.mqtt_port is None:
        args.mqtt_port = int(launch_cfg.get("mqtt_port", 1883) or 1883)
    if (
        args.launch_config is not None
        and not args.fleet
        and not args.simulator
        and not args.vehicle_ip
    ):
        args.vehicle_ip = list(launch_cfg.get("amr_ips", ()) or ())
        if args.vehicle_ip:
            print("[SEER WEBUI JSON AMR LIST] " + ", ".join(args.vehicle_ip))
    print(f"[SEER WEBUI MQTT] {args.mqtt_host}:{args.mqtt_port}")

    if args.fleet:
        try:
            args.robots = load_seer_fleet(args.fleet)
        except SeerFleetError as exc:
            parser.error(str(exc))
    elif not args.simulator and not args.vehicle_ip:
        args.vehicle_ip = [DEFAULT_VEHICLE_IP]
        print(f"[SEER WEBUI DEFAULT AMR] {DEFAULT_VEHICLE_IP}")
    if args.fleet and args.vehicle_ip:
        parser.error("--fleet and --vehicle-ip cannot be used together")
    if args.remember_launch_ips and not args.fleet and not args.simulator and args.vehicle_ip:
        try:
            save_launch_config(args.launch_config_path, amr_ips=args.vehicle_ip)
            print("[SEER PERSIST] remembered AMR IP list: " + ", ".join(args.vehicle_ip))
        except (OSError, ValueError) as exc:
            print(f"WARNING: AMR IP list could not be remembered: {exc}", file=sys.stderr)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    ensure_local_mqtt_broker(
        args.mqtt_host,
        args.mqtt_port,
        enabled=not args.no_auto_start_mqtt,
        executable=args.mosquitto_exe,
        config=args.mosquitto_config,
    )
    if args.fleet:
        app = SeerFleetWebUiApplication(
            robots=args.robots,
            username=args.username,
            password=args.password,
            host=args.host,
            port=args.port,
            mqtt_host=args.mqtt_host,
            mqtt_port=args.mqtt_port,
            auto_start=not args.no_auto_start,
            webui_vda_transport=args.webui_vda_transport,
            fleet_path=args.fleet,
            launch_config_path=args.launch_config_path,
        )
        return app.serve()

    vehicle_ips = tuple(dict.fromkeys(str(ip).strip() for ip in args.vehicle_ip if str(ip).strip()))
    direct_robots = _restore_direct_robot_configs(args, vehicle_ips) if vehicle_ips else ()
    if direct_robots:
        # Save the fully resolved profile before any DropInPaths.prepare() call.
        # This prevents a BAT restart from replacing WebUI-edited Auto Charge
        # values with argparse defaults even if startup is interrupted later.
        _persist_direct_robot_manifest(direct_robots)

    if len(direct_robots) > 1:
        print("[SEER WEBUI AMR LIST] " + ", ".join(robot.vehicle_ip for robot in direct_robots))
        print(f"[SEER WEBUI SELECTED] {direct_robots[0].vehicle_ip}")
        app = SeerFleetWebUiApplication(
            robots=direct_robots,
            username=args.username,
            password=args.password,
            host=args.host,
            port=args.port,
            mqtt_host=args.mqtt_host,
            mqtt_port=args.mqtt_port,
            auto_start=not args.no_auto_start,
            webui_vda_transport=args.webui_vda_transport,
            launch_config_path=args.launch_config_path,
        )
        return app.serve()

    if direct_robots:
        robot = direct_robots[0]
        # Single-AMR direct mode now uses a stable per-robot runtime directory.
        # If an older shared runtime/recipes.hcl exists, DropInPaths.prepare()
        # migrates it once into this member directory, preserving Block Builder
        # Actions when switching between one-AMR and multi-AMR launches.
        paths = DropInPaths.for_robot(robot.serial)
        app = SeerWebUiApplication(
            serial=robot.serial,
            simulator=False,
            vehicle_ip=robot.vehicle_ip,
            username=args.username,
            password=args.password,
            host=args.host,
            port=args.port,
            mqtt_host=args.mqtt_host,
            mqtt_port=args.mqtt_port,
            x=robot.x,
            y=robot.y,
            theta=robot.theta,
            battery=robot.battery,
            charging=robot.charging,
            state_port=robot.state_port,
            control_port=robot.control_port,
            task_port=robot.task_port,
            config_port=robot.config_port,
            other_port=robot.other_port,
            motor_names=robot.motor_names,
            auto_start=not args.no_auto_start,
            auto_charge_enabled=robot.auto_charge_enabled,
            charger_auto_restore_enabled=robot.charger_auto_restore_enabled,
            charger_ip=robot.charger_ip,
            auto_charge_mode=robot.auto_charge_mode,
            dock_charge_landmark=robot.dock_charge_landmark,
            dock_charge_mode=robot.dock_charge_mode,
            post_charge_push_distance_mm=robot.post_charge_push_distance_mm,
            post_charge_push_speed_mps=robot.post_charge_push_speed_mps,
            post_charge_target_dz_mm=robot.post_charge_target_dz_mm,
            charge_cp=robot.charge_cp,
            low_soc=robot.low_soc,
            high_soc=robot.high_soc,
            charge_do=robot.charge_do,
            docked_signal_do=robot.docked_signal_do,
            poll_interval_sec=robot.poll_interval_sec,
            dock_confirm_count=robot.dock_confirm_count,
            reconnect_delay_sec=robot.reconnect_delay_sec,
            terminal_status_timeout_sec=robot.terminal_status_timeout_sec,
            dock_position_tolerance_mm=robot.dock_position_tolerance_mm,
            dock_angle_tolerance_deg=robot.dock_angle_tolerance_deg,
            dock_release_position_tolerance_mm=robot.dock_release_position_tolerance_mm,
            dock_release_angle_tolerance_deg=robot.dock_release_angle_tolerance_deg,
            post_push_enabled=robot.post_push_enabled,
            post_push_sql_enabled=robot.post_push_sql_enabled,
            post_push_path_nav_enabled=robot.post_push_path_nav_enabled,
            post_push_distance_mm=robot.post_push_distance_mm,
            post_push_speed_mps=robot.post_push_speed_mps,
            webui_vda_transport=args.webui_vda_transport,
            paths=paths,
            launch_config_path=args.launch_config_path,
        )
        return app.serve()

    # Simulator mode intentionally keeps the original single-runtime behavior.
    app = SeerWebUiApplication(
        serial=args.id,
        simulator=args.simulator,
        vehicle_ip="",
        username=args.username,
        password=args.password,
        host=args.host,
        port=args.port,
        mqtt_host=args.mqtt_host,
        mqtt_port=args.mqtt_port,
        x=args.x,
        y=args.y,
        theta=args.theta,
        battery=args.battery,
        charging=args.charging,
        state_port=args.seer_state_port,
        control_port=args.seer_control_port,
        task_port=args.seer_task_port,
        config_port=args.seer_config_port,
        other_port=args.seer_other_port,
        motor_names=args.seer_motor_names,
        auto_start=not args.no_auto_start,
        auto_charge_enabled=args.auto_charge,
        charge_cp=args.charge_cp,
        low_soc=args.low_soc,
        high_soc=args.high_soc,
        charge_do=args.charge_do,
        docked_signal_do=args.docked_signal_do,
        poll_interval_sec=args.charge_poll_interval,
        dock_confirm_count=args.dock_confirm_count,
        reconnect_delay_sec=args.charge_reconnect_delay,
        terminal_status_timeout_sec=getattr(args, "charge_terminal_status_timeout", 3.0),
        webui_vda_transport=args.webui_vda_transport,
        launch_config_path=args.launch_config_path,
    )
    return app.serve()


if __name__ == "__main__":
    raise SystemExit(main())
