"""Run the repository's unmodified adapter with SeerClient injected at runtime.

Usage from the repository root:

    python seer_client/run_adapter.py --id SEER-001 --vehicle-ip 192.168.192.5
    python seer_client/run_adapter.py --simulator --id SEER-SIM-001
"""

from __future__ import annotations

import argparse
import asyncio
import importlib.util
import os
import sys
import time
from pathlib import Path


# The shared Adapter is imported from its unchanged source directory. Do not
# leave Python bytecode beside those original files during a SEER run.
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"


SEER_CLIENT_ROOT = Path(__file__).resolve().parent
REPO_ROOT = SEER_CLIENT_ROOT.parent
ADAPTOR_ROOT = REPO_ROOT / "adaptor"
for source in (
    SEER_CLIENT_ROOT / "src",
    REPO_ROOT,
    REPO_ROOT / "amr-client-contract" / "src",
    REPO_ROOT / "jibot-client" / "src",
    REPO_ROOT / "jibot-simulator",
    ADAPTOR_ROOT,
):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

from seer_client.bridge import install_into_adapter_main  # pyright: ignore[reportMissingImports]  # noqa: E402
from seer_client.dropin_control import (  # pyright: ignore[reportMissingImports]  # noqa: E402
    install_dropin_control_server,
    reserve_local_port,
)
from seer_client.dropin_devices import install_dropin_device_modules  # pyright: ignore[reportMissingImports]  # noqa: E402
from seer_client.hcl_config import ensure_hcl_files  # pyright: ignore[reportMissingImports]  # noqa: E402


def _apply_seer_runtime_options(argv: list[str]) -> list[str]:
    """Consume SEER-only flags before the shared adapter parses its CLI.

    The original adapter must remain usable by JIBOT and therefore does not
    know SEER's five TCP ports.  This small pre-parser converts the SEER flags
    to the environment variables already consumed by ``seer_client.bridge``
    and returns all remaining shared adapter arguments unchanged.
    """

    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--seer-state-port", type=int)
    parser.add_argument("--seer-control-port", type=int)
    parser.add_argument("--seer-task-port", type=int)
    parser.add_argument("--seer-config-port", type=int)
    parser.add_argument("--seer-other-port", type=int)
    parser.add_argument("--seer-motor-names")
    parser.add_argument("--seer-protocol-version", type=int)
    parser.add_argument("--seer-command-timeout", type=float)
    parser.add_argument("--seer-min-request-interval", type=float)
    parser.add_argument("--seer-status-poll-interval", type=float)
    parser.add_argument("--seer-navigation-timeout", type=float)
    parser.add_argument("--seer-extensions-path")
    parser.add_argument("--seer-recipes-path")
    parser.add_argument("--seer-auto-charge-enabled")
    parser.add_argument("--seer-auto-charge-mode")
    parser.add_argument("--seer-dock-charge-landmark")
    parser.add_argument("--seer-dock-charge-dock-mode")
    parser.add_argument("--seer-post-charge-push-distance-mm", type=float)
    parser.add_argument("--seer-post-charge-push-speed-mps", type=float)
    parser.add_argument("--seer-post-charge-target-dz-mm", type=float)
    parser.add_argument("--seer-auto-charge-cp")
    parser.add_argument("--seer-auto-charge-low-soc", type=float)
    parser.add_argument("--seer-auto-charge-high-soc", type=float)
    parser.add_argument("--seer-auto-charge-do", type=int)
    parser.add_argument("--seer-auto-charge-docked-signal-do", type=int)
    parser.add_argument("--seer-auto-charge-poll-interval", type=float)
    parser.add_argument("--seer-auto-charge-dock-confirm-count", type=int)
    parser.add_argument("--seer-auto-charge-reconnect-delay", type=float)
    parser.add_argument("--seer-auto-charge-terminal-status-timeout", type=float)
    parser.add_argument("--seer-charger-auto-restore-enabled")
    parser.add_argument("--seer-charger-ip")
    parser.add_argument("--seer-sql-dock-snapshot-path")
    parser.add_argument("--seer-auto-charge-dock-position-tolerance-mm", type=float)
    parser.add_argument("--seer-auto-charge-dock-angle-tolerance-deg", type=float)
    parser.add_argument("--seer-auto-charge-dock-release-position-tolerance-mm", type=float)
    parser.add_argument("--seer-auto-charge-dock-release-angle-tolerance-deg", type=float)
    parser.add_argument("--seer-auto-charge-post-push-enabled")
    parser.add_argument("--seer-auto-charge-post-push-distance-mm", type=float)
    parser.add_argument("--seer-auto-charge-post-push-speed-mps", type=float)
    parser.add_argument("--seer-startup-battery-soc", type=float)
    options, remaining = parser.parse_known_args(argv)
    default_hcl = ensure_hcl_files(SEER_CLIENT_ROOT / "runtime")
    values = {
        "SEER_STATE_PORT": options.seer_state_port,
        "SEER_CONTROL_PORT": options.seer_control_port,
        "SEER_TASK_PORT": options.seer_task_port,
        "SEER_CONFIG_PORT": options.seer_config_port,
        "SEER_OTHER_PORT": options.seer_other_port,
        "SEER_MOTOR_NAMES": options.seer_motor_names,
        "SEER_PROTOCOL_VERSION": options.seer_protocol_version,
        "SEER_COMMAND_TIMEOUT_SEC": options.seer_command_timeout,
        "SEER_MIN_REQUEST_INTERVAL_SEC": options.seer_min_request_interval,
        "SEER_STATUS_POLL_INTERVAL_SEC": options.seer_status_poll_interval,
        "SEER_NAVIGATION_TIMEOUT_SEC": options.seer_navigation_timeout,
        "SEER_EXTENSIONS_PATH": (
            options.seer_extensions_path
            or os.getenv("SEER_EXTENSIONS_PATH")
            or str(default_hcl.extensions)
        ),
        "SEER_RECIPES_PATH": (
            options.seer_recipes_path
            or os.getenv("SEER_RECIPES_PATH")
            or str(default_hcl.recipes)
        ),
        "SEER_AUTO_CHARGE_ENABLED": options.seer_auto_charge_enabled,
        "SEER_CHARGER_AUTO_RESTORE_ENABLED": options.seer_charger_auto_restore_enabled,
        "SEER_CHARGER_IP": options.seer_charger_ip,
        "SEER_SQL_DOCK_SNAPSHOT_PATH": options.seer_sql_dock_snapshot_path,
        "SEER_AUTO_CHARGE_MODE": options.seer_auto_charge_mode,
        "SEER_DOCK_CHARGE_LANDMARK": options.seer_dock_charge_landmark,
        "SEER_DOCK_CHARGE_DOCK_MODE": options.seer_dock_charge_dock_mode,
        "SEER_POST_CHARGE_PUSH_DISTANCE_MM": options.seer_post_charge_push_distance_mm,
        "SEER_POST_CHARGE_PUSH_SPEED_MPS": options.seer_post_charge_push_speed_mps,
        "SEER_POST_CHARGE_TARGET_DZ_MM": options.seer_post_charge_target_dz_mm,
        "SEER_AUTO_CHARGE_CP": options.seer_auto_charge_cp,
        "SEER_AUTO_CHARGE_LOW_SOC": options.seer_auto_charge_low_soc,
        "SEER_AUTO_CHARGE_HIGH_SOC": options.seer_auto_charge_high_soc,
        "SEER_AUTO_CHARGE_DO": options.seer_auto_charge_do,
        "SEER_AUTO_CHARGE_DOCKED_SIGNAL_DO": options.seer_auto_charge_docked_signal_do,
        "SEER_AUTO_CHARGE_POLL_INTERVAL_SEC": options.seer_auto_charge_poll_interval,
        "SEER_AUTO_CHARGE_DOCK_CONFIRM_COUNT": options.seer_auto_charge_dock_confirm_count,
        "SEER_AUTO_CHARGE_RECONNECT_DELAY_SEC": options.seer_auto_charge_reconnect_delay,
        "SEER_AUTO_CHARGE_TERMINAL_STATUS_TIMEOUT_SEC": options.seer_auto_charge_terminal_status_timeout,
        "SEER_AUTO_CHARGE_DOCK_POSITION_TOLERANCE_MM": options.seer_auto_charge_dock_position_tolerance_mm,
        "SEER_AUTO_CHARGE_DOCK_ANGLE_TOLERANCE_DEG": options.seer_auto_charge_dock_angle_tolerance_deg,
        "SEER_AUTO_CHARGE_DOCK_RELEASE_POSITION_TOLERANCE_MM": options.seer_auto_charge_dock_release_position_tolerance_mm,
        "SEER_AUTO_CHARGE_DOCK_RELEASE_ANGLE_TOLERANCE_DEG": options.seer_auto_charge_dock_release_angle_tolerance_deg,
        "SEER_AUTO_CHARGE_POST_PUSH_ENABLED": options.seer_auto_charge_post_push_enabled,
        "SEER_AUTO_CHARGE_POST_PUSH_DISTANCE_MM": options.seer_auto_charge_post_push_distance_mm,
        "SEER_AUTO_CHARGE_POST_PUSH_SPEED_MPS": options.seer_auto_charge_post_push_speed_mps,
        "SEER_STARTUP_BATTERY_SOC": options.seer_startup_battery_soc,
    }
    for name, value in values.items():
        if value is not None:
            os.environ[name] = str(value)
    return remaining


def _load_original_main():
    path = ADAPTOR_ROOT / "main.py"
    spec = importlib.util.spec_from_file_location("original_amr_adapter_main", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load original adapter main: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _ensure_control_ipc_endpoint() -> None:
    """Choose a localhost control port when CLI users did not provide one.

    WebUI-managed launches already inject ``SEER_CONTROL_IPC_PORT``.  Direct
    ``run_adapter.py`` launches used to fail when that environment variable was
    missing, so ask the OS for a free localhost port instead.
    """

    host = os.getenv("SEER_CONTROL_IPC_HOST", "").strip() or "127.0.0.1"
    os.environ["SEER_CONTROL_IPC_HOST"] = host

    raw_port = os.getenv("SEER_CONTROL_IPC_PORT", "").strip()
    if raw_port:
        try:
            port = int(raw_port)
        except ValueError as exc:
            raise RuntimeError("SEER_CONTROL_IPC_PORT must be an integer") from exc
        if not 1 <= port <= 65535:
            raise RuntimeError("SEER_CONTROL_IPC_PORT must be between 1 and 65535")
        return

    port = reserve_local_port()
    os.environ["SEER_CONTROL_IPC_PORT"] = str(port)
    print(f"[SEER CONTROL IPC AUTO] host={host} port={port}")


def _apply_dropin_ipc_root() -> None:
    """Point original Adapter IPC at an optional drop-in runtime directory."""

    runtime_root = os.getenv("SEER_RUNTIME_ROOT", "").strip()
    if not runtime_root:
        runtime_root = str(SEER_CLIENT_ROOT / "runtime" / "ipc")
        os.environ["SEER_RUNTIME_ROOT"] = runtime_root
    from core import ipc_paths  # pyright: ignore[reportMissingImports]

    ipc_paths.RUNTIME_ROOT = Path(runtime_root)


def _install_windows_ipc_write_retry() -> None:
    """Tolerate short WebUI reader/atomic-replace collisions on Windows."""

    if os.name != "nt":
        return
    from core import ipc_paths  # pyright: ignore[reportMissingImports]

    if getattr(ipc_paths, "_seer_windows_retry_installed", False):
        return
    original = ipc_paths.atomic_write_json

    def atomic_write_json(path, obj) -> None:
        for attempt in range(20):
            try:
                original(path, obj)
                return
            except PermissionError:
                if attempt == 19:
                    raise
                time.sleep(0.01 * (attempt + 1))

    ipc_paths.atomic_write_json = atomic_write_json
    ipc_paths._seer_windows_retry_installed = True


def main() -> None:
    sys.argv[1:] = _apply_seer_runtime_options(sys.argv[1:])
    adapter_main = _load_original_main()
    _ensure_control_ipc_endpoint()
    _apply_dropin_ipc_root()
    _install_windows_ipc_write_retry()
    install_into_adapter_main(adapter_main)
    install_dropin_device_modules()
    install_dropin_control_server()
    asyncio.run(adapter_main.main())


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nKeyboard interrupt received.")
