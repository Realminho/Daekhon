from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from seer_client.sql_bridge import SqlBridge  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Create DB_AMR / dbo.TB_AMR for SEER AMR testing")
    parser.add_argument("--server", default=r"localhost\SQLEXPRESS")
    parser.add_argument("--database", default="DB_AMR")
    parser.add_argument("--table", default="TB_AMR")
    parser.add_argument("--robot-id", default="Lab2m")
    args = parser.parse_args()

    bridge = SqlBridge(
        config_path=HERE.parent / "runtime" / "seer-sql-bridge-test-create.json",
        state_provider=lambda _key: {},
        command_sender=lambda _key, _target: (False, "not used", ""),
    )
    raw = {
        "server": args.server,
        "port": 1433,
        "database": args.database,
        "username": "",
        "windows_auth": True,
        "driver": "ODBC Driver 18 for SQL Server",
        "schema": "dbo",
        "table": args.table,
        "robot_key": "",
        "robot_id": args.robot_id,
        "peer_robot_id": "",
        "poll_interval_sec": 1.0,
        "command_timeout_sec": 900.0,
        "encrypt": True,
        "trust_server_certificate": True,
        "lock_webui": False,
    }
    try:
        print(bridge.create_test_database_and_table(raw, password=""))
        print()
        print("테스트 명령 예시:")
        print(f"UPDATE dbo.{args.table} SET amr_targetP='CP7', amr_move_complete=0, amr_move=1 WHERE amr_id='{args.robot_id}';")
        return 0
    except Exception as exc:
        print(f"[ERROR] {type(exc).__name__}: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
