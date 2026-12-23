from __future__ import annotations

from pathlib import Path

from seer_client.sql_bridge import SqlBridge, SqlBridgeConfig


class FakeCursor:
    def __init__(self) -> None:
        self.calls = []

    def execute(self, sql, params=()):
        self.calls.append((str(sql), tuple(params or ())))
        return self


def _bridge(tmp_path: Path, sender):
    return SqlBridge(
        config_path=tmp_path / "seer-sql-bridge.json",
        state_provider=lambda _key: {},
        command_sender=sender,
    )


def test_legacy_table_name_migrates_to_tb_amr():
    cfg = SqlBridgeConfig.from_mapping({
        "server": "localhost",
        "database": "DB_AMR",
        "windows_auth": True,
        "table": "AMR_ROBOT_IO",
    })
    assert cfg.table == "TB_AMR"
    assert cfg.lock_webui is False


def test_move_one_is_sent_once_then_amr_holds_complete_until_daekhon_ack(tmp_path):
    sent = []

    def sender(_key, target):
        sent.append(target)
        return True, "ok", "SQL-1"

    bridge = _bridge(tmp_path, sender)
    cfg = SqlBridgeConfig(
        server="localhost", database="DB_AMR", table="TB_AMR",
        robot_key="seer:1", robot_id="AMR01",
    )
    cur = FakeCursor()
    row = {
        "amr_move": 1,
        "amr_move_complete": 0,
        "amr_targetP": "CP7",
    }
    idle = {
        "online": True, "driving": False, "status": "IDLE",
        "task_status": 0, "target_id": "", "current_position": "LM1",
        "emergency": "NONE", "order_id": "",
    }
    bridge._handle_command(cur, cfg, idle, row)
    assert sent == ["CP7"]
    assert bridge.status()["active"]["target"] == "CP7"

    moving = dict(idle, driving=True, task_status=2, target_id="CP7", order_id="SQL-1")
    bridge._handle_command(cur, cfg, moving, row)
    assert sent == ["CP7"]

    arrived = dict(idle, current_position="CP7", target_id="CP7", order_id="SQL-1")
    # Two consecutive target observations stabilize Current Point; completion is
    # emitted only while the AMR is actually stopped/idle.
    bridge._handle_command(cur, cfg, arrived, row)
    bridge._handle_command(cur, cfg, arrived, row)
    assert row["amr_move"] == 1
    assert row["amr_move_complete"] is True
    assert row["amr_targetP"] == "CP7"
    assert bridge.status()["active"] == {}
    # AMR owns only complete here; Daekhon-owned move/target stay untouched.
    assert any("amr_move_complete=?" in sql for sql, _ in cur.calls)
    assert not any("amr_move=?" in sql or "amr_targetP=?" in sql for sql, _ in cur.calls)


def test_move_complete_returns_to_zero_only_after_daekhon_ack(tmp_path):
    bridge = _bridge(tmp_path, lambda _key, _target: (True, "ok", "1"))
    cfg = SqlBridgeConfig(server="localhost", database="DB_AMR", table="TB_AMR", robot_id="AMR01")
    cur = FakeCursor()
    state = {"online": True, "driving": False, "status": "IDLE", "task_status": 0, "current_position": "CP7"}
    # Not ACKed yet: target remains populated, so complete must stay True forever.
    row = {"amr_move": 0, "amr_move_complete": 1, "amr_targetP": "CP7"}
    bridge._handle_command(cur, cfg, state, row)
    assert row["amr_move_complete"] == 1

    # Exact Daekhon ACK is move=False + empty target.
    row["amr_targetP"] = ""
    bridge._handle_command(cur, cfg, state, row)
    assert row["amr_move_complete"] is False
    assert any("amr_move_complete=?" in sql for sql, _ in cur.calls)


def test_docking_one_rejects_move_without_sending_departure_or_path(tmp_path):
    events = []
    sent = []

    def departure(_key):
        events.append("departure")
        return True, "DO2/DO5 off"

    def sender(_key, target):
        sent.append(target)
        return True, "ok", "SQL-2"

    bridge = SqlBridge(
        config_path=tmp_path / "seer-sql-bridge.json",
        state_provider=lambda _key: {},
        command_sender=sender,
        departure_sender=departure,
    )
    cfg = SqlBridgeConfig(
        server="localhost", database="DB_AMR", table="TB_AMR",
        robot_key="seer:1", robot_id="Lab2m",
    )
    cur = FakeCursor()
    row = {
        "amr_docking": 1,
        "amr_move": 1,
        "amr_move_complete": 0,
        "amr_targetP": "LM2",
    }
    docked = {
        "online": True, "driving": False, "status": "IDLE",
        "task_status": 4, "target_id": "", "current_position": "CP4",
        "emergency": "NONE", "order_id": "", "docking": True,
        "docking_actual": True, "charging": True,
    }
    bridge._handle_command(cur, cfg, docked, row)
    assert events == []
    assert sent == []
    assert row["amr_docking"] == 1
    # Strict ownership: rejected commands remain exactly as Daekhon wrote them.
    assert row["amr_move"] == 1
    assert row["amr_targetP"] == "LM2"
    assert bridge.status()["active"] == {}


def test_docking_zero_can_release_physical_dock_then_send_path(tmp_path):
    events = []
    sent = []

    def departure(_key):
        events.append("departure")
        return True, "DO2/DO5 off"

    def sender(_key, target):
        sent.append(target)
        return True, "ok", "SQL-2"

    bridge = SqlBridge(
        config_path=tmp_path / "seer-sql-bridge.json",
        state_provider=lambda _key: {},
        command_sender=sender,
        departure_sender=departure,
    )
    cfg = SqlBridgeConfig(
        server="localhost", database="DB_AMR", table="TB_AMR",
        robot_key="seer:1", robot_id="Lab2m",
    )
    cur = FakeCursor()
    row = {
        "amr_docking": 0,
        "amr_move": 1,
        "amr_move_complete": 0,
        "amr_targetP": "LM2",
    }
    docked = {
        "online": True, "driving": False, "status": "IDLE",
        "task_status": 4, "target_id": "", "current_position": "CP4",
        "emergency": "NONE", "order_id": "", "docking": True,
        "docking_actual": True, "charging": True,
    }
    bridge._handle_command(cur, cfg, docked, row)
    assert events == ["departure"]
    assert sent == []
    assert row["amr_docking"] == 0
    active = bridge.status()["active"]
    assert active["phase"] == "departing"

    released = dict(docked, docking=False, docking_actual=False, charging=False)
    bridge._handle_command(cur, cfg, released, row)
    assert sent == ["LM2"]
    assert row["amr_docking"] == 0
    active = bridge.status()["active"]
    assert active["phase"] == "moving"


def test_target_completion_waits_for_stop_then_releases_autocharge_after_daekhon_ack(tmp_path):
    sent = []
    releases = []
    holds = []

    def sender(_key, target):
        sent.append(target)
        return True, "ok", "SQL-3"

    def hold(_key):
        holds.append(True)
        return True, "hold"

    def release(_key):
        releases.append(True)
        return True, "release"

    bridge = SqlBridge(
        config_path=tmp_path / "seer-sql-bridge.json",
        state_provider=lambda _key: {},
        command_sender=sender,
        departure_sender=hold,
        release_sender=release,
    )
    cfg = SqlBridgeConfig(
        server="localhost", database="DB_AMR", table="TB_AMR",
        robot_key="seer:1", robot_id="Lab2m", poll_interval_sec=0.25,
    )
    cur = FakeCursor()
    row = {"amr_move": 1, "amr_move_complete": 0, "amr_targetP": "LM2"}
    idle = {
        "online": True, "driving": False, "status": "IDLE", "task_status": 0,
        "target_id": "", "current_position": "LM1", "emergency": "NONE", "order_id": "",
        "docking": False, "charging": False,
    }
    bridge._handle_command(cur, cfg, idle, row)
    assert holds == [True]
    assert sent == ["LM2"]

    # Reaching LM2 while still driving is NOT completion.
    at_target_moving = dict(
        idle, driving=True, status="DRIVING", task_status=2,
        target_id="LM2", current_position="LM2", order_id="SQL-3",
    )
    bridge._handle_command(cur, cfg, at_target_moving, row)
    bridge._handle_command(cur, cfg, at_target_moving, row)
    assert row["amr_move"] == 1
    assert row["amr_move_complete"] == 0

    # Completion is emitted only after the AMR is stopped/idle at LM2.
    stopped = dict(
        idle, driving=False, status="IDLE", task_status=4,
        target_id="LM2", current_position="LM2", order_id="SQL-3",
    )
    bridge._handle_command(cur, cfg, stopped, row)
    assert row["amr_move"] == 1
    assert row["amr_targetP"] == "LM2"
    assert row["amr_move_complete"] is True
    assert releases == []

    # Time does not lower complete. Daekhon must ACK by clearing its two fields.
    bridge._handle_command(cur, cfg, stopped, row)
    assert row["amr_move_complete"] is True
    row["amr_move"] = False
    row["amr_targetP"] = ""
    bridge._handle_command(cur, cfg, stopped, row)
    assert row["amr_move_complete"] is False
    # Release callback is deliberately deferred until after the DB commit.
    bridge._flush_release_after_commit(cfg)
    assert releases == [True]




def test_sql_charge_filter_blocks_adapter_restart_100_percent_spike(tmp_path):
    bridge = _bridge(tmp_path, lambda _key, _target: (True, "ok", "1"))

    assert bridge._filter_charge_for_sql(86.0, now=10.0) == 86.0
    # Adapter restart startup fallback must not reach TB_AMR.
    assert bridge._filter_charge_for_sql(100.0, now=10.5) == 86.0
    # Real telemetry returns immediately; pending 100% is discarded.
    assert bridge._filter_charge_for_sql(86.0, now=11.0) == 86.0


def test_sql_charge_filter_accepts_large_value_only_after_stable_confirmation(tmp_path):
    bridge = _bridge(tmp_path, lambda _key, _target: (True, "ok", "1"))

    assert bridge._filter_charge_for_sql(86.0, now=20.0) == 86.0
    assert bridge._filter_charge_for_sql(92.0, now=20.5) == 86.0
    assert bridge._filter_charge_for_sql(92.0, now=21.0) == 86.0
    assert bridge._filter_charge_for_sql(92.0, now=21.5) == 86.0
    # Two seconds of stable telemetry plus repeated samples accepts a genuine correction.
    assert bridge._filter_charge_for_sql(92.0, now=22.5) == 92.0
