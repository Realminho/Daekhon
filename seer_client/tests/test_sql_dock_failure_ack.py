from dataclasses import replace

import pytest

from seer_client.sql_bridge import SqlBridge, SqlBridgeConfig
from test_sql_bridge_tb_amr import FakeCursor


def setup(tmp_path, sent):
    cfg = SqlBridgeConfig.from_mapping(dict(server="local", robot_key="seer:1"))
    bridge = SqlBridge(
        config_path=tmp_path / "sql.json",
        state_provider=lambda key: {},
        command_sender=lambda key, target: (sent.append(target) or True, "ok", "path-1"),
        dock_sender=lambda key: (sent.append("DOCK") or True, "ok", "dock-1"),
        dock_cancel_sender=lambda key: (sent.append("STOP") or True, "ok", "stop-1"),
    )
    bridge._config = cfg
    state = dict(online=True, driving=False, status="IDLE", task_status=0,
                 emergency="NONE", current_position="LM6")
    row = dict(amr_docking=False, amr_move=True, amr_moving=False,
               amr_move_complete=False, amr_targetP="Dock")
    return bridge, cfg, state, row, FakeCursor()


@pytest.mark.parametrize("action_status", ["FAILED", "FINISHED"])
def test_accepted_dock_failure_requires_sql_reset_and_survives_restart(tmp_path, monkeypatch, action_status):
    import seer_client.sql_bridge as module

    wall_clock = [1000.]
    monkeypatch.setattr(module.time, "time", lambda: wall_clock[0])
    sent = []
    bridge, cfg, state, row, cursor = setup(tmp_path, sent)
    bridge._handle_command(cursor, cfg, state, row)
    state["instant_action_states"] = [dict(actionId="dock-1", actionStatus=action_status,
                                          actionResult="NEAR_TARGET_NO_ROOM_FOR_CONFLICT")]
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_moving"] is False and row["amr_move_complete"] is False
    assert bridge.status()["failed_dock_command"]["reason"] == "DOCK_FAILED"
    assert row["amr_move"] is True and row["amr_targetP"] == "Dock"
    assert not any("amr_move=" in sql or "amr_targetP=" in sql for sql, _ in cursor.calls)

    wall_clock[0] += 300
    state.update(instant_action_states=[], current_position="LM1")
    row["amr_targetP"] = "DOCK"
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK"]

    bridge, cfg, _, _, _ = setup(tmp_path, sent)
    bridge._handle_command(cursor, cfg, state, row)
    row["amr_move"] = False
    bridge._handle_command(cursor, cfg, state, row)
    row["amr_move"] = True
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK"]
    row.update(amr_move=False, amr_targetP="")
    bridge._handle_command(cursor, cfg, state, row)
    assert not bridge.status()["failed_dock_command"]
    row.update(amr_move=True, amr_targetP="Dock")
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK", "DOCK"]


def test_dock_timeout_waits_for_stop_without_reissuing(tmp_path, monkeypatch):
    import seer_client.sql_bridge as module

    wall_clock = [1000.]
    monkeypatch.setattr(module.time, "time", lambda: wall_clock[0])
    sent = []
    bridge, cfg, state, row, cursor = setup(tmp_path, sent)
    cfg = replace(cfg, command_timeout_sec=10.)
    bridge._handle_command(cursor, cfg, state, row)
    wall_clock[0] += 11.
    bridge._handle_command(cursor, cfg, state, row)
    assert bridge.status()["active"]["phase"] == "canceling_dock"
    assert bridge.status()["failed_dock_command"]["reason"] == "DOCK_TIMEOUT"
    state["instant_action_states"] = [dict(actionId="stop-1", actionStatus="FINISHED")]
    bridge._handle_command(cursor, cfg, state, row)
    wall_clock[0] += 30.
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK", "STOP"]
    assert not bridge.status()["active"] and not row["amr_move_complete"]


def test_failed_sql_follower_cannot_join_another_auto_dock(tmp_path):
    sent = []
    bridge, cfg, state, row, cursor = setup(tmp_path, sent)
    state["dock_coordination"] = dict(source="AUTO_CHARGE", session="auto-1", state="RUNNING")
    bridge._handle_command(cursor, cfg, state, row)
    state["dock_coordination"].update(state="FAILED", message="camera wait timeout")
    bridge._handle_command(cursor, cfg, state, row)
    assert bridge.status()["failed_dock_command"]["reason"] == "AUTO_DOCK_FAILED"

    state["dock_coordination"].update(session="auto-2", state="RUNNING")
    bridge._handle_command(cursor, cfg, state, row)
    assert not bridge.status()["auto_dock_sync"]["sql_requested"]
    state["dock_coordination"].update(state="SUCCESS", result="dock_charge 완료: charging=true 확인")
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_move_complete"] is False and sent == []

    row["amr_targetP"] = "LM2"
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["LM2"]


@pytest.mark.parametrize("dock_before_arrival", [False, True])
def test_failed_dock_allows_target_only_lm5_then_new_dock(tmp_path, dock_before_arrival):
    sent = []
    bridge, cfg, state, row, cursor = setup(tmp_path, sent)
    bridge._handle_command(cursor, cfg, state, row)
    state["instant_action_states"] = [
        dict(actionId="dock-1", actionStatus="FAILED", actionResult="alignment failed")
    ]
    bridge._handle_command(cursor, cfg, state, row)
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK"]

    row["amr_targetP"] = "LM5"
    state["instant_action_states"] = []
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK", "LM5"]
    if dock_before_arrival:
        row["amr_targetP"] = "Dock"
        bridge._handle_command(cursor, cfg, dict(state, driving=True, task_status=2), row)
        assert sent == ["DOCK", "LM5"]

    state["current_position"] = "LM5"
    bridge._handle_command(cursor, cfg, state, row)
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_move_complete"] is (not dock_before_arrival)
    assert bridge.status()["failed_dock_command"]["completed_move_target"] == "LM5"

    # A process restart must preserve the previously confirmed replacement.
    bridge, cfg, _, _, _ = setup(tmp_path, sent)
    row.update(amr_targetP=" DOCK ", amr_docking=True)
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_move_complete"] is (not dock_before_arrival) and sent == ["DOCK", "LM5"]
    row["amr_docking"] = False
    if not dock_before_arrival:
        bridge._handle_command(cursor, cfg, state, row)
        assert row["amr_move_complete"] is False and sent == ["DOCK", "LM5"]
    bridge._handle_command(cursor, cfg, state, row)
    bridge._handle_command(cursor, cfg, state, row)
    assert sent == ["DOCK", "LM5", "DOCK"]
    assert row["amr_move"] is True and row["amr_targetP"] == " DOCK "
    assert row["amr_moving"] is True and not row["amr_move_complete"]
    assert not bridge.status()["failed_dock_command"]
    assert not any("amr_move=" in sql or "amr_targetP=" in sql for sql, _ in cursor.calls)


def test_new_dock_after_move_can_join_automatic_docking(tmp_path):
    sent = []
    bridge, cfg, state, row, cursor = setup(tmp_path, sent)
    bridge._record_failed_dock(cfg, "DOCK_FAILED", "first Dock failed")
    state["current_position"] = row["amr_targetP"] = "LM5"
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_move_complete"] is True

    row["amr_targetP"] = "Dock"
    state["dock_coordination"] = dict(source="AUTO_CHARGE", session="auto-1", state="RUNNING")
    bridge._handle_command(cursor, cfg, state, row)
    assert bridge.status()["auto_dock_sync"]["sql_requested"]
    assert not bridge.status()["failed_dock_command"]
    state["dock_coordination"].update(state="SUCCESS", result="dock_charge 완료: charging=true 확인")
    bridge._handle_command(cursor, cfg, state, row)
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_move_complete"] is True and sent == []
