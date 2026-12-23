"""Dual docking mode wiring smoke checks without physical hardware."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'src' / 'seer_client'

def test_webui_exposes_two_modes_and_still_has_existing_action():
    ui = (ROOT/'webui.py').read_text(encoding='utf-8')
    assert '<select name="dock_mode">' in ui
    assert 'value="classic" selected' in ui
    assert 'value="marker"' in ui
    assert 'value="seerCameraDock"' in ui

def test_adapter_forwards_mode_to_docking_runner():
    bridge = (ROOT/'bridge.py').read_text(encoding='utf-8')
    assert 'dock_mode=dock_mode,' in bridge
    assert 'dock_mode not in {"classic", "marker", "marker_charge_creep"}' in bridge

def test_safety_is_not_bypassed_for_marker():
    source = (ROOT/'docking_action.py').read_text(encoding='utf-8')
    assert 'safe_vehicle, safe_reason = _vehicle_safety(' in source
    assert 'safe_command = safety.filter(requested' in source
    assert 'hard_stop = bool(live and (not safe_vehicle or tag_timed_out or obstacle_stop))' in source
    assert 'narrow_enabled = bool(narrow_cfg.get("enabled", True)) and dock_mode != "marker"' in source
    assert 'if dock_mode == "marker" and blocked_since_mono is not None' in source

def test_legacy_default_is_classic():
    source = (ROOT/'docking_action.py').read_text(encoding='utf-8')
    assert 'dock_mode: str = "classic"' in source
    assert 'if live and dock_mode == "marker" else None' in source
