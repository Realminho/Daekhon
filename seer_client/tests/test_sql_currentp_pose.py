import json
from types import SimpleNamespace

from seer_client.map_view import MAP_CACHE_SCHEMA, resolve_map_current_point_name


def _write_map(tmp_path):
    path = tmp_path / "map.json"
    path.write_text(json.dumps({
        "schema": MAP_CACHE_SCHEMA,
        "advanced_points": [
            {"name": "LM1", "x": 0.482, "y": 0.337},
            {"name": "LM2", "x": 1.922, "y": 0.337},
            {"name": "LM3", "x": 3.100, "y": 0.337},
        ],
    }), encoding="utf-8")
    return path


def test_direct_pose_overrides_stale_controller_station(tmp_path):
    path = _write_map(tmp_path)
    snapshot = SimpleNamespace(last_node_id="LM1", station="", x=482.0, y=337.0)
    assert resolve_map_current_point_name(
        path, snapshot, position_unit="mm",
        controller_status={"current_station": "LM1", "x": 1922.0, "y": 337.0},
        previous_point="LM1",
    ) == "LM2"


def test_point_latches_between_named_points_then_advances(tmp_path):
    path = _write_map(tmp_path)
    snapshot = SimpleNamespace(last_node_id="LM1", station="", x=482.0, y=337.0)
    current = "LM1"
    sequence = []
    for x in (482.0, 1200.0, 1922.0, 2500.0, 3100.0):
        current = resolve_map_current_point_name(
            path, snapshot, position_unit="mm",
            controller_status={"current_station": "LM1", "x": x, "y": 337.0},
            previous_point=current,
            capture_radius_m=0.55,
        )
        sequence.append(current)
    assert sequence == ["LM1", "LM1", "LM2", "LM2", "LM3"]


def test_nearest_point_seeds_when_no_previous_value(tmp_path):
    path = _write_map(tmp_path)
    snapshot = SimpleNamespace(last_node_id="", station="", x=1922.0, y=337.0)
    assert resolve_map_current_point_name(
        path, snapshot, position_unit="mm", controller_status={}
    ) == "LM2"
