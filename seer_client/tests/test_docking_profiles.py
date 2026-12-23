from __future__ import annotations

import asyncio
import base64
import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

SEER_CLIENT_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = SEER_CLIENT_ROOT.parent
for source in (SEER_CLIENT_ROOT / "src", REPO_ROOT / "adaptor"):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

from seer_client.docking_profiles import (  # noqa: E402
    MODEL_UPLOAD_CHUNK_BYTES,
    docking_model_path,
    docking_profile_path,
    load_docking_profile,
    load_effective_docking_config,
    parse_seer_model_bytes,
    profile_from_base_config,
    profile_with_model_file,
    save_docking_model_file,
    save_docking_profile,
)
from seer_client.fleet import SeerRobotConfig  # noqa: E402
from seer_client.webui import SeerFleetWebUiApplication  # noqa: E402


BASE_CONFIG_PATH = SEER_CLIENT_ROOT / "config" / "docking.json"


def _profile_payload(base_cfg: dict, robot_ip: str, *, camera_y: float, width: float) -> dict:
    profile = profile_from_base_config(base_cfg, robot_ip=robot_ip)
    profile["camera_mount"]["xyz_m"][1] = camera_y
    profile["robot_model"]["chassis_width_m"] = width
    profile["robot_model"]["geometry_source"] = f"{robot_ip}.model"
    return profile


def _model_param(key: str, value, *, kind: str = "double") -> dict:
    field = {
        "double": "doubleValue",
        "uint32": "uint32Value",
        "string": "stringValue",
    }[kind]
    return {"key": key, "type": kind, field: value}


def _minimal_seer_model_bytes(
    *,
    model_name: str = "TEST-AMR",
    shape2chassis_x: float = 0.0,
    shape2chassis_y: float = 0.0,
    include_shape2chassis: bool = True,
    padding: int = 0,
) -> bytes:
    def motor(name: str, y: float) -> dict:
        return {
            "name": name,
            "isEnabled": True,
            "deviceParams": [
                {
                    "key": "basic",
                    "type": "arrayParam",
                    "arrayParam": {
                        "params": [
                            _model_param("x", 0.0),
                            _model_param("y", y),
                            _model_param("maxRPM", 3000, kind="uint32"),
                        ]
                    },
                },
                {
                    "key": "func",
                    "type": "comboParam",
                    "comboParam": {
                        "childKey": "walk",
                        "childParams": [
                            {
                                "key": "walk",
                                "params": [
                                    _model_param("wheelRadius", 0.075),
                                    _model_param("reductionRatio", 15.0),
                                ],
                            }
                        ],
                    },
                },
            ],
        }

    payload = {
        "model": model_name,
        "deviceTypes": [
            {
                "name": "chassis",
                "devices": [
                    {
                        "name": "chassis",
                        "isEnabled": True,
                        "deviceParams": [
                            {
                                "key": "basic",
                                "type": "arrayParam",
                                "arrayParam": {
                                    "params": (
                                        [_model_param("name", "TEST", kind="string")]
                                        + ([
                                            _model_param("shape2chassis_x", shape2chassis_x),
                                            _model_param("shape2chassis_y", shape2chassis_y),
                                            _model_param("shape2chassis_theta", 0.0),
                                        ] if include_shape2chassis else [])
                                    )
                                },
                            },
                            {
                                "key": "mode",
                                "type": "comboParam",
                                "comboParam": {
                                    "childKey": "differential",
                                    "childParams": [{"key": "differential", "params": [_model_param("wheelNum", 2, kind="uint32")]}],
                                },
                            },
                            {
                                "key": "shape",
                                "type": "comboParam",
                                "comboParam": {
                                    "childKey": "rectangle",
                                    "childParams": [
                                        {
                                            "key": "rectangle",
                                            "params": [
                                                _model_param("width", 0.593),
                                                _model_param("head", 0.4791),
                                                _model_param("tail", 0.4791),
                                            ],
                                        }
                                    ],
                                },
                            },
                        ],
                    }
                ],
            },
            {"name": "motor", "devices": [motor("Motor", 0.2345), motor("Motor1", -0.2345)]},
        ],
    }
    if padding:
        payload["padding"] = "x" * padding
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


class DockingProfileTests(unittest.TestCase):
    def setUp(self) -> None:
        self.base_cfg = json.loads(BASE_CONFIG_PATH.read_text(encoding="utf-8"))

    def test_profiles_are_isolated_by_runtime_and_robot_ip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            p102 = docking_profile_path(root / "SEER-IP-192-168-43-102")
            p103 = docking_profile_path(root / "SEER-IP-192-168-43-103")
            save_docking_profile(
                p102,
                _profile_payload(self.base_cfg, "192.168.43.102", camera_y=0.0123, width=0.601),
                expected_robot_ip="192.168.43.102",
                updated_by="seer",
            )
            save_docking_profile(
                p103,
                _profile_payload(self.base_cfg, "192.168.43.103", camera_y=-0.0085, width=0.593),
                expected_robot_ip="192.168.43.103",
                updated_by="seer",
            )

            cfg102, profile102 = load_effective_docking_config(
                self.base_cfg, robot_ip="192.168.43.102", profile_path=p102
            )
            cfg103, profile103 = load_effective_docking_config(
                self.base_cfg, robot_ip="192.168.43.103", profile_path=p103
            )
            self.assertIsNotNone(profile102)
            self.assertIsNotNone(profile103)
            self.assertAlmostEqual(cfg102["camera_mount"]["xyz_m"][1], 0.0123)
            self.assertAlmostEqual(cfg103["camera_mount"]["xyz_m"][1], -0.0085)
            self.assertAlmostEqual(cfg102["robot_model"]["chassis_width_m"], 0.601)
            self.assertAlmostEqual(cfg103["robot_model"]["chassis_width_m"], 0.593)

    def test_profile_robot_ip_mismatch_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = docking_profile_path(Path(tmp))
            save_docking_profile(
                path,
                _profile_payload(self.base_cfg, "192.168.43.102", camera_y=0.01, width=0.60),
                expected_robot_ip="192.168.43.102",
            )
            with self.assertRaisesRegex(ValueError, "robot_ip mismatch"):
                load_docking_profile(path, expected_robot_ip="192.168.43.103")

    def test_profile_save_never_persists_webui_password(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = docking_profile_path(Path(tmp))
            save_docking_profile(
                path,
                _profile_payload(self.base_cfg, "192.168.43.103", camera_y=0.0, width=0.593),
                expected_robot_ip="192.168.43.103",
                updated_by="seer",
            )
            text = path.read_text(encoding="utf-8")
            self.assertNotIn("password", text.lower())
            self.assertNotIn("safe-fleet-secret-123", text)

    def test_seer_model_parser_extracts_rotation_center_and_drive_geometry(self) -> None:
        raw = _minimal_seer_model_bytes(
            model_name="OFFSET-AMR",
            shape2chassis_x=0.05,
            shape2chassis_y=-0.01,
        )
        model = parse_seer_model_bytes(raw, source_name="offset.model")
        self.assertEqual(model["name"], "OFFSET-AMR")
        self.assertAlmostEqual(model["rotation_center_x_m"], -0.05)
        self.assertAlmostEqual(model["rotation_center_y_m"], 0.01)
        self.assertAlmostEqual(model["chassis_head_m"], 0.5291)
        self.assertAlmostEqual(model["chassis_tail_m"], 0.4291)
        self.assertAlmostEqual(model["chassis_width_m"], 0.593)
        self.assertAlmostEqual(model["wheel_radius_m"], 0.075)
        self.assertAlmostEqual(model["track_width_m"], 0.469)
        self.assertAlmostEqual(model["reduction_ratio"], 15.0)
        self.assertEqual(model["motor_max_rpm"], 3000)
        self.assertEqual(model["model_file_name"], "offset.model")
        self.assertEqual(len(model["model_file_sha256"]), 64)

    def test_seer_model_parser_accepts_legacy_model_without_shape2chassis(self) -> None:
        raw = _minimal_seer_model_bytes(
            model_name="LEGACY-AMR",
            include_shape2chassis=False,
        )
        model = parse_seer_model_bytes(raw, source_name="legacy.model")
        self.assertEqual(model["name"], "LEGACY-AMR")
        self.assertAlmostEqual(model["rotation_center_x_m"], 0.0)
        self.assertAlmostEqual(model["rotation_center_y_m"], 0.0)
        self.assertAlmostEqual(model["chassis_head_m"], 0.4791)
        self.assertAlmostEqual(model["chassis_tail_m"], 0.4791)
        self.assertAlmostEqual(model["chassis_width_m"], 0.593)
        self.assertAlmostEqual(model["track_width_m"], 0.469)

    def test_seer_model_parser_rejects_partial_shape2chassis(self) -> None:
        payload = json.loads(_minimal_seer_model_bytes().decode("utf-8"))
        chassis = next(dt for dt in payload["deviceTypes"] if dt["name"] == "chassis")["devices"][0]
        basic = next(dp for dp in chassis["deviceParams"] if dp["key"] == "basic")["arrayParam"]["params"]
        basic[:] = [p for p in basic if p.get("key") != "shape2chassis_theta"]
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        with self.assertRaisesRegex(ValueError, "partial shape2chassis transform"):
            parse_seer_model_bytes(raw, source_name="partial.model")

    def test_per_amr_final_wall_distance_defaults_and_overrides_visual_servo(self) -> None:
        profile = profile_from_base_config(self.base_cfg, robot_ip="192.168.43.103")
        self.assertAlmostEqual(profile["docking_limits"]["final_base_wall_distance_m"], 0.72)
        profile["docking_limits"]["final_base_wall_distance_m"] = 0.68
        with tempfile.TemporaryDirectory() as tmp:
            profile_path = docking_profile_path(Path(tmp))
            save_docking_profile(
                profile_path,
                profile,
                expected_robot_ip="192.168.43.103",
            )
            cfg, loaded = load_effective_docking_config(
                self.base_cfg,
                robot_ip="192.168.43.103",
                profile_path=profile_path,
            )
            self.assertIsNotNone(loaded)
            self.assertAlmostEqual(cfg["visual_servo"]["final_base_wall_distance_m"], 0.68)

    def test_effective_config_reloads_uploaded_model_and_rejects_tamper(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp)
            profile_path = docking_profile_path(runtime)
            model_path = docking_model_path(runtime)
            raw = _minimal_seer_model_bytes(model_name="IP103-MODEL")
            parsed = parse_seer_model_bytes(raw, source_name="ip103.model")
            profile = profile_from_base_config(self.base_cfg, robot_ip="192.168.43.103")
            profile["robot_model"].update(parsed)
            save_docking_model_file(model_path, raw)
            save_docking_profile(
                profile_path,
                profile,
                expected_robot_ip="192.168.43.103",
            )
            cfg, loaded = load_effective_docking_config(
                self.base_cfg,
                robot_ip="192.168.43.103",
                profile_path=profile_path,
            )
            self.assertIsNotNone(loaded)
            self.assertEqual(cfg["robot_model"]["name"], "IP103-MODEL")
            model_path.write_bytes(raw + b" ")
            with self.assertRaisesRegex(ValueError, "size does not match"):
                load_effective_docking_config(
                    self.base_cfg,
                    robot_ip="192.168.43.103",
                    profile_path=profile_path,
                )

    def test_camera_docking_loads_profile_from_selected_robot_runtime(self) -> None:
        from types import SimpleNamespace
        from seer_client.docking_action import run_camera_docking

        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp)
            status_path = runtime / "seer-docking-status.json"
            preview_path = runtime / "seer-docking-preview.jpg"
            vehicle = SimpleNamespace(robot_ip="192.168.43.103")
            with mock.patch(
                "seer_client.docking_action._runtime_paths",
                return_value=(status_path, preview_path),
            ), mock.patch(
                "seer_client.docking_action.load_effective_docking_config",
                side_effect=RuntimeError("profile-hook"),
            ) as load_profile:
                with self.assertRaisesRegex(RuntimeError, "profile-hook"):
                    asyncio.run(
                        run_camera_docking(
                            vehicle,
                            live=False,
                            config_path=BASE_CONFIG_PATH,
                        )
                    )
            self.assertEqual(load_profile.call_args.kwargs["robot_ip"], "192.168.43.103")
            self.assertEqual(
                load_profile.call_args.kwargs["profile_path"],
                docking_profile_path(runtime),
            )


class DockingProfileWebUiTests(unittest.TestCase):
    def _build_app(self, root: Path):
        robots = (
            SeerRobotConfig(
                serial="SEER-IP-192-168-43-102",
                simulator=False,
                vehicle_ip="192.168.43.102",
                auto_start=False,
            ),
            SeerRobotConfig(
                serial="SEER-IP-192-168-43-103",
                simulator=False,
                vehicle_ip="192.168.43.103",
                auto_start=False,
            ),
        )
        patcher = mock.patch(
            "seer_client.dropin_control.reserve_local_ports",
            return_value=(44102, 44103),
        )
        patcher.start()
        self.addCleanup(patcher.stop)
        app = SeerFleetWebUiApplication(
            robots=robots,
            username="seer",
            password="safe-fleet-secret-123",
            auto_start=False,
            runtime_root=root / "runtime",
            ipc_root=root / "ipc",
        )
        return app, app.build_webui()

    @staticmethod
    def _form(password: str) -> dict[str, str]:
        return {
            "robot": "seer:SEER-IP-192-168-43-103",
            "reauth_password": password,
            "model_name": "SBA-400EU-UNIT103",
            "geometry_source": "unit103.model",
            "chassis_head_m": "0.4791",
            "chassis_tail_m": "0.4791",
            "chassis_width_m": "0.5940",
            "rotation_center_x_m": "0.0000",
            "rotation_center_y_m": "0.0000",
            "wheel_radius_m": "0.075",
            "track_width_m": "0.469",
            "reduction_ratio": "15.0",
            "motor_max_rpm": "3000",
            "camera_serial": "CAM-103",
            "camera_x_m": "0.3762",
            "camera_y_m": "-0.0045",
            "camera_z_m": "0.6210",
            "camera_roll_deg": "0.10",
            "camera_pitch_deg": "-0.20",
            "camera_yaw_deg": "0.30",
        }

    def test_webui_requires_same_login_password_and_saves_only_selected_ip(self) -> None:
        class Handler:
            path = "/seer/docking/profile"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _redirect(self, target):
                self.response = (302, target)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                wrong = Handler()
                web._dispatch_post(wrong, self._form("wrong-secret-123"))
                self.assertEqual(wrong.response[0], 302)
                self.assertIn("err=", wrong.response[1])
                self.assertFalse(docking_profile_path(app.members[1].paths.runtime_dir).exists())

                ok = Handler()
                web._dispatch_post(ok, self._form("safe-fleet-secret-123"))
                self.assertEqual(ok.response[0], 302)
                self.assertIn("msg=", ok.response[1])
                p103 = docking_profile_path(app.members[1].paths.runtime_dir)
                p102 = docking_profile_path(app.members[0].paths.runtime_dir)
                self.assertTrue(p103.is_file())
                self.assertFalse(p102.exists())
                saved = json.loads(p103.read_text(encoding="utf-8"))
                self.assertEqual(saved["robot_ip"], "192.168.43.103")
                self.assertEqual(saved["robot_model"]["name"], "SBA-400EU-UNIT103")
                self.assertEqual(saved["camera"]["serial"], "CAM-103")
                self.assertAlmostEqual(saved["camera_mount"]["xyz_m"][1], -0.0045)
                self.assertNotIn("password", p103.read_text(encoding="utf-8").lower())
            finally:
                web._server.server_close()

    def test_camera_calibration_wizard_status_and_start_are_ip_local(self) -> None:
        class GetHandler:
            path = "/seer/docking/calibration/status.json?robot=seer%3ASEER-IP-192-168-43-103"
            response = None
            def _query(self):
                return {"robot": "seer:SEER-IP-192-168-43-103"}
            def _json(self, status, payload):
                self.response = (status, payload)

        class PostHandler:
            path = "/seer/docking/calibration"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                get = GetHandler()
                web._dispatch_get(get)
                self.assertEqual(get.response[0], 200)
                self.assertEqual(get.response[1]["state"]["status"], "idle")
                self.assertEqual(get.response[1]["state"]["targets_m"], [0.7, 1.0, 1.5])

                post = PostHandler()
                web._dispatch_post(post, {
                    "robot": "seer:SEER-IP-192-168-43-103",
                    "csrf_token": web._csrf,
                    "calibration_action": "start",
                })
                self.assertEqual(post.response[0], 200, post.response)
                self.assertTrue(post.response[1]["ok"])
                self.assertEqual(post.response[1]["state"]["step_index"], 0)
                self.assertIn("1단계", post.response[1]["state"]["message"])
                state_path = app.members[1].paths.runtime_dir / "seer-camera-calibration.json"
                other_path = app.members[0].paths.runtime_dir / "seer-camera-calibration.json"
                self.assertTrue(state_path.is_file())
                self.assertFalse(other_path.exists())
                self.assertNotIn("safe-fleet-secret-123", state_path.read_text(encoding="utf-8"))
            finally:
                web._server.server_close()

    def test_camera_calibration_manual_jog_is_preview_only_and_ip_local(self) -> None:
        class Handler:
            path = "/seer/docking/calibration/manual"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        class CalibHandler(Handler):
            path = "/seer/docking/calibration"

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                key = "seer:SEER-IP-192-168-43-103"
                start = CalibHandler()
                web._dispatch_post(start, {
                    "robot": key,
                    "csrf_token": web._csrf,
                    "calibration_action": "start",
                })
                self.assertEqual(start.response[0], 200)
                runtime = app.members[1].paths.runtime_dir
                (runtime / "seer-docking-status.json").write_text(
                    json.dumps({
                        "schema": 1,
                        "status": "running",
                        "run_mode": "PREVIEW",
                        "phase": "PREVIEW",
                        "updated_at": 9999999999.0,
                    }),
                    encoding="utf-8",
                )
                captured = []
                def fake_post_manual(handler, selected_key, manual_form):
                    captured.append((selected_key, dict(manual_form)))
                    handler._json(200, {"delivered": True, "text": "ok"})
                web._post_manual = fake_post_manual

                jog = Handler()
                web._dispatch_post(jog, {
                    "robot": key,
                    "csrf_token": web._csrf,
                    "direction": "forward",
                    "armed": "on",
                    "linear_mps": "0.02",
                    "angular_deg_s": "2",
                })
                self.assertEqual(jog.response[0], 200, jog.response)
                self.assertEqual(captured[-1][0], key)
                self.assertEqual(captured[-1][1]["action_type"], "manualDrive")
                self.assertAlmostEqual(float(captured[-1][1]["trans"]), 0.02)
                self.assertAlmostEqual(float(captured[-1][1]["rot"]), 0.0)
                self.assertFalse((app.members[0].paths.runtime_dir / "seer-camera-calibration.json").exists())

                (runtime / "seer-docking-status.json").write_text(
                    json.dumps({
                        "schema": 1,
                        "status": "running",
                        "run_mode": "LIVE",
                        "phase": "STRAIGHT_APPROACH",
                        "updated_at": 9999999999.0,
                    }),
                    encoding="utf-8",
                )
                rejected = Handler()
                web._dispatch_post(rejected, {
                    "robot": key,
                    "csrf_token": web._csrf,
                    "direction": "forward",
                    "armed": "on",
                    "linear_mps": "0.02",
                    "angular_deg_s": "2",
                })
                self.assertEqual(rejected.response[0], 409)
                self.assertIn("LIVE", rejected.response[1]["error"])
            finally:
                web._server.server_close()

    def test_camera_calibration_backup_restore_is_ip_bound(self) -> None:
        class GetHandler:
            path = "/seer/docking/calibration/backup.json?robot=seer%3ASEER-IP-192-168-43-103"
            response = None
            def _query(self):
                return {"robot": "seer:SEER-IP-192-168-43-103"}
            def _json(self, status, payload):
                self.response = (status, payload)

        class PostHandler:
            path = "/seer/docking/calibration"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                key103 = "seer:SEER-IP-192-168-43-103"
                profile_path = docking_profile_path(app.members[1].paths.runtime_dir)
                original = _profile_payload(
                    json.loads(BASE_CONFIG_PATH.read_text(encoding="utf-8")),
                    "192.168.43.103",
                    camera_y=-0.0123,
                    width=0.593,
                )
                original["camera"]["serial"] = "CAM-103"
                original["camera_mount"]["xyz_m"] = [0.3762, -0.0123, 0.621]
                original["camera_mount"]["rpy_deg"] = [0.1, -0.2, 0.3]
                save_docking_profile(profile_path, original, expected_robot_ip="192.168.43.103")

                get = GetHandler()
                web._dispatch_get(get)
                self.assertEqual(get.response[0], 200, get.response)
                backup = get.response[1]["backup"]
                self.assertEqual(backup["kind"], "seer-camera-calibration-backup")
                self.assertEqual(backup["robot_ip"], "192.168.43.103")
                self.assertAlmostEqual(backup["camera_mount"]["xyz_m"][1], -0.0123)
                self.assertNotIn("safe-fleet-secret-123", json.dumps(backup))

                changed = dict(original)
                changed["camera_mount"] = {"xyz_m": [0.3, 0.04, 0.55], "rpy_deg": [1.0, 2.0, 3.0]}
                save_docking_profile(profile_path, changed, expected_robot_ip="192.168.43.103")

                restore = PostHandler()
                web._dispatch_post(restore, {
                    "robot": key103,
                    "csrf_token": web._csrf,
                    "calibration_action": "restore",
                    "reauth_password": "safe-fleet-secret-123",
                    "backup_json": json.dumps(backup),
                })
                self.assertEqual(restore.response[0], 200, restore.response)
                saved = load_docking_profile(profile_path, expected_robot_ip="192.168.43.103")
                self.assertAlmostEqual(saved["camera_mount"]["xyz_m"][0], 0.3762)
                self.assertAlmostEqual(saved["camera_mount"]["xyz_m"][1], -0.0123)
                self.assertEqual(restore.response[1]["state"]["status"], "saved")

                mismatch = PostHandler()
                web._dispatch_post(mismatch, {
                    "robot": "seer:SEER-IP-192-168-43-102",
                    "csrf_token": web._csrf,
                    "calibration_action": "restore",
                    "reauth_password": "safe-fleet-secret-123",
                    "backup_json": json.dumps(backup),
                })
                self.assertEqual(mismatch.response[0], 409)
                self.assertIn("선택한 AMR용이 아닙니다", mismatch.response[1]["error"])
                self.assertFalse(docking_profile_path(app.members[0].paths.runtime_dir).exists())
            finally:
                web._server.server_close()

    def test_camera_calibration_backup_embeds_exact_model_and_mount(self) -> None:
        class GetHandler:
            path = "/seer/docking/calibration/backup.json?robot=seer%3ASEER-IP-192-168-43-103"
            response = None
            def _query(self):
                return {"robot": "seer:SEER-IP-192-168-43-103"}
            def _json(self, status, payload):
                self.response = (status, payload)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                runtime = app.members[1].paths.runtime_dir
                raw_model = _minimal_seer_model_bytes(model_name="BACKUP-MODEL", padding=4096)
                parsed_model = parse_seer_model_bytes(raw_model, source_name="BACKUP-MODEL.model")
                profile = profile_from_base_config(
                    json.loads(BASE_CONFIG_PATH.read_text(encoding="utf-8")),
                    robot_ip="192.168.43.103",
                )
                profile["robot_model"].update(parsed_model)
                profile["camera"] = {"serial": "CAM-BACKUP-103"}
                profile["camera_mount"] = {
                    "xyz_m": [0.3762, -0.0123, 0.621],
                    "rpy_deg": [0.1, -0.2, 0.3],
                }
                save_docking_model_file(docking_model_path(runtime), raw_model)
                save_docking_profile(
                    docking_profile_path(runtime),
                    profile,
                    expected_robot_ip="192.168.43.103",
                )

                get = GetHandler()
                web._dispatch_get(get)
                self.assertEqual(get.response[0], 200, get.response)
                backup = get.response[1]["backup"]
                self.assertEqual(backup["schema"], 2)
                self.assertEqual(backup["robot_ip"], "192.168.43.103")
                self.assertEqual(backup["camera"]["serial"], "CAM-BACKUP-103")
                self.assertEqual(backup["camera_mount"]["xyz_m"], [0.3762, -0.0123, 0.621])
                self.assertEqual(backup["camera_mount"]["rpy_deg"], [0.1, -0.2, 0.3])
                self.assertEqual(backup["robot_model"]["name"], "BACKUP-MODEL")
                model_file = backup["model_file"]
                self.assertTrue(model_file["embedded"])
                self.assertEqual(model_file["name"], "BACKUP-MODEL.model")
                self.assertEqual(model_file["sha256"], parsed_model["model_file_sha256"])
                padded = model_file["data_b64url"] + "=" * ((4 - len(model_file["data_b64url"]) % 4) % 4)
                self.assertEqual(base64.urlsafe_b64decode(padded.encode("ascii")), raw_model)
                self.assertNotIn("safe-fleet-secret-123", json.dumps(backup))
            finally:
                web._server.server_close()

    def test_camera_backup_restore_ui_chunks_embedded_model_before_restore_metadata(self) -> None:
        source = (SEER_CLIENT_ROOT / "src" / "seer_client" / "webui.py").read_text(encoding="utf-8")
        self.assertIn("uploadBackupModel(parsed,pw)", source)
        self.assertIn('fetch("/seer/docking/model-upload"', source)
        self.assertIn("backupRestoreMeta(parsed)", source)
        self.assertIn("MAX_BACKUP_BYTES", source)
        self.assertIn("정확한 .model 원본 데이터", source)

    def test_profile_update_is_blocked_while_docking_is_running(self) -> None:
        class Handler:
            path = "/seer/docking/profile"
            headers = {}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _redirect(self, target):
                self.response = (302, target)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                status_path = app.members[1].paths.runtime_dir / "seer-docking-status.json"
                status_path.write_text(
                    json.dumps({
                        "schema": 1,
                        "status": "running",
                        "phase": "CENTERLINE_DRIVE",
                        "updated_at": 9999999999.0,
                    }),
                    encoding="utf-8",
                )
                handler = Handler()
                web._dispatch_post(handler, self._form("safe-fleet-secret-123"))
                self.assertEqual(handler.response[0], 302)
                self.assertIn("err=", handler.response[1])
                self.assertFalse(docking_profile_path(app.members[1].paths.runtime_dir).exists())
            finally:
                web._server.server_close()

    def test_webui_model_upload_reauths_chunks_and_persists_ip_local_model(self) -> None:
        class Handler:
            path = "/seer/docking/model-upload"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                raw = _minimal_seer_model_bytes(model_name="UPLOADED-103", padding=30000)
                total = (len(raw) + MODEL_UPLOAD_CHUNK_BYTES - 1) // MODEL_UPLOAD_CHUNK_BYTES
                self.assertGreater(total, 1)
                upload_id = "0123456789abcdef0123456789abcdef"
                for index in range(total):
                    chunk = raw[index * MODEL_UPLOAD_CHUNK_BYTES:(index + 1) * MODEL_UPLOAD_CHUNK_BYTES]
                    form = {
                        "robot": "seer:SEER-IP-192-168-43-103",
                        "reauth_password": "safe-fleet-secret-123",
                        "upload_id": upload_id,
                        "chunk_index": str(index),
                        "chunk_total": str(total),
                        "file_size": str(len(raw)),
                        "original_name": "unit103.model",
                        "chunk_b64": base64.urlsafe_b64encode(chunk).decode("ascii").rstrip("="),
                    }
                    if index == total - 1:
                        form.update({
                            "camera_serial": "CAM-103-UPLOAD",
                            "camera_x_m": "0.3762",
                            "camera_y_m": "-0.0045",
                            "camera_z_m": "0.6210",
                            "camera_roll_deg": "0.10",
                            "camera_pitch_deg": "-0.20",
                            "camera_yaw_deg": "0.30",
                        })
                    handler = Handler()
                    web._dispatch_post(handler, form)
                    self.assertEqual(handler.response[0], 200, handler.response)
                    self.assertTrue(handler.response[1]["ok"])
                p103 = docking_profile_path(app.members[1].paths.runtime_dir)
                m103 = docking_model_path(app.members[1].paths.runtime_dir)
                p102 = docking_profile_path(app.members[0].paths.runtime_dir)
                m102 = docking_model_path(app.members[0].paths.runtime_dir)
                self.assertTrue(p103.is_file())
                self.assertTrue(m103.is_file())
                self.assertEqual(m103.read_bytes(), raw)
                self.assertFalse(p102.exists())
                self.assertFalse(m102.exists())
                saved = json.loads(p103.read_text(encoding="utf-8"))
                self.assertEqual(saved["robot_ip"], "192.168.43.103")
                self.assertEqual(saved["robot_model"]["name"], "UPLOADED-103")
                self.assertEqual(saved["robot_model"]["model_file_name"], "unit103.model")
                self.assertEqual(saved["camera"]["serial"], "CAM-103-UPLOAD")
                self.assertNotIn("safe-fleet-secret-123", p103.read_text(encoding="utf-8"))
                self.assertNotIn("safe-fleet-secret-123", m103.read_text(encoding="utf-8"))
            finally:
                web._server.server_close()

    def test_webui_model_replacement_reloads_new_model_and_invalidates_old_axis(self) -> None:
        class Handler:
            path = "/seer/docking/model-upload"
            headers = {"Authorization": "Basic c2VlcjpzYWZlLWZsZWV0LXNlY3JldC0xMjM="}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        def upload(web, raw: bytes, name: str, upload_id: str):
            total = (len(raw) + MODEL_UPLOAD_CHUNK_BYTES - 1) // MODEL_UPLOAD_CHUNK_BYTES
            last = None
            for index in range(total):
                chunk = raw[index * MODEL_UPLOAD_CHUNK_BYTES:(index + 1) * MODEL_UPLOAD_CHUNK_BYTES]
                form = {
                    "robot": "seer:SEER-IP-192-168-43-103",
                    "reauth_password": "safe-fleet-secret-123",
                    "upload_id": upload_id,
                    "chunk_index": str(index),
                    "chunk_total": str(total),
                    "file_size": str(len(raw)),
                    "original_name": name,
                    "chunk_b64": base64.urlsafe_b64encode(chunk).decode("ascii").rstrip("="),
                }
                if index == total - 1:
                    form.update({
                        "camera_serial": "CAM-103-UPLOAD",
                        "camera_x_m": "0.3762",
                        "camera_y_m": "-0.0045",
                        "camera_z_m": "0.6210",
                        "camera_roll_deg": "0.10",
                        "camera_pitch_deg": "-0.20",
                        "camera_yaw_deg": "0.30",
                        "final_base_wall_distance_m": "0.72",
                    })
                h = Handler()
                web._dispatch_post(h, form)
                self.assertEqual(h.response[0], 200, h.response)
                self.assertTrue(h.response[1]["ok"], h.response)
                last = h.response[1]
            return last

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                runtime = app.members[1].paths.runtime_dir
                raw_a = _minimal_seer_model_bytes(model_name="MODEL-A", shape2chassis_x=0.0)
                raw_b = _minimal_seer_model_bytes(model_name="MODEL-B", shape2chassis_x=0.035)
                first = upload(web, raw_a, "model-a.model", "11111111111111111111111111111111")
                self.assertTrue(first["runtime_reloaded"])
                self.assertEqual(first["model"]["name"], "MODEL-A")
                axis_lock = runtime / "seer-docking-world-axis-lock.json"
                axis_lock.write_text('{"schema":1}', encoding="utf-8")
                second = upload(web, raw_b, "model-b.model", "22222222222222222222222222222222")
                self.assertTrue(second["runtime_reloaded"])
                self.assertEqual(second["model"]["name"], "MODEL-B")
                self.assertEqual(second["model"]["model_file_name"], "model-b.model")
                self.assertAlmostEqual(second["model"]["rotation_center_x_m"], -0.035)
                self.assertFalse(axis_lock.exists())
                self.assertEqual(docking_model_path(runtime).read_bytes(), raw_b)
                saved = load_docking_profile(docking_profile_path(runtime), expected_robot_ip="192.168.43.103")
                self.assertIsNotNone(saved)
                effective = profile_with_model_file(saved, profile_path=docking_profile_path(runtime))
                self.assertEqual(effective["robot_model"]["name"], "MODEL-B")
                self.assertAlmostEqual(effective["robot_model"]["rotation_center_x_m"], -0.035)
            finally:
                web._server.server_close()

    def test_webui_model_upload_rejects_wrong_reauth_before_writing(self) -> None:
        class Handler:
            path = "/seer/docking/model-upload"
            headers = {}
            client_address = ("127.0.0.1", 12345)
            response = None
            def _json(self, status, payload):
                self.response = (status, payload)

        with tempfile.TemporaryDirectory() as tmp:
            app, web = self._build_app(Path(tmp))
            try:
                raw = _minimal_seer_model_bytes()
                handler = Handler()
                web._dispatch_post(handler, {
                    "robot": "seer:SEER-IP-192-168-43-103",
                    "reauth_password": "wrong-secret-123",
                    "upload_id": "0123456789abcdef0123456789abcdef",
                    "chunk_index": "0",
                    "chunk_total": "1",
                    "file_size": str(len(raw)),
                    "original_name": "unit103.model",
                    "chunk_b64": base64.urlsafe_b64encode(raw).decode("ascii").rstrip("="),
                })
                self.assertEqual(handler.response[0], 403)
                self.assertFalse(docking_model_path(app.members[1].paths.runtime_dir).exists())
                self.assertFalse(docking_profile_path(app.members[1].paths.runtime_dir).exists())
            finally:
                web._server.server_close()

    def test_camera_calibration_inline_script_is_browser_syntax_valid(self) -> None:
        class Handler:
            path = "/camera?robot=seer%3ASEER-IP-192-168-43-103"
            response = None
            def _query(self):
                return {"robot": "seer:SEER-IP-192-168-43-103"}
            def _html(self, status, body):
                self.response = (status, body)

        with tempfile.TemporaryDirectory() as tmp:
            _app, web = self._build_app(Path(tmp))
            try:
                handler = Handler()
                web._dispatch_get(handler)
                self.assertEqual(handler.response[0], 200)
                body = handler.response[1]
                scripts = [chunk for chunk in re.findall(r"<script>(.*?)</script>", body, re.S) if "calib-start" in chunk]
                self.assertEqual(len(scripts), 1)
                script = scripts[0]
                self.assertIn('startBtn.addEventListener("click"', script)
                self.assertNotIn('class="muted"', script)
                self.assertNotIn('[name=""+n+""]', script)
                node = shutil.which("node")
                if node:
                    js_path = Path(tmp) / "camera-calibration-inline.js"
                    js_path.write_text(script, encoding="utf-8")
                    result = subprocess.run([node, "--check", str(js_path)], capture_output=True, text=True, timeout=10)
                    self.assertEqual(result.returncode, 0, result.stderr)
            finally:
                web._server.server_close()

    def test_camera_page_contains_reauth_field_but_not_login_password(self) -> None:
        class Handler:
            path = "/camera?robot=seer%3ASEER-IP-192-168-43-103"
            response = None
            def _query(self):
                return {"robot": "seer:SEER-IP-192-168-43-103"}
            def _html(self, status, body):
                self.response = (status, body)

        with tempfile.TemporaryDirectory() as tmp:
            _app, web = self._build_app(Path(tmp))
            try:
                handler = Handler()
                web._dispatch_get(handler)
                self.assertEqual(handler.response[0], 200)
                body = handler.response[1]
                self.assertIn('name="reauth_password"', body)
                self.assertIn('name="camera_x_m"', body)
                self.assertIn('name="rotation_center_x_m"', body)
                self.assertIn('id="seer-docking-model-file"', body)
                self.assertIn('id="seer-docking-model-preview"', body)
                self.assertIn('/seer/docking/model-upload', body)
                self.assertNotIn('Camera Extrinsic Calibration Wizard', body)
                self.assertNotIn('현재 위치 측정', body)
                self.assertNotIn('캘리브레이션 위치 미세조정', body)
                self.assertNotIn('AMR별 캘리브레이션 백업 / 복원', body)
                self.assertIn('id="dock-pose-canvas"', body)
                self.assertIn('AMR 추종 / Top View', body)
                self.assertIn('id="camera-advanced-settings"', body)
                self.assertIn('seer-fold-badge', body)
                self.assertIn('▶ 접힘 · 클릭하여 펼치기', body)
                self.assertIn('▼ 열림 · 클릭하여 접기', body)
                self.assertLess(body.index('id="camera-advanced-settings"'), body.index('id="seer-docking-model-file"'))
                self.assertIn("192.168.43.103", body)
                self.assertIn(
                    'href="/adapter/seer:SEER-IP-192-168-43-103/actions"', body
                )
                self.assertIn(
                    'href="/recipe-builder?robot=seer:SEER-IP-192-168-43-103"', body
                )
                self.assertNotIn('href="/actions"', body)
                self.assertNotIn("safe-fleet-secret-123", body)
            finally:
                web._server.server_close()


if __name__ == "__main__":
    unittest.main()
