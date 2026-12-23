from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[2]
for source in ("amr-client-contract/src", "seer_client/src", "seer_client", "adaptor"):
    path = str(REPO_ROOT / source)
    if path not in sys.path:
        sys.path.insert(0, path)

import run_webui  # pyright: ignore[reportMissingImports]  # noqa: E402
from seer_client.fleet import (
    SeerRobotConfig,
    load_seer_fleet,
    merge_save_seer_fleet,
    save_seer_fleet,
)  # noqa: E402
from seer_client.webui import (
    DropInPaths,
    SeerFleetWebUiApplication,
    _render_seer_auto_charge_page,
)  # noqa: E402


def launch_args(**updates):
    values = dict(
        id="SEER-AMR-222",
        x=0.0,
        y=0.0,
        theta=0.0,
        battery=70.0,
        charging=False,
        seer_state_port=19204,
        seer_control_port=19205,
        seer_task_port=19206,
        seer_config_port=19207,
        seer_other_port=19210,
        seer_motor_names="",
        mqtt_host="127.0.0.1",
        mqtt_port=1883,
        no_auto_start=False,
        auto_charge=True,
        charge_cp="CP7",
        low_soc=70.0,
        high_soc=80.0,
        charge_do=2,
        docked_signal_do=5,
        charge_poll_interval=0.5,
        dock_confirm_count=3,
        charge_reconnect_delay=3.0,
    )
    values.update(updates)
    return SimpleNamespace(**values)


class DirectLaunchPersistenceTests(unittest.TestCase):
    def test_saved_auto_charge_values_restore_by_ip_and_keep_serial_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "robots.toml"
            saved = SeerRobotConfig(
                serial="SEER-IP-192-168-192-5",
                vehicle_ip="192.168.192.5",
                auto_charge_enabled=True,
                charge_cp="CP4",
                low_soc=90.0,
                high_soc=95.0,
                post_charge_push_distance_mm=3.2,
                post_push_enabled=True,
                post_push_distance_mm=20.0,
                post_push_speed_mps=0.02,
            )
            save_seer_fleet(manifest, (saved,))
            with patch.object(run_webui, "_runtime_fleet_path", return_value=manifest):
                robots = run_webui._restore_direct_robot_configs(
                    launch_args(), ("192.168.192.5",)
                )

        robot = robots[0]
        self.assertEqual(robot.serial, "SEER-IP-192-168-192-5")
        self.assertEqual(robot.charge_cp, "CP4")
        self.assertEqual(robot.low_soc, 90.0)
        self.assertEqual(robot.high_soc, 95.0)
        self.assertEqual(robot.post_charge_push_distance_mm, 3.2)
        self.assertTrue(robot.post_push_enabled)
        # MQTT remains launch-config authoritative rather than stale robot state.
        self.assertEqual(robot.mqtt_host, "127.0.0.1")
        self.assertEqual(robot.mqtt_port, 1883)

    def test_legacy_manifest_reuses_runtime_identity_but_not_defaulted_auto_charge(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "robots.toml"
            manifest.write_text(
                '\n'.join((
                    '[[robot]]',
                    'id = "SEER-IP-192-168-192-5"',
                    'vehicle_ip = "192.168.192.5"',
                    'simulator = false',
                    '',
                )),
                encoding="utf-8",
            )
            with patch.object(run_webui, "_runtime_fleet_path", return_value=manifest):
                robots = run_webui._restore_direct_robot_configs(
                    launch_args(auto_charge=True, charge_cp="CP7"),
                    ("192.168.192.5",),
                )

        robot = robots[0]
        self.assertEqual(robot.serial, "SEER-IP-192-168-192-5")
        self.assertTrue(robot.auto_charge_enabled)
        self.assertEqual(robot.charge_cp, "CP7")

    def test_persisting_subset_preserves_inactive_legacy_block_without_inventing_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "robots.toml"
            legacy_r2 = '\n'.join((
                '[[robot]]',
                'id = "R2"',
                'vehicle_ip = "10.0.0.2"',
                'simulator = false',
                '# keep this legacy row exactly as-is',
                '',
            ))
            manifest.write_text(
                '\n'.join((
                    '[[robot]]',
                    'id = "R1"',
                    'vehicle_ip = "10.0.0.1"',
                    'simulator = false',
                    '',
                    legacy_r2,
                )),
                encoding="utf-8",
            )
            active = SeerRobotConfig(
                serial="R1", vehicle_ip="10.0.0.1",
                auto_charge_enabled=True, charge_cp="CP7", low_soc=70.0, high_soc=80.0,
            )
            with patch.object(run_webui, "_runtime_fleet_path", return_value=manifest):
                run_webui._persist_direct_robot_manifest((active,))
            text = manifest.read_text(encoding="utf-8")
            loaded = {r.vehicle_ip: r for r in load_seer_fleet(manifest)}

        r2_text = text[text.index('[[robot]]', text.index('[[robot]]') + 1):]
        self.assertIn('# keep this legacy row exactly as-is', r2_text)
        self.assertNotIn('auto_charge_enabled', r2_text)
        # Loading a truly legacy row still supplies runtime defaults, but those
        # defaults were not written back as if the operator had chosen them.
        self.assertFalse(loaded["10.0.0.2"].auto_charge_enabled)

    def test_updating_one_robot_does_not_forget_other_saved_amrs(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "robots.toml"
            first = SeerRobotConfig(
                serial="R1", vehicle_ip="10.0.0.1",
                auto_charge_enabled=True, low_soc=90.0, high_soc=95.0,
            )
            second = SeerRobotConfig(
                serial="R2", vehicle_ip="10.0.0.2",
                auto_charge_enabled=True, charge_cp="CP9", low_soc=40.0, high_soc=80.0,
            )
            save_seer_fleet(manifest, (first, second))
            changed = SeerRobotConfig(
                serial="R1", vehicle_ip="10.0.0.1",
                auto_charge_enabled=True, charge_cp="CP4", low_soc=89.0, high_soc=95.0,
            )
            merge_save_seer_fleet(manifest, (changed,))
            loaded = load_seer_fleet(manifest)

        self.assertEqual([r.serial for r in loaded], ["R1", "R2"])
        self.assertEqual(loaded[0].charge_cp, "CP4")
        self.assertEqual(loaded[1].charge_cp, "CP9")

    def test_auto_charge_page_separates_post_push_setting_and_runtime_status(self):
        from web import render

        with tempfile.TemporaryDirectory() as directory, patch(
            "seer_client.dropin_control.reserve_local_ports", return_value=(45201,)
        ):
            root = Path(directory)
            robot = SeerRobotConfig(
                serial="R1", simulator=True, auto_start=False,
                auto_charge_enabled=True, charge_cp="CP4", low_soc=90.0, high_soc=95.0,
                post_charge_push_distance_mm=3.2,
                post_push_enabled=True, post_push_distance_mm=20.0, post_push_speed_mps=0.02,
            )
            app = SeerFleetWebUiApplication(
                robots=(robot,),
                username="seer",
                password="safe-fleet-secret-123",
                auto_start=False,
                runtime_root=root / "runtime",
                ipc_root=root / "ipc",
            )
            web = app.build_webui()
            try:
                html = _render_seer_auto_charge_page(web, render, {})
            finally:
                web._server.server_close()

        self.assertIn("자동충전 판단", html)
        self.assertIn("추가 전진 설정", html)
        self.assertIn("추가 전진 실행 상태", html)
        self.assertIn('data-ac-post-push-enabled>ON</span>', html)
        self.assertIn('name="post_charge_push_distance_mm"', html)
        self.assertIn('value="3.2"', html)

    def test_dropin_prepare_does_not_erase_existing_operator_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime" / "SEER-1"
            runtime.mkdir(parents=True)
            robots = root / "runtime" / "robots.toml"
            sentinel = '[[robot]]\nid = "SEER-1"\nvehicle_ip = "10.0.0.1"\nsimulator = false\nlow_soc = 90.0\nhigh_soc = 95.0\n'
            robots.write_text(sentinel, encoding="utf-8")
            paths = DropInPaths(
                runtime_dir=runtime,
                config_path=runtime / "config.toml",
                robots_path=robots,
                log_path=runtime / "adapter.log",
                ipc_root=root / "runtime" / "ipc",
                hcl_dir=root / "runtime",
                recipes_hcl_dir=runtime,
            )
            paths.prepare(
                serial="SEER-1",
                vehicle_ip="10.0.0.1",
                simulator=False,
                web_host="127.0.0.1",
                web_port=9010,
            )
            self.assertEqual(robots.read_text(encoding="utf-8"), sentinel)


if __name__ == "__main__":
    unittest.main()
