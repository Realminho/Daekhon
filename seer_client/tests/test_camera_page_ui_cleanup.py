from __future__ import annotations

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
WEBUI = ROOT / "seer_client" / "src" / "seer_client" / "webui.py"


class CameraPageUiCleanupTests(unittest.TestCase):
    def test_camera_page_keeps_model_and_direct_mount_inputs_inside_advanced_settings(self) -> None:
        source = WEBUI.read_text(encoding="utf-8")
        body_start = source.index("            body = (", source.index('"Camera Docking"'))
        body_end = source.index("            status_url =", body_start)
        body = source[body_start:body_end]
        advanced = body.index('id="camera-advanced-settings"')
        profile_insert = body.index("f'{profile_form}'")
        self.assertLess(advanced, profile_insert)
        self.assertNotIn("f'{profile_form}'", body[:advanced])
        self.assertIn("고급 설정", body)
        self.assertIn("AMR 모델 / Camera serial / XYZ·RPY 직접 설정", body)

    def test_camera_page_has_no_one_shot_stage_buttons_or_runtime_number_fields(self) -> None:
        source = WEBUI.read_text(encoding="utf-8")
        self.assertNotIn("stage_forms = (", source)
        self.assertNotIn("① 회전중심 맞추기", source)
        self.assertNotIn("② 각도 맞추기 · 1°/s", source)
        self.assertNotIn("③ 그대로 직진 · IMU/SEER hold", source)
        self.assertNotIn("미리보기 최대시간(초)", source)
        self.assertNotIn("LIVE 최대시간(초)", source)
        self.assertGreaterEqual(source.count('name="max_runtime_s" value="300"'), 2)

    def test_large_status_table_is_collapsed_by_default(self) -> None:
        source = WEBUI.read_text(encoding="utf-8")
        self.assertIn('id="camera-docking-diagnostics"', source)
        self.assertIn("상세 도킹 진단", source)
        self.assertIn("필요할 때 열기", source)

    def test_model_file_control_still_exists_in_profile_form(self) -> None:
        source = WEBUI.read_text(encoding="utf-8")
        self.assertIn('id="seer-docking-model-file"', source)
        self.assertIn('accept=".model"', source)
        self.assertNotIn('accept=".model,application/json"', source)
        self.assertIn("SEER 모델 파일 (.model)", source)


if __name__ == "__main__":
    unittest.main()
