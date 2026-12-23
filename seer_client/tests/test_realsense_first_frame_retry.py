import unittest

from seer_docking.camera_source import _wait_for_realsense_frames


class FakePipeline:
    def __init__(self, failures):
        self.failures = failures
        self.calls = []

    def wait_for_frames(self, timeout_ms):
        self.calls.append(timeout_ms)
        if self.failures > 0:
            self.failures -= 1
            raise RuntimeError(f"Frame didn't arrive within {timeout_ms}")
        return object()


class FirstFrameRetryTests(unittest.TestCase):
    def test_startup_timeout_is_retried(self):
        pipeline = FakePipeline(1)
        result = _wait_for_realsense_frames(
            pipeline, timeout_ms=6000, attempts=2, retry_delay_s=0.0
        )
        self.assertIsNotNone(result)
        self.assertEqual(pipeline.calls, [6000, 6000])

    def test_non_timeout_runtime_error_is_not_retried(self):
        class BusyPipeline:
            def __init__(self):
                self.calls = 0
            def wait_for_frames(self, timeout_ms):
                self.calls += 1
                raise RuntimeError("Device is busy")

        pipeline = BusyPipeline()
        with self.assertRaisesRegex(RuntimeError, "Device is busy"):
            _wait_for_realsense_frames(
                pipeline, timeout_ms=6000, attempts=3, retry_delay_s=0.0
            )
        self.assertEqual(pipeline.calls, 1)


if __name__ == "__main__":
    unittest.main()
