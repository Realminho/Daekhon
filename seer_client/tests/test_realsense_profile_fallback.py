import unittest

from seer_docking.camera_source import _select_realsense_rgbd_profile


class Stream:
    depth = "depth"
    color = "color"


class Format:
    z16 = "z16"
    bgr8 = "bgr8"
    rgb8 = "rgb8"


class CameraInfo:
    usb_type_descriptor = "usb_type_descriptor"


class Rs:
    stream = Stream()
    format = Format()
    camera_info = CameraInfo()


class Profile:
    def __init__(self, stream_type, fmt, width, height, fps):
        self._stream_type = stream_type
        self._fmt = fmt
        self._width = width
        self._height = height
        self._fps = fps

    def as_video_stream_profile(self):
        return self

    def width(self):
        return self._width

    def height(self):
        return self._height

    def fps(self):
        return self._fps

    def stream_type(self):
        return self._stream_type

    def format(self):
        return self._fmt


class Sensor:
    def __init__(self, profiles):
        self._profiles = profiles

    def get_stream_profiles(self):
        return list(self._profiles)


class Device:
    def __init__(self, usb_type="2.1"):
        self.usb_type = usb_type
        self.profiles = [
            Profile(Stream.depth, Format.z16, 640, 480, 15),
            Profile(Stream.color, Format.bgr8, 640, 480, 15),
            Profile(Stream.depth, Format.z16, 640, 480, 30),
            Profile(Stream.color, Format.rgb8, 640, 480, 30),
        ]

    def query_sensors(self):
        return [Sensor(self.profiles)]

    def get_info(self, key):
        if key == CameraInfo.usb_type_descriptor:
            return self.usb_type
        return ""


class RealSenseProfileFallbackTests(unittest.TestCase):
    def test_usb2_falls_back_to_640x480_15(self):
        selected = _select_realsense_rgbd_profile(
            Device("2.1"),
            Rs(),
            {"width": 1280, "height": 720, "fps": 30},
            allow_fallback=True,
        )
        self.assertEqual(selected["width"], 640)
        self.assertEqual(selected["height"], 480)
        self.assertEqual(selected["fps"], 15)
        self.assertEqual(selected["color_format"], "bgr8")
        self.assertTrue(selected["fallback"])

    def test_exact_profile_wins_when_present(self):
        dev = Device("3.2")
        dev.profiles += [
            Profile(Stream.depth, Format.z16, 1280, 720, 30),
            Profile(Stream.color, Format.bgr8, 1280, 720, 30),
        ]
        selected = _select_realsense_rgbd_profile(
            dev,
            Rs(),
            {"width": 1280, "height": 720, "fps": 30},
            allow_fallback=True,
        )
        self.assertEqual((selected["width"], selected["height"], selected["fps"]), (1280, 720, 30))
        self.assertFalse(selected["fallback"])


if __name__ == "__main__":
    unittest.main()
