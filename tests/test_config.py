"""Settings: defaults, h2wake.conf, command line, validation."""

import tempfile
import unittest
from pathlib import Path

from h2wake_config import Settings, load_settings, validate

ROOT = Path(__file__).resolve().parent.parent


class ConfigTest(unittest.TestCase):
    def write(self, text):
        handle = tempfile.NamedTemporaryFile("w", suffix=".conf", delete=False)
        handle.write(text)
        handle.close()
        self.addCleanup(Path(handle.name).unlink)
        return handle.name

    def test_defaults_without_file(self):
        settings, problems, _ = load_settings(["--config", "/nonexistent.conf"])
        self.assertEqual(problems, [])
        self.assertEqual(settings.ear_threshold, 0.20)
        self.assertEqual(settings.drowsy_time, 1.5)
        self.assertIsNone(settings.gpio)

    def test_file_then_cli(self):
        path = self.write("[h2wake]\ncamera = 1\ngpio = 17\near_threshold = 0.18  # note\n"
                          "drowsy_time = 2\nheadless = yes\n")
        settings, problems, _ = load_settings(["--config", path, "--drowsy-time", "1.0"])
        self.assertEqual(problems, [])
        self.assertEqual(settings.camera, "1")
        self.assertEqual(settings.gpio, 17)
        self.assertEqual(settings.ear_threshold, 0.18)
        self.assertEqual(settings.drowsy_time, 1.0)   # CLI wins
        self.assertTrue(settings.headless)

    def test_empty_gpio_means_off(self):
        path = self.write("[h2wake]\ngpio =\npico_port =\n")
        settings, problems, _ = load_settings(["--config", path])
        self.assertEqual(problems, [])
        self.assertIsNone(settings.gpio)
        self.assertEqual(settings.pico_port, "")

    def test_problems_reported(self):
        path = self.write("[h2wake]\near_threshold = abc\nunknown_key = 1\n")
        _, problems, _ = load_settings(["--config", path, "--gpio", "14", "--camera", "usb"])
        text = " ".join(problems)
        self.assertIn("ear_threshold", text)
        self.assertIn("unknown setting", text)
        self.assertIn("UART pins", text)
        self.assertIn("camera must be", text)

    def test_ranges(self):
        self.assertTrue(validate(Settings(ear_threshold=0.9)))
        self.assertTrue(validate(Settings(drowsy_time=0)))
        self.assertTrue(validate(Settings(gpio=40)))
        self.assertEqual(validate(Settings()), [])

    def test_example_file_is_valid(self):
        settings, problems, _ = load_settings(["--config", str(ROOT / "h2wake.conf.example")])
        self.assertEqual(problems, [])
        self.assertEqual(settings.pico_port, "/dev/serial0")
        self.assertEqual(settings.gpio, 17)


if __name__ == "__main__":
    unittest.main()
