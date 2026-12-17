"""Settings for the Pi app: defaults < h2wake.conf < command-line options."""

from __future__ import annotations

import argparse
import configparser
from dataclasses import dataclass, fields
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG_FILE = ROOT / "h2wake.conf"


@dataclass
class Settings:
    camera: str = "auto"              # auto | csi | USB index (0, 1, ...)
    pico_port: str = ""               # e.g. /dev/serial0; empty = no servo tracking
    gpio: int | None = None           # BCM pin for the fan heartbeat; None = off
    ear_threshold: float = 0.20
    drowsy_time: float = 1.5
    inference_timeout: float = 3.0
    inference_start_timeout: float = 90.0
    camera_timeout: float = 2.0
    headless: bool = False
    model_path: str = "face_landmarker.task"
    allow_download: bool = True
    log_dir: str = "logs"
    log_level: str = "INFO"

    def model_file(self) -> Path:
        path = Path(self.model_path).expanduser()
        return path if path.is_absolute() else ROOT / path

    def log_path(self) -> Path:
        path = Path(self.log_dir).expanduser()
        return path if path.is_absolute() else ROOT / path


def _parse_bool(text: str) -> bool:
    value = text.strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off", ""):
        return False
    raise ValueError(f"not a boolean: {text!r}")


def _convert(name: str, raw: str):
    if name in ("ear_threshold", "drowsy_time", "inference_timeout",
                "inference_start_timeout", "camera_timeout"):
        return float(raw)
    if name == "gpio":
        raw = raw.strip()
        return None if raw in ("", "none", "off") else int(raw)
    if name in ("headless", "allow_download"):
        return _parse_bool(raw)
    return raw.strip()


def validate(settings: Settings) -> list[str]:
    problems = []
    camera = settings.camera
    if camera not in ("auto", "csi") and not camera.isdecimal():
        problems.append("camera must be auto, csi or a USB camera index (0, 1, ...)")
    if settings.gpio is not None and not 0 <= settings.gpio <= 27:
        problems.append("gpio must be a BCM number between 0 and 27")
    if settings.gpio in (14, 15):
        problems.append("gpio 14/15 are the UART pins; use 17 for the fan heartbeat")
    if not 0.05 <= settings.ear_threshold <= 0.5:
        problems.append("ear_threshold must be between 0.05 and 0.5")
    if not 0.2 <= settings.drowsy_time <= 10:
        problems.append("drowsy_time must be between 0.2 and 10 seconds")
    if not 0.5 <= settings.inference_timeout <= 30:
        problems.append("inference_timeout must be between 0.5 and 30 seconds")
    if not 5 <= settings.inference_start_timeout <= 600:
        problems.append("inference_start_timeout must be between 5 and 600 seconds")
    if not 0.5 <= settings.camera_timeout <= 30:
        problems.append("camera_timeout must be between 0.5 and 30 seconds")
    if settings.log_level.upper() not in ("DEBUG", "INFO", "WARNING", "ERROR"):
        problems.append("log_level must be DEBUG, INFO, WARNING or ERROR")
    return problems


def load_file(path: Path, settings: Settings) -> list[str]:
    parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
    try:
        with open(path, encoding="utf-8") as handle:
            parser.read_file(handle)
    except FileNotFoundError:
        return []
    problems = []
    known = {f.name for f in fields(Settings)}
    section = parser["h2wake"] if parser.has_section("h2wake") else {}
    for key, raw in section.items():
        name = key.replace("-", "_")
        if name not in known:
            problems.append(f"{path.name}: unknown setting '{key}'")
            continue
        try:
            setattr(settings, name, _convert(name, raw))
        except ValueError as error:
            problems.append(f"{path.name}: {key}: {error}")
    return problems


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="H2WAKE drowsiness monitor (Raspberry Pi 4B side)")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_FILE,
                        help="settings file (default: h2wake.conf next to main.py)")
    parser.add_argument("--camera", help="auto, csi, or a USB camera index")
    parser.add_argument("--gpio", type=int, metavar="BCM",
                        help="fan heartbeat output GPIO (BCM) to the Pico, normally 17")
    parser.add_argument("--pico-port", help="Pico H UART device (Pi 4B: /dev/serial0)")
    parser.add_argument("--ear-threshold", type=float, help="EAR below this = eye closed")
    parser.add_argument("--drowsy-time", type=float,
                        help="seconds with both eyes closed before DROWSY")
    parser.add_argument("--inference-timeout", type=float,
                        help="seconds to wait for one inference result")
    parser.add_argument("--headless", action="store_true", default=None,
                        help="no preview window (logs only)")
    parser.add_argument("--no-download", dest="allow_download", action="store_false",
                        default=None, help="never download the model at run time")
    parser.add_argument("--log-level", help="DEBUG, INFO, WARNING or ERROR")
    return parser


def load_settings(argv=None) -> tuple[Settings, list[str], argparse.ArgumentParser]:
    parser = build_parser()
    args = parser.parse_args(argv)
    settings = Settings()
    problems = load_file(args.config, settings)
    for f in fields(Settings):
        value = getattr(args, f.name, None)
        if value is not None:
            setattr(settings, f.name, value)
    settings.log_level = settings.log_level.upper()
    problems += validate(settings)
    return settings, problems, parser
