#!/usr/bin/env python3
"""Check which cameras work (run on the Pi, system python3).

  python3 tools/camera_check.py            # list and test all cameras
  python3 tools/camera_check.py --save     # also save a snapshot per camera
"""

import argparse
import glob
import sys
import time

import _path  # noqa: F401
from h2wake_config import ROOT


def test_usb(index, save):
    import cv2

    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return False, "cannot open"
    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        frames, start, frame = 0, time.monotonic(), None
        while time.monotonic() - start < 2.0:
            ok, image = cap.read()
            if ok and image is not None:
                frames += 1
                frame = image
        if frame is None:
            return False, "opened but no frames (try another USB port / cable)"
        fps = frames / (time.monotonic() - start)
        note = ""
        if save:
            path = ROOT / f"camera_usb{index}.jpg"
            cv2.imwrite(str(path), frame)
            note = f", snapshot {path.name}"
        return True, f"{frame.shape[1]}x{frame.shape[0]} ~{fps:.0f} fps{note}"
    finally:
        cap.release()


def test_csi(save):
    try:
        from picamera2 import Picamera2
    except ImportError:
        return None, "python3-picamera2 not installed (only needed for CSI)"
    info = Picamera2.global_camera_info()
    if not info:
        return None, "no CSI camera detected"
    from camera import PiCamera

    cam = PiCamera(Picamera2, 640, 480)
    try:
        time.sleep(1.0)
        _, frame = cam.read()
        note = ""
        if save:
            import cv2
            path = ROOT / "camera_csi.jpg"
            cv2.imwrite(str(path), frame)
            note = f", snapshot {path.name}"
        return True, f"{info[0].get('Model', 'camera')} {frame.shape[1]}x{frame.shape[0]}{note}"
    finally:
        cam.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--save", action="store_true")
    args = parser.parse_args()
    ok_any = False

    ok, message = test_csi(args.save)
    print(f"[{'OK' if ok else '--' if ok is None else 'FAIL'}] CSI: {message}")
    ok_any |= bool(ok)

    nodes = sorted(glob.glob("/dev/video*"), key=lambda p: int(p[10:]) if p[10:].isdigit() else 99)
    if sys.platform == "linux" and not nodes:
        print("[--] USB: no /dev/video* devices")
    tried = set()
    for node in nodes:
        index = node[10:]
        if not index.isdigit() or int(index) > 9:
            continue
        index = int(index)
        tried.add(index)
        ok, message = test_usb(index, args.save)
        if ok:
            print(f"[OK] USB --camera {index}: {message}")
            ok_any = True
        else:
            print(f"[--] {node}: {message}")
    if sys.platform != "linux" and 0 not in tried:
        ok, message = test_usb(0, args.save)
        print(f"[{'OK' if ok else 'FAIL'}] USB --camera 0: {message}")
        ok_any |= ok
    print("Note: a USB webcam usually shows several /dev/video nodes; use the index marked OK.")
    return 0 if ok_any else 1


if __name__ == "__main__":
    sys.exit(main())
