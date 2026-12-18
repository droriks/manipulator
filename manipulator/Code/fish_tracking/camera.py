"""Open the C920 with the fixed manual settings, and record what it is actually using."""
import subprocess
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parent
CAMERA_INDEX = 2            # /dev/video2 on the dev machine; set_camera.sh uses the same device
DEVICE = f"/dev/video{CAMERA_INDEX}"


def open_camera():
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open {DEVICE}. Is the camera plugged in?")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FPS, 30)

    # OpenCV resets gain/exposure when it opens the device, so apply the
    # manual settings only after the stream is up.
    for _ in range(5):
        cap.read()
    subprocess.run(["bash", str(HERE / "set_camera.sh")], check=False)
    return cap


def save_camera_settings(cap, path):
    """Write the resolution/FPS and every v4l2 control's current value to a text file."""
    lines = [
        f"device: {DEVICE}",
        f"resolution: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}",
        f"fps: {cap.get(cv2.CAP_PROP_FPS)}",
        "",
        "v4l2-ctl --list-ctrls:",
    ]
    result = subprocess.run(["v4l2-ctl", "-d", DEVICE, "--list-ctrls"],
                            capture_output=True, text=True, check=False)
    lines.append(result.stdout.strip() or f"(v4l2-ctl failed: {result.stderr.strip()})")
    Path(path).write_text("\n".join(lines) + "\n")
