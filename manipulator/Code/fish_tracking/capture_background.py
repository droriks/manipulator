"""Record the empty tank into a session's background/ folder.

    python capture_background.py                    # latest session, 5 s
    python capture_background.py --seconds 10 --session 2026-12-17

Shows a preview first: line the camera up, then press SPACE to start recording (q quits).
Writes:
    background/empty_tank.mp4        raw footage
    background/empty_tank.png        per-pixel average of every recorded frame
    calibration/camera_settings.txt  resolution, FPS and all v4l2 control values in use
"""
import argparse
import sys
import time

import cv2
import numpy as np

from camera import open_camera, save_camera_settings
from session import SESSIONS, latest_session


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", help="default: the latest session")
    parser.add_argument("--seconds", type=float, default=5.0)
    args = parser.parse_args()

    root = SESSIONS / args.session if args.session else latest_session()
    if root is None or not root.is_dir():
        sys.exit("No session found; run 'python session.py new' first")
    bg = root / "background"
    bg.mkdir(exist_ok=True)
    (root / "calibration").mkdir(exist_ok=True)
    video_path, image_path = bg / "empty_tank.mp4", bg / "empty_tank.png"
    if video_path.exists() or image_path.exists():
        if input(f"{bg} already has a background. Overwrite? [y/N] ").strip().lower() != "y":
            sys.exit("Nothing written")

    cap = open_camera()
    print(f"Session: {root.name}. Press SPACE to record {args.seconds:g} s, q to quit.")
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from camera")
        cv2.imshow("background preview", cv2.resize(frame, (960, 540)))
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            cap.release()
            cv2.destroyAllWindows()
            sys.exit("Quit without recording")
        if key == ord(' '):
            break

    # Record the settings now, while the stream is running with them applied.
    save_camera_settings(cap, root / "calibration" / "camera_settings.txt")

    h, w = frame.shape[:2]
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h))
    total = np.zeros((h, w, 3), np.float64)
    count = 0
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        ok, frame = cap.read()
        if not ok:
            break
        writer.write(frame)
        total += frame
        count += 1
        cv2.imshow("background preview", cv2.resize(frame, (960, 540)))
        cv2.waitKey(1)

    writer.release()
    cap.release()
    cv2.destroyAllWindows()
    if count == 0:
        sys.exit("No frames recorded")
    cv2.imwrite(str(image_path), np.round(total / count).astype(np.uint8))
    print(f"Recorded {count} frames ({count / args.seconds:.1f} fps actual)")
    print(f"Wrote {video_path}\n      {image_path}\n      {root / 'calibration' / 'camera_settings.txt'}")


if __name__ == "__main__":
    main()
