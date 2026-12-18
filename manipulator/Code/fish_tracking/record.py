"""Record one run of the tail into the next runs/runNN folder of a session.

    python record.py --period-s 2 --psi-amplitude-deg 15 --battery-v 7.9
    python record.py --like run03 --battery-v 7.8      # same gait as run03
    python record.py --seconds 30                      # stops by itself 30 s after m

A preview opens first. SPACE starts recording; q in the preview quits without making a run folder.
Press m the moment the fish is in the water, ready, and has just started swimming: the run starts
there and everything recorded before it is thrown away. Pressed again, m restarts the run from
that moment. SPACE (or q) stops. Without an m, the whole recording is kept.
Keys only reach the script while its window has focus, so click it after typing elsewhere. Gait values are optional: anything not given
stays null in meta.json, to fill in by hand.

Writes into <session>/runs/runNN/:
    raw.mp4               camera frames from m to the stop, exactly as captured (not lens-corrected)
    frames.csv            frame number, seconds since m (frame 0): the true timing, since the
                          camera's real rate can differ from the 30 fps written in raw.mp4
    meta.json             gait, battery, notes, frame count and measured fps
    camera_settings.txt   every v4l2 control as it was during this run
"""
import argparse
import datetime
import json
import queue
import sys
import threading
import time

import cv2

from camera import open_camera, save_camera_settings
from session import SESSIONS, latest_session, new_run

# meta.json gait field -> command-line flag
GAIT_FLAGS = ["period_s", "height_center_mm", "height_amplitude_mm", "psi_amplitude_deg",
              "theta_amplitude_deg", "roll_center_deg", "roll_amplitude_deg"]
PREVIEW = (960, 540)


def gait_from_args(args, root):
    gait = {}
    if args.like:
        src = root / "runs" / args.like / "meta.json"
        if not src.exists():
            sys.exit(f"No {src}")
        gait = json.loads(src.read_text())["gait"]
    for key in GAIT_FLAGS:
        value = getattr(args, key)
        if value is not None:
            gait[key] = value
    if args.launch_command is not None:
        gait["launch_command"] = args.launch_command
    return gait


def writer_thread(path, fps, size, frames, done):
    """Write queued frames to path. A ("restart", new_path) item closes the current file, deletes
    it, and carries on into new_path; None finishes."""
    open_file = lambda p: cv2.VideoWriter(str(p), cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
    writer = open_file(path)
    while True:
        item = frames.get()
        if item is None:
            break
        if isinstance(item, tuple):
            writer.release()
            path.unlink(missing_ok=True)
            path = item[1]
            writer = open_file(path)
            continue
        writer.write(item)
    writer.release()
    done.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", help="default: the latest session")
    parser.add_argument("--seconds", type=float, help="stop after this long (default: SPACE stops)")
    parser.add_argument("--like", metavar="RUN", help="copy the gait from this run, e.g. run03")
    for key in GAIT_FLAGS:
        parser.add_argument("--" + key.replace("_", "-"), type=float, dest=key)
    parser.add_argument("--launch-command", help="the ros2 launch line used for the gait")
    parser.add_argument("--battery-v", type=float, help="battery voltage before the run")
    parser.add_argument("--notes", default="")
    args = parser.parse_args()

    root = SESSIONS / args.session if args.session else latest_session()
    if root is None or not root.is_dir():
        sys.exit("No session found; run 'python session.py new' first")
    if not (root / "calibration" / "homography.npy").exists():
        print(f"Warning: {root.name} has no scale calibration yet (calibrate_scale.py)")
    if not (root / "background" / "empty_tank.png").exists():
        print(f"Warning: {root.name} has no background yet (capture_background.py)")
    gait = gait_from_args(args, root)

    cap = open_camera()
    print(f"Session {root.name}. SPACE starts recording, q quits.")
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from camera")
        view = cv2.resize(frame, PREVIEW)
        cv2.putText(view, "SPACE: record   q: quit", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (0, 255, 0), 2)
        cv2.imshow("record", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            cap.release()
            cv2.destroyAllWindows()
            sys.exit("Quit without recording")
        if key == ord(' '):
            break

    run = new_run(root.name)
    save_camera_settings(cap, run / "camera_settings.txt")
    h, w = frame.shape[:2]
    nominal_fps = cap.get(cv2.CAP_PROP_FPS) or 30
    # Encode on another thread so a slow write never stalls reading the camera (which would
    # drop frames); the queue holds about 2 s of frames.
    preroll, raw = run / "preroll.mp4", run / "raw.mp4"
    frames, done = queue.Queue(maxsize=60), threading.Event()
    threading.Thread(target=writer_thread, daemon=True,
                     args=(preroll, nominal_fps, (w, h), frames, done)).start()

    # Until m, frames go to preroll.mp4; m deletes it and starts raw.mp4 with the next frame.
    stamps = []
    began = time.monotonic()
    start = None            # time of the m press, None before it
    restart = False
    stopped_by = "camera stopped"
    while True:
        ok, frame = cap.read()
        now = time.monotonic()
        if not ok:
            break
        if restart:
            frames.put(("restart", raw))
            start, stamps, restart = now, [], False
        stamps.append(now - (start if start is not None else began))
        frames.put(frame)
        view = cv2.resize(frame, PREVIEW)
        cv2.circle(view, (30, 30), 10, (0, 0, 255), -1)
        if start is None:
            text = f"REC {run.name} pre-roll {now - began:5.1f} s   m: fish swimming"
        else:
            text = f"REC {run.name} RUN {now - start:5.1f} s   m: restart   SPACE/q: stop"
        cv2.putText(view, text, (50, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        cv2.imshow("record", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('m'):
            restart = True
            print("Run starts now" if start is None else "Run restarted")
        if key in (ord(' '), ord('q')):
            stopped_by = "key"
            break
        if args.seconds is not None and start is not None and now - start >= args.seconds:
            stopped_by = "time limit"
            break

    cap.release()
    cv2.destroyAllWindows()
    print("Finishing the video file...")
    frames.put(None)
    done.wait()
    preroll_s = round((start if start is not None else now) - began, 3)
    if start is None:
        stamps = [t - stamps[0] for t in stamps]
        preroll.rename(raw)
        print("No m pressed: kept the whole recording, from SPACE on")

    n = len(stamps)
    duration = stamps[-1] if n > 1 else 0.0
    fps = (n - 1) / duration if duration > 0 else None
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    long_gaps = sum(g > 1.5 / nominal_fps for g in gaps)
    with open(run / "frames.csv", "w") as f:
        f.write("frame,t_s\n")
        f.writelines(f"{i},{t:.4f}\n" for i, t in enumerate(stamps))

    meta_path = run / "meta.json"
    meta = json.loads(meta_path.read_text())
    meta["gait"].update(gait)
    meta.update({
        "battery_voltage_v": args.battery_v,
        "notes": args.notes,
        "video": {"frames": n, "duration_s": round(duration, 3),
                  "fps_measured": round(fps, 3) if fps else None,
                  "fps_in_file": nominal_fps, "frame_gaps_over_1.5x": long_gaps,
                  "resolution": [w, h], "stopped_by": stopped_by,
                  "started_by": "m" if start is not None else "SPACE (no m)",
                  "preroll_discarded_s": preroll_s if start is not None else 0.0,
                  "ended": datetime.datetime.now().isoformat(timespec="seconds")},
    })
    meta_path.write_text(json.dumps(meta, indent=2) + "\n")

    print(f"Recorded {n} frames in {duration:.1f} s"
          + (f" ({fps:.2f} fps measured)" if fps else ""))
    if long_gaps:
        print(f"Warning: {long_gaps} gaps longer than 1.5 frames; frames.csv has the real times")
    missing = [k for k in GAIT_FLAGS if meta["gait"].get(k) is None]
    if missing or args.battery_v is None:
        print(f"Fill in by hand in {meta_path.relative_to(SESSIONS)}: "
              + ", ".join(missing + (["battery_voltage_v"] if args.battery_v is None else [])))
    print(f"Wrote {run.relative_to(SESSIONS)}/: raw.mp4, frames.csv, meta.json, "
          "camera_settings.txt")


if __name__ == "__main__":
    main()
