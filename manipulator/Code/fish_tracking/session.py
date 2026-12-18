"""Create session and run folders under data/sessions/.

    python session.py new                      # today's session, e.g. 2026-12-17
    python session.py new 2026-12-17_setup2    # second setup on the same day
    python session.py new --copy-calibration-from 2026-12-16   # camera hasn't moved
    python session.py run                      # next runNN in the latest session

Layout of one session:
    <session>/notes.md
    <session>/calibration/   targets.png, homography.npy, colors.json, camera_settings.txt
    <session>/background/    empty_tank.png, empty_tank.mp4
    <session>/runs/runNN/    raw.mp4, overlay.mp4, silhouette.mp4, track.csv, meta.json
"""
import argparse
import datetime
import json
import shutil
import sys
from pathlib import Path

SESSIONS = Path(__file__).resolve().parent / "data" / "sessions"

NOTES_TEMPLATE = """# Session {name}

- Camera height above water (mm):
- Camera position / angle:
- Lighting (room lights, lamps, daylight?):
- Water level (mm):
- Calibration: {calibration}
- Anything unusual:
"""

META_TEMPLATE = {
    "recorded": None,            # filled in when the run folder is made
    "gait": {
        "period_s": None,
        "height_center_mm": None, "height_amplitude_mm": None,
        "psi_amplitude_deg": None, "theta_amplitude_deg": None,
        "roll_center_deg": None, "roll_amplitude_deg": None,
        "launch_command": "",
    },
    "battery_voltage_v": None,
    "notes": "",
}


def latest_session():
    """Most recent session folder (names sort by date), or None."""
    sessions = sorted(p for p in SESSIONS.glob("*") if p.is_dir()) if SESSIONS.exists() else []
    return sessions[-1] if sessions else None


def new_session(name=None, copy_calibration_from=None):
    name = name or datetime.date.today().isoformat()
    root = SESSIONS / name
    if root.exists():
        sys.exit(f"{root} already exists")

    for sub in ("calibration", "background", "runs"):
        (root / sub).mkdir(parents=True)

    calibration = "made fresh this session"
    if copy_calibration_from:
        src = SESSIONS / copy_calibration_from / "calibration"
        if not src.is_dir():
            shutil.rmtree(root)
            sys.exit(f"No calibration folder at {src}")
        shutil.copytree(src, root / "calibration", dirs_exist_ok=True)
        calibration = f"copied from {copy_calibration_from} (camera not moved)"

    (root / "notes.md").write_text(NOTES_TEMPLATE.format(name=name, calibration=calibration))
    print(f"Created {root}")
    print("Next: fill in notes.md, then record a fresh background with capture_background.py")
    return root


def new_run(session=None):
    root = SESSIONS / session if session else latest_session()
    if root is None or not root.is_dir():
        sys.exit("No session found; run 'python session.py new' first")
    runs = root / "runs"
    runs.mkdir(exist_ok=True)
    n = 1 + max((int(p.name[3:]) for p in runs.glob("run[0-9][0-9]*") if p.name[3:].isdigit()),
                default=0)
    run = runs / f"run{n:02d}"
    run.mkdir()
    meta = json.loads(json.dumps(META_TEMPLATE))
    meta["recorded"] = datetime.datetime.now().isoformat(timespec="seconds")
    (run / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"Created {run}  (fill in meta.json)")
    return run


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_new = sub.add_parser("new", help="create a session folder")
    p_new.add_argument("name", nargs="?", help="default: today's date (YYYY-MM-DD)")
    p_new.add_argument("--copy-calibration-from", metavar="SESSION")
    p_run = sub.add_parser("run", help="create the next run folder")
    p_run.add_argument("--session", help="default: the latest session")
    args = parser.parse_args()

    if args.cmd == "new":
        new_session(args.name, args.copy_calibration_from)
    else:
        new_run(args.session)


if __name__ == "__main__":
    main()
