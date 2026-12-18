"""One-time lens (barrel distortion) calibration of the C920 from a checkerboard video.

Hold the checkerboard still and move the camera around it, then solve for the camera matrix
and distortion coefficients. The result depends only on the lens, resolution and focus, so it
is done once, not per session. Run it in air; the tank's glass and water are not part of it.

    python calibrate_lens.py record     # preview, SPACE starts recording, SPACE again stops
    python calibrate_lens.py solve      # calibrate from the recording
    python calibrate_lens.py check      # live view: test the result on the board

The board does not need to fit in the frame: each frame uses whatever patch of the board is
visible (at least --min-cols x --min-rows inner corners). A board that fills the frame is
good, because it puts corners out at the image edges where the distortion is strongest.

Writes:
    data/lens/checkerboard.avi        the recording (MJPG, large; not in git)
    data/lens/undistort_check.png     a frame before (left) and after (right) undistortion
    lens_calibration.json             camera matrix + distortion; small, commit it to git

Use it later with:
    from calibrate_lens import load_lens
    K, dist = load_lens()
    clean = cv2.undistort(frame, K, dist)
"""
import argparse
import datetime
import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
LENS_DIR = HERE / "data" / "lens"
VIDEO_PATH = LENS_DIR / "checkerboard.avi"
RESULT_PATH = HERE / "lens_calibration.json"

MAX_VIEWS = 60          # more views mostly add solve time, not accuracy
GRID = 8                # coverage map: the image split into GRID x GRID cells
SEED_VIEWS = 40         # largest views used for the first estimate
MAX_HOMOGRAPHY_PX = 6.0  # per-view sanity check; see homography_error


# ---------------------------------------------------------------- record

def record():
    from camera import open_camera, save_camera_settings

    LENS_DIR.mkdir(parents=True, exist_ok=True)
    if VIDEO_PATH.exists():
        if input(f"{VIDEO_PATH} exists. Overwrite? [y/N] ").strip().lower() != "y":
            sys.exit("Nothing written")

    cap = open_camera()
    print("SPACE starts recording, SPACE again stops and saves, q quits.")
    print("Move the camera slowly: blurred frames are thrown away.")
    writer = None
    n = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from camera")
        if writer is not None:
            writer.write(frame)
            n += 1
        view = cv2.resize(frame, (960, 540))
        label = f"REC {n / 30:.0f} s" if writer is not None else "preview: SPACE to record"
        cv2.putText(view, label, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 0, 255) if writer is not None else (0, 255, 0), 2)
        cv2.imshow("lens calibration", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord(' '):
            if writer is None:
                save_camera_settings(cap, LENS_DIR / "camera_settings.txt")
                h, w = frame.shape[:2]
                writer = cv2.VideoWriter(str(VIDEO_PATH), cv2.VideoWriter_fourcc(*'MJPG'),
                                         cap.get(cv2.CAP_PROP_FPS) or 30, (w, h))
                writer.set(cv2.VIDEOWRITER_PROP_QUALITY, 95)
            else:
                break

    cap.release()
    cv2.destroyAllWindows()
    if writer is None:
        sys.exit("Quit without recording")
    writer.release()
    print(f"Wrote {n} frames to {VIDEO_PATH}")
    print("Next: python calibrate_lens.py solve")


# ---------------------------------------------------------------- solve

def find_corners(gray, min_pattern):
    """Corners of the largest visible patch of the board, as (image points, board points).

    CALIB_CB_LARGER lets the detector return more than min_pattern, so a board bigger than the
    frame still works. Which patch of the board it is does not matter: every view gets its own
    pose in the fit, so the patch's own grid serves as the board coordinates.
    """
    flags = cv2.CALIB_CB_LARGER | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
    found, corners, meta = cv2.findChessboardCornersSBWithMeta(gray, min_pattern, flags)
    if not found:
        return None
    rows, cols = meta.shape[:2]
    corners = corners.reshape(-1, 1, 2).astype(np.float32)
    if len(corners) != rows * cols:
        return None
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)   # row-major, like the corners
    # meta is 0 where the grid holds no real corner (with CALIB_CB_LARGER it is often padded
    # with a row/column of these); their positions are junk, so drop them.
    real = meta.reshape(-1) != 0
    if real.sum() < min_pattern[0] * min_pattern[1]:
        return None
    return corners[real], grid[real]


def homography_error(corners, grid):
    """RMS px of a flat-board homography fit. Lens distortion alone leaves a few px; much more
    means the detector put corners at the wrong grid positions (e.g. skipped a row)."""
    H, _ = cv2.findHomography(grid[:, :2], corners.reshape(-1, 2), 0)
    if H is None:
        return np.inf
    proj = cv2.perspectiveTransform(grid[:, :2].reshape(-1, 1, 2), H).reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((proj - corners.reshape(-1, 2)) ** 2, axis=1))))


def view_error(v, K, dist):
    """RMS px of one view under lens (K, dist), with its own best pose. IPPE returns both
    poses a flat board can be confused between; the better one is kept."""
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(v["grid"], v["corners"], K, dist,
                                              flags=cv2.SOLVEPNP_IPPE)
    best = np.inf
    for r, t in zip(rvecs, tvecs):
        r, t = cv2.solvePnPRefineLM(v["grid"], v["corners"], K, dist, r, t)
        proj, _ = cv2.projectPoints(v["grid"], r, t, K, dist)
        with np.errstate(over="ignore"):    # a badly wrong view can overflow: it scores inf
            best = min(best, float(np.sqrt(np.mean(
                np.sum((proj.reshape(-1, 2) - v["corners"].reshape(-1, 2)) ** 2, axis=1)))))
    return best


def corner_shift(K, dist, w, h):
    """How far undistortion moves the image corners, in px: the size of the distortion."""
    pts = np.array([[0, 0], [w - 1, 0], [0, h - 1], [w - 1, h - 1]], np.float32)
    moved = cv2.undistortPoints(pts.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)
    return float(np.linalg.norm(moved - pts, axis=1).max())


def pick_views(detections):
    """Up to MAX_VIEWS views spread evenly through the video (the camera keeps moving)."""
    if len(detections) <= MAX_VIEWS:
        return detections
    idx = np.linspace(0, len(detections) - 1, MAX_VIEWS).round().astype(int)
    return [detections[i] for i in idx]


def coverage(views, w, h):
    hit = np.zeros((GRID, GRID), bool)
    for v in views:
        for x, y in v["corners"].reshape(-1, 2):
            hit[min(int(y / h * GRID), GRID - 1), min(int(x / w * GRID), GRID - 1)] = True
    return hit


def solve(args):
    video = Path(args.video) if args.video else VIDEO_PATH
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        sys.exit(f"Could not open {video}. Record one with: python calibrate_lens.py record")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    min_pattern = (args.min_cols, args.min_rows)

    detections = []
    best = None             # frame with the most corners, for the before/after image
    size = None
    rejected = 0            # detections with corners on the wrong grid positions
    i = -1
    while cap.grab():
        i += 1
        if i % args.step:
            continue
        ok, frame = cap.retrieve()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        hit = find_corners(gray, min_pattern)
        if hit is not None and homography_error(*hit) > MAX_HOMOGRAPHY_PX:
            rejected += 1
            hit = None
        if hit is not None:
            corners, grid = hit
            detections.append({"frame": i, "corners": corners, "grid": grid * args.square_mm})
            if best is None or len(corners) > best[0]:
                best = (len(corners), frame)
        print(f"\rframe {i}/{total}: board found in {len(detections)}", end="", flush=True)
    cap.release()
    print()
    if rejected:
        print(f"Rejected {rejected} detections whose corners did not fit a flat grid")
    if size is None:
        sys.exit(f"No frames read from {video}")
    if len(detections) < 10:
        sys.exit(f"Board found in only {len(detections)} frames. Check lighting and focus, "
                 f"and that at least {args.min_cols}x{args.min_rows} inner corners are visible.")

    w, h = size
    flags = 0 if args.k3 else cv2.CALIB_FIX_K3

    def calibrate(vs, K=None, dist=None):
        guess = cv2.CALIB_USE_INTRINSIC_GUESS if K is not None else 0
        rms, K, dist, _, _ = cv2.calibrateCamera(
            [v["grid"] for v in vs], [v["corners"] for v in vs], size,
            None if K is None else K.copy(), None if dist is None else dist.copy(),
            flags=flags | guess)
        return rms, K, dist

    # Seed from the views with the most corners. Small patches look nearly the same under two
    # different tilts, and from a cold start they pull the fit into nonsense (fx ~ 20000).
    seed = sorted(detections, key=lambda d: -len(d["corners"]))[:SEED_VIEWS]
    rms, K, dist = calibrate(seed)
    print(f"Seed from the {len(seed)} largest views: RMS {rms:.2f} px, fx {K[0, 0]:.0f}")

    # Then score every view against the current lens (IPPE handles the tilt ambiguity), keep
    # the ones that agree, refit, and repeat.
    for _ in range(3):
        errs = np.array([view_error(v, K, dist) for v in detections])
        cutoff = max(1.0, 2 * np.median(errs))
        good = [v for v, e in zip(detections, errs) if e < cutoff]
        if len(good) < 10:
            sys.exit(f"Only {len(good)} views agree with each other; record again.")
        views = pick_views(good)
        rms, K, dist = calibrate(views, K, dist)
    print(f"{len(good)} of {len(detections)} views agree within {cutoff:.2f} px; "
          f"fitted {len(views)} of them")

    # Confidence: fit each half of the good views on its own and compare the distortion.
    halves = [calibrate(pick_views(good[k::2]), K, dist) for k in (0, 1)]
    shifts = [corner_shift(Kh, dh, w, h) for _, Kh, dh in halves]
    print(f"Distortion at the image corners: {corner_shift(K, dist, w, h):.1f} px "
          f"(halves of the data: {shifts[0]:.1f} and {shifts[1]:.1f} px; close means trustworthy)")

    hit = coverage(views, w, h)
    print(f"\nRMS reprojection error: {rms:.3f} px  (a handheld, moving recording gives ~1-1.5; a fit gone wrong gives 5+)")
    print(f"fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}")
    print("dist (k1 k2 p1 p2 k3):", " ".join(f"{d:+.5f}" for d in dist.ravel()))
    print(f"\nImage coverage by corners ({hit.mean():.0%} of cells; # = covered):")
    for row in hit:
        print("   " + " ".join("#" if c else "." for c in row))
    if not hit[[0, -1], :].all() or not hit[:, [0, -1]].all():
        print("Parts of the image edge have no corners. Distortion is strongest there; if the "
              "result looks off near the edges, record again with corners in those areas.")

    result = {
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "camera": "Logitech C920",
        "resolution": [w, h],
        "note": "Valid only at this resolution and the focus in set_camera.sh (focus_absolute).",
        "video": str(video.relative_to(HERE) if video.is_relative_to(HERE) else video),
        "views": len(views),
        "corners": int(sum(len(v["corners"]) for v in views)),
        "rms_px": round(float(rms), 4),
        "camera_matrix": K.tolist(),
        "dist_coeffs": dist.ravel().tolist(),
    }
    RESULT_PATH.write_text(json.dumps(result, indent=2) + "\n")

    LENS_DIR.mkdir(parents=True, exist_ok=True)
    sample = best[1]
    check_path = LENS_DIR / "undistort_check.png"
    cv2.imwrite(str(check_path), np.hstack([sample, cv2.undistort(sample, K, dist)]))
    print(f"\nWrote {RESULT_PATH.name} and {check_path.relative_to(HERE)}")
    print("In the check image, the board's lines should be straight on the right.")


def load_lens(path=RESULT_PATH, resolution=(1920, 1080)):
    """Camera matrix and distortion coefficients from lens_calibration.json."""
    data = json.loads(Path(path).read_text())
    if tuple(data["resolution"]) != tuple(resolution):
        raise ValueError(f"Lens calibration is for {data['resolution']}, not {list(resolution)}")
    return np.array(data["camera_matrix"]), np.array(data["dist_coeffs"])


# ---------------------------------------------------------------- check

def straightness(points, grid, min_points=5):
    """Distances (px) of the corners from the best straight line through their board row or
    column, for every row and column with at least min_points corners. Perspective keeps
    straight lines straight, so on a flat board any bend is lens distortion."""
    points = points.reshape(-1, 2)
    dists = []
    for axis in (0, 1):                     # 0: columns (same board x), 1: rows (same y)
        for value in np.unique(grid[:, axis]):
            line = points[grid[:, axis] == value]
            if len(line) < min_points:
                continue
            centered = line - line.mean(axis=0)
            normal = np.linalg.svd(centered)[2][-1]
            dists.append(np.abs(centered @ normal))
    return np.concatenate(dists) if dists else np.array([])


def measure(gray, K, dist):
    """Straightness of the board's lines before and after undistortion, or None."""
    hit = find_corners(gray, (5, 4))
    if hit is None or homography_error(*hit) > MAX_HOMOGRAPHY_PX:
        return None
    corners, grid = hit
    fixed = cv2.undistortPoints(corners, K, dist, P=K)
    raw, new = straightness(corners, grid), straightness(fixed, grid)
    if not len(raw):
        return None
    return {"corners": len(corners), "raw_rms": float(np.sqrt(np.mean(raw ** 2))),
            "raw_max": float(raw.max()), "rms": float(np.sqrt(np.mean(new ** 2))),
            "max": float(new.max())}


def describe(m):
    return (f"{m['corners']} corners | bend before: rms {m['raw_rms']:.2f} max {m['raw_max']:.2f} px"
            f" | after: rms {m['rms']:.2f} max {m['max']:.2f} px")


def summarize(results):
    if not results:
        print("No measurements.")
        return
    worst = sorted(results, key=lambda r: -r["raw_rms"])[:max(1, len(results) // 4)]
    print("\nLine bend, rms px, median over measurements:")
    print(f"{'':32s}{'before':>8s}{'after':>8s}")
    for name, rs in ((f"all {len(results)}", results),
                     (f"{len(worst)} most bent (near edges)", worst)):
        print(f"  {name:30s}{np.median([r['raw_rms'] for r in rs]):8.2f}"
              f"{np.median([r['rms'] for r in rs]):8.2f}")
    print("Good: on the most bent ones, 'after' is a fraction of 'before' and about 0.3 px or\n"
          "less, which is corner noise. Remaining bend means a wrong calibration or a board\n"
          "that is not flat. A single badly placed corner can make one measurement's max large.")


def check(args):
    if args.video:
        check_video(args)
        return
    from camera import open_camera

    cap = open_camera()
    ok, frame = cap.read()
    if not ok:
        sys.exit("No frame from camera")
    h, w = frame.shape[:2]
    K, dist = load_lens(resolution=(w, h))
    map1, map2 = cv2.initUndistortRectifyMap(K, dist, None, K, (w, h), cv2.CV_16SC2)

    print("u: switch raw / undistorted   g: straight reference lines   "
          "SPACE: measure the board in this frame   q: quit")
    print("Put the board's edges or rows close to the image edges: that is where the lens bends most.")
    undistort, lines, last, results = True, True, "SPACE to measure the board", []
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from camera")
        shown = cv2.remap(frame, map1, map2, cv2.INTER_LINEAR) if undistort else frame
        view = cv2.resize(shown, (960, 540))
        if lines:
            for x in range(0, 960, 120):
                cv2.line(view, (x, 0), (x, 539), (0, 255, 255), 1)
            for y in range(0, 540, 90):
                cv2.line(view, (0, y), (959, y), (0, 255, 255), 1)
        label = "UNDISTORTED" if undistort else "RAW"
        cv2.putText(view, label, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 255, 0) if undistort else (0, 0, 255), 2)
        cv2.putText(view, last, (20, 520), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.imshow("lens check", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('u'):
            undistort = not undistort
        if key == ord('g'):
            lines = not lines
        if key == ord(' '):
            m = measure(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), K, dist)
            if m is None:
                last = "Board not found in this frame"
            else:
                results.append(m)
                last = describe(m)
            print(last)
    cap.release()
    cv2.destroyAllWindows()
    summarize(results)


def check_video(args):
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        sys.exit(f"Could not open {args.video}")
    K = dist = None
    results = []
    i = -1
    while cap.grab():
        i += 1
        if i % args.step:
            continue
        ok, frame = cap.retrieve()
        if not ok:
            break
        if K is None:
            h, w = frame.shape[:2]
            K, dist = load_lens(resolution=(w, h))
        m = measure(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), K, dist)
        if m is not None:
            results.append(m)
        print(f"\rframe {i}: measured {len(results)}", end="", flush=True)
    cap.release()
    print()
    summarize(results)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("record", help="record a checkerboard video")
    p = sub.add_parser("solve", help="calibrate from the video")
    p.add_argument("--min-cols", type=int, default=5,
                   help="fewest inner corners across a usable patch (default 5)")
    p.add_argument("--min-rows", type=int, default=4,
                   help="fewest inner corners down a usable patch (default 4)")
    p.add_argument("--square-mm", type=float, default=1.0,
                   help="square size; does not affect distortion, only the board poses")
    p.add_argument("--video", help=f"default: {VIDEO_PATH.relative_to(HERE)}")
    p.add_argument("--step", type=int, default=3, help="look at every Nth frame (default 3)")
    p.add_argument("--k3", action="store_true",
                   help="also fit k3; usually overfits on a mild lens like the C920's")
    p = sub.add_parser("check", help="test the calibration: live view, or on a video")
    p.add_argument("--video", help="measure every --step'th frame of this video instead of "
                                   "the live camera; use a new recording, not the one solved from")
    p.add_argument("--step", type=int, default=10, help="with --video: every Nth frame (default 10)")
    args = parser.parse_args()
    if args.cmd == "record":
        record()
    elif args.cmd == "check":
        check(args)
    else:
        solve(args)


if __name__ == "__main__":
    main()
