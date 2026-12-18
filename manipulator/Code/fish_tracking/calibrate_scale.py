"""Pixel-to-mm scale for a session, from photos of a marked ruler in the tank.

The camera looks straight down, so a single scale (mm per pixel) turns lens-corrected image
positions into tank positions, for things at the depth the ruler was held at.

    python calibrate_scale.py add --depth-in 6      # photo + click the tape edges; repeat
    python calibrate_scale.py solve                 # combine the placements
    python calibrate_scale.py solve --camera-height-mm 1295   # also check against the tape

add: a live, lens-corrected preview; SPACE takes the photo. Then click the right edge of every
tape, in order along the ruler, without skipping one. The inset at the top left magnifies the
area under the mouse. Backspace removes the last click, Enter saves, Esc throws the photo away.

Hold the ruler flat at the fish's depth, and use several placements in different directions
and parts of the area the fish uses: lengthwise, crosswise, diagonal. If they agree, the scale
is the same across the image. Water makes things look closer, so the scale depends on how deep
the fish is: each inch deeper adds 25.4 / (1.333 * focal length px) mm/px. Placements at one depth
plus that rule give the scale at any depth; placements at two depths (say 6 and 12 in) measure
the rule instead of assuming it.

--camera-height-mm (tape from the front of the lens down to the water surface) checks the result:
the camera should sit at focal length * mm/px - depth / 1.333 above the water. A mismatch of more
than a few percent means a wrong depth or tape spacing, a tilted camera, or a misread tape.

Writes into <session>/calibration/:
    ruler/placementNN.png, .json   each lens-corrected photo and its clicked points
    scale.json                     mm per pixel, per-depth fit, how well placements agree
    homography.npy                 3x3: lens-corrected pixel -> mm, origin at the image center
    targets.png                    the clicks of every placement drawn on one photo

Lens-corrected pixels are what cv2.undistortPoints(pts, K, dist, P=K) returns for raw ones.
"""
import argparse
import datetime
import json
import sys

import cv2
import numpy as np

from calibrate_lens import load_lens
from session import SESSIONS, latest_session

MM_PER_IN = 25.4
N_WATER = 1.333         # refractive index; things at depth d look d / N_WATER below the surface
INSET = 61              # full-resolution px around the mouse shown in the magnifier
ZOOM = 6


def session_dir(name):
    root = SESSIONS / name if name else latest_session()
    if root is None or not root.is_dir():
        sys.exit("No session found; run 'python session.py new' first")
    return root


# ---------------------------------------------------------------- add

def take_photo():
    """Live lens-corrected preview; SPACE returns the corrected full-resolution frame."""
    from camera import open_camera

    cap = open_camera()
    ok, frame = cap.read()
    if not ok:
        sys.exit("No frame from camera")
    h, w = frame.shape[:2]
    K, dist = load_lens(resolution=(w, h))
    map1, map2 = cv2.initUndistortRectifyMap(K, dist, None, K, (w, h), cv2.CV_16SC2)
    print("SPACE takes the photo, q quits.")
    photo = None
    while photo is None:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from camera")
        fixed = cv2.remap(frame, map1, map2, cv2.INTER_LINEAR)
        view = cv2.resize(fixed, (960, 540))
        cv2.putText(view, "SPACE: take photo   q: quit", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 255, 0), 2)
        cv2.imshow("ruler", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord(' '):
            photo = fixed
    cap.release()
    cv2.destroyAllWindows()
    if photo is None:
        sys.exit("Quit without a photo")
    return photo


def click_points(image):
    """Let the user click points on the image; returns an (N, 2) array or None if discarded."""
    pts = []
    mouse = [0, 0]

    def on_mouse(event, x, y, flags, param):
        mouse[:] = [x, y]
        if event == cv2.EVENT_LBUTTONDOWN:
            pts.append((float(x), float(y)))

    win = "click the right edge of each tape | Backspace undo, Enter save, Esc discard"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1600, 900)
    cv2.setMouseCallback(win, on_mouse)
    half = INSET // 2
    padded = cv2.copyMakeBorder(image, half, half, half, half, cv2.BORDER_CONSTANT)
    while True:
        view = image.copy()
        for k, (x, y) in enumerate(pts):
            cv2.drawMarker(view, (int(round(x)), int(round(y))), (0, 0, 255),
                           cv2.MARKER_CROSS, 16, 2)
            cv2.putText(view, str(k + 1), (int(x) + 6, int(y) - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255), 2)
        mx = min(max(mouse[0], 0), image.shape[1] - 1)
        my = min(max(mouse[1], 0), image.shape[0] - 1)
        crop = padded[my:my + INSET, mx:mx + INSET]
        inset = cv2.resize(crop, None, fx=ZOOM, fy=ZOOM, interpolation=cv2.INTER_NEAREST)
        # 3 px thick so the window's downscaling can't drop a line; the gap keeps the target
        # pixel itself visible
        c = half * ZOOM + ZOOM // 2
        gap = 2 * ZOOM
        end = inset.shape[0] - 1
        for a, b in ((0, c - gap), (c + gap, end)):
            cv2.line(inset, (c, a), (c, b), (0, 255, 0), 3)
            cv2.line(inset, (a, c), (b, c), (0, 255, 0), 3)
        view[:inset.shape[0], :inset.shape[1]] = inset
        cv2.rectangle(view, (0, 0), (inset.shape[1], inset.shape[0]), (255, 255, 255), 2)
        cv2.putText(view, f"{len(pts)} clicked", (10, inset.shape[0] + 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.imshow(win, view)
        key = cv2.waitKey(20) & 0xFF
        if key in (10, 13):
            break
        if key == 8 and pts:
            pts.pop()
        if key == 27:
            pts = None
            break
    cv2.destroyAllWindows()
    return None if pts is None else np.array(pts)


def fit_placement(pts, spacing_mm):
    """Fit a line through the clicks, then position along it against tape number: the slope is
    the px between tapes. Residuals show click accuracy, or a skipped or doubled tape."""
    center = pts.mean(axis=0)
    direction = np.linalg.svd(pts - center)[2][0]
    along = (pts - center) @ direction
    if along[-1] < along[0]:
        direction, along = -direction, -along
    idx = np.arange(len(pts))
    px_per_spacing, offset = np.polyfit(idx, along, 1)
    resid = along - (offset + px_per_spacing * idx)
    across = (pts - center) @ np.array([-direction[1], direction[0]])
    return {
        "tapes": len(pts),
        "px_per_spacing": float(px_per_spacing),
        "mm_per_px": float(spacing_mm / px_per_spacing),
        "angle_deg": float(np.degrees(np.arctan2(direction[1], direction[0]))),
        "along_rms_px": float(np.sqrt(np.mean(resid ** 2))),
        "along_max_px": float(np.abs(resid).max()),
        "across_rms_px": float(np.sqrt(np.mean(across ** 2))),
    }


def check_fit(fit):
    """Reason the clicks can't be used, or None."""
    if fit["tapes"] < 3:
        return "Click at least 3 tapes."
    if fit["along_max_px"] > 0.25 * fit["px_per_spacing"]:
        return ("Spacing is uneven: a tape was skipped or clicked twice, or the clicks are out "
                "of order. Click every tape in order along the ruler.")
    return None


def add(args):
    root = session_dir(args.session)
    ruler_dir = root / "calibration" / "ruler"
    ruler_dir.mkdir(parents=True, exist_ok=True)
    if args.image:
        raw = cv2.imread(args.image)
        if raw is None:
            sys.exit(f"Could not read {args.image}")
        h, w = raw.shape[:2]
        K, dist = load_lens(resolution=(w, h))
        photo = cv2.undistort(raw, K, dist)
    else:
        photo = take_photo()

    spacing_mm = args.spacing_in * MM_PER_IN
    while True:
        pts = click_points(photo)
        if pts is None:
            sys.exit("Discarded; nothing saved")
        fit = fit_placement(pts, spacing_mm) if len(pts) >= 2 else {"tapes": len(pts)}
        problem = check_fit(fit)
        if problem is None:
            break
        print(problem, "Click again.")

    n = 1 + max((int(p.stem[9:]) for p in ruler_dir.glob("placement[0-9]*.json")), default=0)
    stem = ruler_dir / f"placement{n:02d}"
    cv2.imwrite(str(stem.with_suffix(".png")), photo)
    record = {
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "depth_in": args.depth_in,
        "spacing_in": args.spacing_in,
        "points_px": pts.round(2).tolist(),
        **fit,
    }
    stem.with_suffix(".json").write_text(json.dumps(record, indent=2) + "\n")
    print(f"Saved {stem.name}: {fit['tapes']} tapes, {fit['mm_per_px']:.4f} mm/px, "
          f"ruler at {fit['angle_deg']:.1f} deg, clicks within "
          f"{fit['along_rms_px'] * fit['mm_per_px']:.2f} mm rms")
    print("Add more placements (other directions, other parts of the tank, a second depth), "
          "then: python calibrate_scale.py solve")


# ---------------------------------------------------------------- solve

def solve(args):
    root = session_dir(args.session)
    cal = root / "calibration"
    files = sorted((cal / "ruler").glob("placement[0-9]*.json"))
    if not files:
        sys.exit(f"No placements in {cal / 'ruler'}; add some with: python calibrate_scale.py add")
    placements = [json.loads(f.read_text()) | {"name": f.stem} for f in files]
    K, _ = load_lens()
    f_px = (K[0, 0] + K[1, 1]) / 2
    cx, cy = K[0, 2], K[1, 2]

    print(f"{'placement':12s}{'depth in':>9s}{'tapes':>6s}{'angle':>8s}{'mm/px':>9s}"
          f"{'click rms mm':>13s}")
    for p in placements:
        depth = "?" if p["depth_in"] is None else f"{p['depth_in']:g}"
        print(f"{p['name']:12s}{depth:>9s}{p['tapes']:>6d}{p['angle_deg']:>7.1f}°"
              f"{p['mm_per_px']:>9.4f}{p['along_rms_px'] * p['mm_per_px']:>13.2f}")

    depths = sorted({p["depth_in"] for p in placements if p["depth_in"] is not None})
    result = {"created": datetime.datetime.now().isoformat(timespec="seconds"),
              "placements": len(placements),
              "frame": "mm = mm_per_px * (lens-corrected px - (cx, cy)); x right, y down in "
                       "the image",
              "principal_point_px": [cx, cy]}

    if len(depths) >= 2:
        known = [p for p in placements if p["depth_in"] is not None]
        slope, intercept = np.polyfit([p["depth_in"] for p in known],
                                      [p["mm_per_px"] for p in known], 1)
        resid = np.array([p["mm_per_px"] - (intercept + slope * p["depth_in"]) for p in known])
        depth = args.depth_in if args.depth_in is not None else float(np.mean(depths))
        mm_per_px = intercept + slope * depth
        spread = float(np.abs(resid).max() / mm_per_px * 100)
        print(f"\nScale vs depth: mm/px = {intercept:.5f} + {slope:.5f} * depth_in")
        print(f"  {slope / mm_per_px * 100:.2f}% per inch of depth; placements fit within "
              f"{spread:.2f}%")
        result["mm_per_px_vs_depth_in"] = {"intercept": float(intercept), "slope": float(slope)}
        if args.depth_in is None:
            print(f"homography.npy uses the mean depth, {depth:g} in "
                  f"(pick another with --depth-in)")
        physics = MM_PER_IN / (N_WATER * f_px)
        print(f"  Water alone predicts {physics:.5f} per inch "
              f"({(slope / physics - 1) * 100:+.1f}% off)")
    else:
        scales = np.array([p["mm_per_px"] for p in placements])
        mm_per_px = float(scales.mean())
        spread = float((scales.max() - scales.min()) / mm_per_px * 100)
        depth = depths[0] if depths else None
        print(f"\nPlacements differ by {spread:.2f}% (max - min).")
        if depth is not None:
            slope = MM_PER_IN / (N_WATER * f_px)
            intercept = mm_per_px - slope * depth
            result["mm_per_px_vs_depth_in"] = {"intercept": float(intercept),
                                               "slope": float(slope),
                                               "slope_from": "refraction, not measured"}
            print(f"Scale vs depth (from refraction): mm/px = {intercept:.5f} + {slope:.5f} "
                  f"* depth_in")
            if args.depth_in is not None and args.depth_in != depth:
                mm_per_px = intercept + slope * args.depth_in
                print(f"homography.npy is for {args.depth_in:g} in deep, extrapolated from "
                      f"the placements at {depth:g} in")
                depth = args.depth_in
        elif args.depth_in is not None:
            sys.exit("The placements have no depth; add them with --depth-in to get the scale "
                     "at another depth.")
        if len(placements) == 1:
            print("Only one placement: add others in different directions to check that the "
                  "scale is the same across the image.")

    if spread > 2:
        print("More than 2% apart: check that the ruler lay flat and at the same depth each "
              "time, and that the camera points straight down.")

    if args.camera_height_mm is not None:
        if depth is None:
            sys.exit("--camera-height-mm needs placements added with --depth-in")
        implied = f_px * mm_per_px - depth * MM_PER_IN / N_WATER
        off = (implied / args.camera_height_mm - 1) * 100
        print(f"\nCamera height: tape {args.camera_height_mm:.0f} mm, calibration says "
              f"{implied:.0f} mm ({off:+.1f}%)")
        if abs(off) > 3:
            print("More than 3% apart: check the depth, the tape spacing (--spacing-in), that "
                  "the camera points straight down, and the tape reading.")
        result["camera_height_mm"] = {"tape": args.camera_height_mm,
                                      "from_calibration": float(implied),
                                      "percent_off": float(off)}

    distance_ft = f_px * mm_per_px / MM_PER_IN / 12
    print(f"\nScale: {mm_per_px:.4f} mm/px ({1 / mm_per_px:.3f} px/mm)"
          + (f" at {depth:g} in deep" if depth is not None else ""))
    print(f"Sanity check: the ruler looks {distance_ft:.2f} ft from the lens. Water makes things "
          f"look closer by about a quarter of their depth.")

    result.update({"depth_in": depth, "mm_per_px": float(mm_per_px),
                   "spread_percent": spread,
                   "placement_files": [p["name"] for p in placements]})
    H = np.array([[mm_per_px, 0, -mm_per_px * cx],
                  [0, mm_per_px, -mm_per_px * cy],
                  [0, 0, 1.0]])
    np.save(cal / "homography.npy", H)
    (cal / "scale.json").write_text(json.dumps(result, indent=2) + "\n")

    first = cv2.imread(str(cal / "ruler" / f"{placements[0]['name']}.png"))
    if first is not None:
        colors = [(0, 0, 255), (0, 200, 0), (255, 0, 0), (0, 200, 255), (255, 0, 255),
                  (255, 255, 0)]
        for k, p in enumerate(placements):
            for x, y in p["points_px"]:
                cv2.drawMarker(first, (int(round(x)), int(round(y))), colors[k % len(colors)],
                               cv2.MARKER_CROSS, 16, 2)
        cv2.imwrite(str(cal / "targets.png"), first)
    print(f"\nWrote {cal.relative_to(SESSIONS)}/scale.json, homography.npy and targets.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("add", help="photograph the ruler and click its tapes")
    p.add_argument("--depth-in", type=float,
                   help="depth of the ruler below the water surface, inches")
    p.add_argument("--spacing-in", type=float, default=2.0,
                   help="distance between tape edges, inches (default 2)")
    p.add_argument("--image", help="use this raw camera photo instead of the live camera")
    p.add_argument("--session", help="default: the latest session")
    p = sub.add_parser("solve", help="combine the placements into the session's scale")
    p.add_argument("--depth-in", type=float,
                   help="depth to give the scale for (default: the placements' depth, or the "
                        "mean of their depths)")
    p.add_argument("--camera-height-mm", type=float,
                   help="tape measure, front of the lens to the water surface; checks the scale")
    p.add_argument("--session", help="default: the latest session")
    args = parser.parse_args()
    if args.cmd == "add":
        add(args)
    else:
        solve(args)


if __name__ == "__main__":
    main()
