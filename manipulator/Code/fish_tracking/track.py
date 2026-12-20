"""Track the fish in one recorded run: body position and heading, tail fin, tail angle.

    python track.py run02                  # latest session
    python track.py run02 --session 2026-12-18 --no-video
    python track.py run02 --video raw_cropped.mp4    # a trimmed copy of raw.mp4
    python track.py run03 --band-check 120           # tune band colors on one frame

Two ways to find the body, chosen per frame:

  bands  (fish painted since 2026-12-18 run02) A green band (45 mm wide) at the tail end of the
         cylinder and a pink/orange band (50 mm wide) at the nose end; their inner edges are
         207.5 mm apart. The pink band is found first (it's clean and wide): its short direction
         is the body axis. Green pieces on that axis about a band gap behind it are joined (the
         silicone sock hides the green's tail-side 1-2 cm and black tape splits it). Only the
         inner edges are trusted, each the median over the band's width; the rear point is
         45 mm behind the green's inner edge, the nose the pink's front edge. Green->pink is the
         heading, so nose and tail never get confused, and the bands work even where the black
         hull crosses the dark frame bars. The measured gap between the inner edges also checks
         the scale at the fish's actual depth: the run's median ratio 207.5 / measured gap rescales every mm output (--no-band-scale to
         keep the session calibration as is).
  dark   (fallback, and the only way for unpainted runs) The hull and fin are near-black, so a
         pixel counts as fish when it is very dark AND clearly darker than the empty tank there.
         Glare only brightens pixels, so it's ignored; the dark frame bars under the tank fail the
         "darker than the tank" test. The largest dark blob (gaps closed, thin bits removed) is
         the hull; the nose stays on the same end from frame to frame, and before there is any
         history the fin's side is the rear.

Either way the fin is the largest other dark blob straight behind the body (within 40 deg of its
axis).

Some frames come out of the camera cut off: below some row, the last good row repeats to the
bottom (a USB transfer glitch, about 4% of frames on 2026-12-19). Those rows are replaced with
the empty tank; the body only counts as found if it stays clear of them (and likewise the fin).

Points are lens-corrected and turned into mm with the session's homography.npy (valid at the depth
the scale was solved for).

Reads <run>/raw.mp4 (from meta.json's video.start_frame, default 0) or the whole of a trimmed copy
(--video), plus frames.csv, meta.json and the session's background/empty_tank.png. A trimmed copy
is matched against raw.mp4 once to find where it starts, so frames.csv's timing still applies; the
offset is saved in meta.json under video.crops. Writes into <run>/:
    track.csv      one row per frame from the start frame (columns below)
    overlay.mp4    half-size video with the body, axis, nose, bands, fin and tail angle drawn on
    summary.json   tail-beat frequency and amplitude, swimming speed (mean over the run, and
                   median / 90th percentile of the per-beat speed), detection rates, band check

track.csv: frame (in raw.mp4), t_s (since the start frame), found, method (bands/dark), edge (body
touches the frame edge), x_mm, y_mm (body center: midway between the bands' inner edges, or the
dark hull's centroid; image axes, x right, y down, origin at the image center), heading_deg (nose
direction, 0 = +x, 90 = +y), length_mm (body, nose to rear: about 302.5 mm by construction with
bands, or the dark hull's ends), nose_/rear_x_mm/_y_mm, band_gap_mm (inner edges' distance by the session calibration,
before rescaling; 207.5 if the scale is right at the fish's depth), speed_mm_s and fwd_speed_mm_s
(body center's speed over one tail beat centered on the frame, and its part along the heading),
fin_found, fin_x_mm, fin_y_mm, tail_deg (fin direction from the body's rear,
relative to straight back; + = toward +90 deg of heading), cut_row (first cut-off row, if any).
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from calibrate_lens import load_lens
from session import SESSIONS, latest_session

DARK = 10           # gray level: fish pixels are darker than this (hull/fin read about 4)
DARKER_BY = 10      # ...and at least this much darker than the empty tank at that pixel
MIN_HULL_PX = 5000  # smaller dark blobs are never the hull
MIN_FIN_PX = 80
FIN_MIN, FIN_REACH = 0.4, 1.4    # fin centroid distance behind the body's rear, in body lengths
                                 # (run02: typically 0.57-1.18, median 0.87)
FIN_MAX_DEG = 40    # ...and within this angle of straight back (commanded tail swing is ~15 deg)
HULL_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
HULL_OPEN = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))

# Painted bands (tape-measured on the hull, 2026-12-18). The silicone sock covers the tail-side
# 1-2 cm of the green band and black tape crosses both, so only the bands' inner edges are trusted
GREEN_W_MM, PINK_W_MM = 45.0, 50.0
BAND_GAP_MM = 207.5                                  # inner edge to inner edge
GAP_TOL = 0.2       # inner edges must measure within this fraction of BAND_GAP_MM
MIN_PINK_PX = 2000  # the pink band shows as about 50 x 120 px
MIN_GREEN_PX = 150  # tape splits the green into pieces; each piece at least this
MIN_GREEN_TOTAL = 400
# OpenCV HSV (H 0-179), from 2026-12-19 run01 (middle lights off): pink reads (2, 253, 130), green
# (62, 205, 60), down to V 30 on the hull's shaded side. The whole tank reads olive (H 20-50, S
# often > 150), so green starts at H 52, and a band pixel must also differ from the empty tank there
# (max over BGR). The green is as dark as the tank, so its limit is low: at 30 (and V 40) the
# shaded side was lost and the inner edge read several px short
GREEN_HSV = [((52, 90, 25), (74, 255, 255))]   # stray bluish blobs read H 81-85
PINK_HSV = [((0, 90, 60), (15, 255, 255)), ((145, 70, 60), (179, 255, 255))]
PINK_VS_TANK, GREEN_VS_TANK = 30, 10
BAND_SCALE_LIMIT = 0.15   # a run-median band scale factor further than this from 1 isn't applied


def load_run(args):
    root = SESSIONS / args.session if args.session else latest_session()
    if root is None or not root.is_dir():
        sys.exit("No session found")
    run = root / "runs" / args.run
    if not (run / args.video).exists():
        sys.exit(f"No {run / args.video}")
    meta = json.loads((run / "meta.json").read_text())
    start = meta.get("video", {}).get("start_frame", 0)
    times = np.loadtxt(run / "frames.csv", delimiter=",", skiprows=1)[:, 1]
    bg = cv2.imread(str(root / "background" / "empty_tank.png"))
    if bg is None:
        sys.exit(f"No background in {root / 'background'}")
    H = np.load(root / "calibration" / "homography.npy")
    scale = json.loads((root / "calibration" / "scale.json").read_text())
    return root, run, meta, start, times, bg, H, scale


def crop_offset(run, name, meta):
    """Frame of raw.mp4 that the trimmed video `name` starts at (cached in meta.json)."""
    crops = meta.setdefault("video", {}).setdefault("crops", {})
    if name in crops:
        return crops[name]
    small = lambda f: cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (96, 54),
                                 interpolation=cv2.INTER_AREA).astype(np.float32)
    ok, first = cv2.VideoCapture(str(run / name)).read()
    if not ok:
        sys.exit(f"Could not read {name}")
    first = small(first)
    raw = cv2.VideoCapture(str(run / "raw.mp4"))
    print(f"Finding where {name} starts in raw.mp4...")
    best, best_err, k = None, np.inf, 0
    while True:
        ok, f = raw.read()
        if not ok:
            break
        err = float(np.abs(small(f) - first).mean())
        if err < best_err:
            best, best_err = k, err
        k += 1
    if best is None or best_err > 2.0:
        sys.exit(f"{name}'s first frame doesn't match any frame of raw.mp4 (best differs by "
                 f"{best_err:.1f} gray levels); was it re-encoded or resized?")
    crops[name] = best
    (run / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"  starts at raw frame {best} (saved in meta.json)")
    return best


def to_mm(pts_px, K, dist, H):
    """Raw pixel points (N, 2) -> mm (N, 2): lens-correct, then apply the homography."""
    pts = np.asarray(pts_px, np.float64).reshape(-1, 1, 2)
    fixed = cv2.undistortPoints(pts, K, dist, P=K).reshape(-1, 2)
    h = np.c_[fixed, np.ones(len(fixed))] @ H.T
    return h[:, :2] / h[:, 2:]


_bg_cache = {}


def bg_version(name, bg, make):
    """make(bg), computed once per background image instead of on every frame."""
    if name not in _bg_cache or _bg_cache[name][0] is not bg:
        _bg_cache[name] = (bg, make(bg))
    return _bg_cache[name][1]


def fish_mask(frame, bg):
    gray = lambda f: cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(gray(frame), (5, 5), 0)
    darker = cv2.subtract(bg_version("gray", bg, gray), g)       # 0 where not darker
    m = cv2.inRange(g, 0, DARK - 1) & cv2.inRange(darker, DARKER_BY, 255) & 1
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def cut_row(frame, block=60, ratio=0.25):
    """First row of a frame the camera cut off, or None. A cut-off frame (a USB transfer glitch:
    2026-12-19 run01 had 39 of 935) repeats its last good row down to the bottom, so there the
    image barely changes downward but still changes sideways. Checked in blocks from the bottom:
    vertical / horizontal gradient is under 0.2 when cut off and above 0.3 otherwise, even with
    the tank's many vertical edges."""
    g = cv2.cvtColor(frame[::2, ::2], cv2.COLOR_BGR2GRAY).astype(np.int16)
    v = np.abs(np.diff(g, axis=0))[:, :-1]
    h = np.abs(np.diff(g, axis=1))[:-1]
    b = block // 2
    row = None
    for top in range(v.shape[0] - b, -1, -b):
        if v[top:top + b].mean() >= ratio * max(h[top:top + b].mean(), 1e-3):
            break
        row = 2 * top
    return row


def near_cut(m, cut, margin=6):
    """Whether the measured body reaches the cut-off part of the frame (then it may be clipped)."""
    keys = ["green_contour", "pink_contour"] if m["method"] == "bands" else ["contour"]
    ys = [c[:, 0, 1].max() for k in keys for c in m[k]]
    ys += [m["nose"][1], m["rear"][1]]
    return max(ys) >= cut - margin


def touches_edge(xs, ys, shape):
    return bool(xs.min() <= 1 or ys.min() <= 1 or xs.max() >= shape[1] - 2
                or ys.max() >= shape[0] - 2)


def contour(mask):
    return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]


# ---------------------------------------------------------------- fin

def fin_blobs(mask, body_mask):
    """Dark blobs outside the (dilated) body: (labels, stats, centroids)."""
    rest = mask & (1 - cv2.dilate(body_mask, HULL_CLOSE))
    _, labels, stats, cents = cv2.connectedComponentsWithStats(rest, connectivity=8)
    return labels, stats, cents


def pick_fin(blobs, rear, back, length):
    """Largest blob within FIN_MAX_DEG of `back` (unit vector) and FIN_MIN..FIN_REACH body
    lengths from `rear`: (label, area) or None."""
    labels, stats, cents = blobs
    best = None
    for k in range(1, len(stats)):
        area = stats[k, cv2.CC_STAT_AREA]
        if area < MIN_FIN_PX:
            continue
        d = cents[k] - rear
        dist = np.linalg.norm(d)
        ang = np.degrees(np.arccos(np.clip(d @ back / max(dist, 1e-9), -1, 1)))
        if FIN_MIN * length <= dist <= FIN_REACH * length and ang <= FIN_MAX_DEG:
            if best is None or area > best[1]:
                best = (k, area)
    return best


def add_fin(out, blobs, pick):
    if pick is not None:
        labels, _, cents = blobs
        out["fin"] = cents[pick[0]]
        out["fin_contour"] = contour((labels == pick[0]).astype(np.uint8))
    return out


# ---------------------------------------------------------------- dark hull

def measure_dark(mask, prev_dir):
    """Find hull and fin in a mask (pixel units). prev_dir: last nose direction, for continuity."""
    # Hull: close thin gaps (the nose crossing a bar edge can split it), then open to drop thin
    # attachments (tether lines, ripple fringes) so they don't pull the outline around
    hull_mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, HULL_CLOSE)
    hull_mask = cv2.morphologyEx(hull_mask, cv2.MORPH_OPEN, HULL_OPEN)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(hull_mask, connectivity=8)
    if n < 2:
        return None
    hull = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[hull, cv2.CC_STAT_AREA] < MIN_HULL_PX:
        return None
    hull_mask = (labels == hull).astype(np.uint8)
    ys, xs = np.nonzero(hull_mask)
    pts = np.c_[xs, ys].astype(np.float64)
    c = pts.mean(axis=0)
    axis = np.linalg.svd(pts - c, full_matrices=False)[2][0]
    along = (pts - c) @ axis
    lo, hi = np.percentile(along, [0.5, 99.5])
    length = hi - lo

    blobs = fin_blobs(mask, hull_mask)
    cands = {sgn: pick_fin(blobs, c + end * axis, sgn * axis, length)
             for sgn, end in ((+1, hi), (-1, lo))}

    # Which end is the nose: the fish can't turn around between frames, so follow the last
    # direction; on the first frame (or after losing it) the fin's side is the rear
    if prev_dir is not None:
        rear_sgn = -1 if axis @ prev_dir >= 0 else +1
    elif cands[+1] or cands[-1]:
        rear_sgn = +1 if (cands[+1] or (0, 0))[1] >= (cands[-1] or (0, 0))[1] else -1
    else:
        return None             # no fin and no history: can't tell nose from rear yet
    out = {"method": "dark", "c": c, "nose_dir": -rear_sgn * axis,
           "rear": c + (hi if rear_sgn > 0 else lo) * axis,
           "nose": c + (lo if rear_sgn > 0 else hi) * axis,
           "edge": touches_edge(xs, ys, mask.shape), "fin": None, "contour": contour(hull_mask)}
    return add_fin(out, blobs, cands[rear_sgn])


# ---------------------------------------------------------------- bands

def color_mask(hsv, diff, ranges, vs_tank):
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    m &= cv2.inRange(diff, vs_tank, 255)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))


def band_inputs(frame, bg):
    """Blurred HSV of the frame, and how far each pixel is from the empty tank (max over BGR)."""
    blur = cv2.GaussianBlur(frame, (5, 5), 0)
    bg_blur = bg_version("blur", bg, lambda b: cv2.GaussianBlur(b, (5, 5), 0))
    b, g, r = cv2.split(cv2.absdiff(blur, bg_blur))
    return cv2.cvtColor(blur, cv2.COLOR_BGR2HSV), cv2.max(cv2.max(b, g), r)


def blobs_of(mask, min_px):
    """Blobs of at least min_px, largest first: [(mask, centroid, area)]."""
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    order = sorted(range(1, n), key=lambda k: -stats[k, cv2.CC_STAT_AREA])
    out = []
    for k in order:
        x, y, w, h, area = (int(v) for v in stats[k])
        if area < min_px:
            break
        one = np.zeros(mask.shape, np.uint8)
        one[y:y + h, x:x + w] = labels[y:y + h, x:x + w] == k
        out.append((one, cents[k], area))
    return out


def pixels(mask):
    """(xs, ys) of a mask's nonzero pixels, row by row."""
    pts = cv2.findNonZero(mask).reshape(-1, 2)
    return pts[:, 0], pts[:, 1]


def edge_along(pts, u, perp, inner_is_max):
    """Where a band's edge sits along u: per 3 px slice across the body, the band's furthest pixel
    toward (inner_is_max) or away from u, then the median over slices. Robust to tape gaps and to
    the edge looking curved from above."""
    a, w = pts @ u, np.floor(pts @ perp / 3).astype(int)
    order = np.lexsort((a, w))
    a, w = a[order], w[order]
    starts = np.r_[0, np.flatnonzero(np.diff(w)) + 1]
    ends = np.r_[starts[1:], len(w)]
    picks = [a[e - 1] if inner_is_max else a[s] for s, e in zip(starts, ends) if e - s >= 2]
    return float(np.median(picks)) if picks else None


def find_bands(frame, bg, K, dist, H):
    """Pink band first (clean and wide): its short direction is the body axis. Then the green
    pieces lying on that axis, a band gap behind it. Returns a dict (px units) or None, plus the
    candidates for --band-check."""
    hsv, diff = band_inputs(frame, bg)
    pinks = blobs_of(color_mask(hsv, diff, PINK_HSV, PINK_VS_TANK), MIN_PINK_PX)[:3]
    greens = blobs_of(color_mask(hsv, diff, GREEN_HSV, GREEN_VS_TANK), MIN_GREEN_PX)
    cands = {"pinks": pinks, "greens": greens, "used": []}
    for pmask, pc, _ in pinks:
        xs, ys = pixels(pmask)
        pp = np.c_[xs, ys].astype(np.float64) - pc
        u = np.linalg.svd(pp, full_matrices=False)[2][1]          # band's short direction
        a, b = to_mm([pc, pc + 100 * u], K, dist, H)
        mm_px = np.linalg.norm(b - a) / 100                       # local scale
        half_w = (np.percentile(pp @ np.array([-u[1], u[0]]), 98)
                  - np.percentile(pp @ np.array([-u[1], u[0]]), 2)) / 2
        # Green pieces near the axis line, roughly one band gap behind the pink band (either side,
        # until we know which way the nose points)
        best = None
        for sgn in (+1, -1):
            uu = sgn * u
            perp = np.array([-uu[1], uu[0]])
            near = [g for g in greens
                    if abs((g[1] - pc) @ perp) <= half_w
                    and (1 - GAP_TOL) * BAND_GAP_MM <= -(g[1] - pc) @ uu * mm_px
                    <= (1 + GAP_TOL) * (BAND_GAP_MM + GREEN_W_MM + PINK_W_MM / 2)]
            area = sum(g[2] for g in near)
            if area >= MIN_GREEN_TOTAL and (best is None or area > best[2]):
                best = (uu, near, area)
        if best is None:
            continue
        u, near, _ = best
        perp = np.array([-u[1], u[0]])
        gmask = np.zeros_like(pmask)
        for g in near:
            gmask |= g[0]
        xs, ys = pixels(gmask)
        gp = np.c_[xs, ys].astype(np.float64) - pc
        g_in = edge_along(gp, u, perp, True)
        p_in, p_out = edge_along(pp, u, perp, False), edge_along(pp, u, perp, True)
        if g_in is None or p_in is None:
            continue
        g_in_px, p_in_px = pc + g_in * u, pc + p_in * u
        gi, pi = to_mm([g_in_px, p_in_px], K, dist, H)
        gap = float(np.linalg.norm(pi - gi))
        cands["used"].append((pc, gap))
        if abs(gap / BAND_GAP_MM - 1) > GAP_TOL:
            continue
        gxs, gys = pixels(gmask)
        pxs, pys = pixels(pmask)
        return {"u": u, "half_w": half_w, "green_in": g_in_px, "pink_in": p_in_px,
                "pink_out": pc + p_out * u, "rear": g_in_px - GREEN_W_MM / mm_px * u,
                "gap_mm": gap, "green": gmask, "pink": pmask,
                "edge": touches_edge(gxs, gys, pmask.shape) or touches_edge(pxs, pys, pmask.shape)
                }, cands
    return None, cands


def measure_bands(frame, bg, mask, K, dist, H):
    """Body from the painted bands, fin from the dark mask. None if the bands aren't both seen."""
    bd, _ = find_bands(frame, bg, K, dist, H)
    if bd is None:
        return None
    u, rear, nose = bd["u"], bd["rear"], bd["pink_out"]
    perp = np.array([-u[1], u[0]])
    # Body region (bands, the black hull between them and the nose cap past the pink band) is
    # kept out of the fin search
    length = np.linalg.norm(nose - rear)
    corners = [rear - 0.02 * length * u, nose + 0.3 * length * u]
    poly = np.array([q + s * 1.2 * bd["half_w"] * perp
                     for q in corners for s in (-1, 1)])[[0, 1, 3, 2]]
    body = np.zeros(mask.shape, np.uint8)
    cv2.fillConvexPoly(body, np.round(poly).astype(np.int32), 1)
    body |= bd["green"] | bd["pink"]
    blobs = fin_blobs(mask, body)
    out = {"method": "bands", "c": (bd["green_in"] + bd["pink_in"]) / 2, "nose_dir": u,
           "rear": rear, "nose": nose, "edge": bd["edge"], "fin": None, "contour": contour(body),
           "green_in": bd["green_in"], "pink_in": bd["pink_in"], "half_w": bd["half_w"],
           "green_contour": contour(bd["green"]), "pink_contour": contour(bd["pink"])}
    return add_fin(out, blobs, pick_fin(blobs, rear, -u, length))


def band_check(frame, bg, K, dist, H, path):
    """Save frame with the band color masks tinted and every candidate blob labeled."""
    hsv, diff = band_inputs(frame, bg)
    bd, cands = find_bands(frame, bg, K, dist, H)
    view = frame.copy()
    for ranges, vs_tank, tint in ((GREEN_HSV, GREEN_VS_TANK, (0, 255, 0)),
                                  (PINK_HSV, PINK_VS_TANK, (255, 0, 255))):
        m = color_mask(hsv, diff, ranges, vs_tank).astype(bool)
        view[m] = (0.4 * view[m] + 0.6 * np.array(tint)).astype(np.uint8)
    print(f"{len(cands['pinks'])} pink blobs of at least {MIN_PINK_PX} px, "
          f"{len(cands['greens'])} green of at least {MIN_GREEN_PX} px:")
    for name, blobs in (("pink", cands["pinks"]), ("green", cands["greens"])):
        for b in blobs:
            h, s, v = (int(np.median(hsv[..., i][b[0].astype(bool)])) for i in range(3))
            used = bd is not None and bool((bd[name] & b[0]).any())
            print(f"  {name:5s} at ({b[1][0]:6.0f}, {b[1][1]:6.0f}) px, {b[2]:6d} px, "
                  f"median HSV ({h}, {s}, {v}){'  <- used' if used else ''}")
            cv2.putText(view, f"{name} {b[2]}", tuple(int(x) for x in b[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3)
    for pc, gap in cands["used"]:
        print(f"  pink at ({pc[0]:.0f}, {pc[1]:.0f}) with green behind it: inner edges "
              f"{gap:.1f} mm apart (expected {BAND_GAP_MM} +-{GAP_TOL:.0%})")
    if bd is None:
        print("No band pair found")
    else:
        m = measure_bands(frame, bg, np.zeros(frame.shape[:2], np.uint8), K, dist, H)
        draw(view, m, {"found": False}, "band check", 0)
        print(f"Band pair found: inner edges {bd['gap_mm']:.1f} mm apart")
    cv2.imwrite(str(path), view)
    print(f"Wrote {path}")


# ---------------------------------------------------------------- results

def angle_deg(v):
    return float(np.degrees(np.arctan2(v[1], v[0])))


MM_COLS = ["x_mm", "y_mm", "length_mm", "nose_x_mm", "nose_y_mm", "rear_x_mm", "rear_y_mm",
           "fin_x_mm", "fin_y_mm"]


def band_scale(rows, use):
    """Rescale mm columns by the run's median 207.5 / band_gap_mm. Returns the summary entries."""
    gaps = np.array([r["band_gap_mm"] for r in rows if r.get("method") == "bands"
                     and not r["edge"]])
    if len(gaps) < 10:
        return {}
    factor = BAND_GAP_MM / float(np.median(gaps))
    s = {"band_gap_mm_median": round(float(np.median(gaps)), 1),
         "band_gap_mm_p5_p95": [round(float(x), 1) for x in np.percentile(gaps, [5, 95])],
         "band_scale_factor": round(factor, 4)}
    if not use:
        s["band_scale_applied"] = False
    elif abs(factor - 1) > BAND_SCALE_LIMIT:
        s["band_scale_applied"] = False
        print(f"WARNING: band gap reads {np.median(gaps):.1f} mm, not {BAND_GAP_MM}; that's more "
              f"than {BAND_SCALE_LIMIT:.0%} off, so it isn't applied. Check the overlay.")
    else:
        s["band_scale_applied"] = True
        for r in rows:
            for k in MM_COLS:
                if k in r:
                    r[k] *= factor
    return s


def summarize(rows, period_s):
    t = np.array([r["t_s"] for r in rows])
    found = np.array([r["found"] for r in rows], bool)
    fin = np.array([r["fin_found"] for r in rows], bool)
    bands = np.array([r.get("method") == "bands" for r in rows], bool)
    s = {"frames": len(rows), "duration_s": round(float(t[-1] - t[0]), 2) if len(t) > 1 else 0,
         "body_found_percent": round(100 * found.mean(), 1),
         "bands_found_percent": round(100 * bands.mean(), 1),
         "fin_found_percent": round(100 * fin.mean(), 1),
         "cut_off_frames": sum(r["cut_row"] != "" for r in rows)}
    # Bands and dark hull put the body center in slightly different places, so when most frames
    # have bands, position and length come from those frames only
    use = bands if bands.mean() >= 0.5 else found
    s["position_from"] = "bands" if bands.mean() >= 0.5 else "bands+dark"
    if use.sum() > 10:
        L = np.array([r["length_mm"] for r, u in zip(rows, use) if u and not r["edge"]])
        if len(L):
            s["body_length_mm_median"] = round(float(np.median(L)), 1)
        # Mean speed = net displacement / time (raw path length also given; it includes jitter)
        xy = np.array([[r["x_mm"], r["y_mm"]] for r, u in zip(rows, use) if u])
        tf = t[use]
        path = np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))
        net = np.linalg.norm(xy[-1] - xy[0])
        s["net_displacement_mm"] = round(float(net), 1)
        s["mean_speed_mm_s"] = round(float(net / (tf[-1] - tf[0])), 1) if tf[-1] > tf[0] else None
        s["path_length_raw_mm"] = round(float(path), 1)
        if "body_length_mm_median" in s and s["mean_speed_mm_s"] is not None:
            s["mean_speed_body_lengths_s"] = round(s["mean_speed_mm_s"]
                                                   / s["body_length_mm_median"], 3)
    if fin.sum() > 30:
        # Tail-beat frequency from the tail angle, resampled evenly in time
        tt, ang = t[fin], np.array([r["tail_deg"] for r in rows if r["fin_found"]])
        grid = np.arange(tt[0], tt[-1], 1 / 30)
        a = np.interp(grid, tt, ang)
        a = a - a.mean()
        spec = np.abs(np.fft.rfft(a * np.hanning(len(a))))
        freqs = np.fft.rfftfreq(len(a), 1 / 30)
        band = freqs > 0.2
        f_peak = float(freqs[band][np.argmax(spec[band])])
        s["tail_beat_hz"] = round(f_peak, 3)
        if period_s:
            s["commanded_hz"] = round(1 / period_s, 3)
        s["tail_deg_mean"] = round(float(ang.mean()), 1)
        lo, hi = np.percentile(ang, [5, 95])
        s["tail_deg_amplitude_p5_p95"] = round(float((hi - lo) / 2), 1)
    return s


def add_speeds(rows, s, period_s):
    """speed_mm_s / fwd_speed_mm_s per frame: body-center displacement over one tail beat
    (centered on the frame), and its component along the heading. Averaging over a whole beat
    removes the side-to-side wobble each beat adds. Adds their median and 90th percentile to s."""
    T = 1 / s["tail_beat_hz"] if s.get("tail_beat_hz") else period_s or 1.0
    use_bands = s.get("position_from") == "bands"
    idx = [k for k, r in enumerate(rows)
           if r["found"] and (r["method"] == "bands" or not use_bands)]
    if len(idx) < 10:
        return
    t = np.array([rows[k]["t_s"] for k in idx])
    xy = np.array([[rows[k]["x_mm"], rows[k]["y_mm"]] for k in idx])
    sp, fw = [], []
    for j, k in enumerate(idx):
        a = np.searchsorted(t, t[j] - T / 2)
        b = np.searchsorted(t, t[j] + T / 2, side="right") - 1
        if t[j] - t[a] < 0.4 * T or t[b] - t[j] < 0.4 * T:
            continue                     # not a whole beat of data around this frame
        v = (xy[b] - xy[a]) / (t[b] - t[a])
        h = np.radians(rows[k]["heading_deg"])
        rows[k]["speed_mm_s"] = float(np.linalg.norm(v))
        rows[k]["fwd_speed_mm_s"] = float(v @ [np.cos(h), np.sin(h)])
        sp.append(rows[k]["speed_mm_s"])
        fw.append(rows[k]["fwd_speed_mm_s"])
    if sp:
        s["speed_window_s"] = round(T, 3)
        s["speed_mm_s_median"] = round(float(np.median(sp)), 1)
        s["speed_mm_s_p90"] = round(float(np.percentile(sp, 90)), 1)
        s["fwd_speed_mm_s_median"] = round(float(np.median(fw)), 1)
        s["fwd_speed_mm_s_p90"] = round(float(np.percentile(fw, 90)), 1)
        if s.get("body_length_mm_median"):
            s["fwd_speed_body_lengths_s_p90"] = round(s["fwd_speed_mm_s_p90"]
                                                      / s["body_length_mm_median"], 3)


def draw(view, m, row, run_name, t):
    p = lambda v: tuple(int(round(x)) for x in v)
    if m is not None:
        if m["method"] == "bands":
            cv2.drawContours(view, m["green_contour"], -1, (0, 255, 0), 3)
            cv2.drawContours(view, m["pink_contour"], -1, (255, 0, 255), 3)
            perp = np.array([-m["nose_dir"][1], m["nose_dir"][0]]) * m["half_w"] * 1.3
            for q in (m["green_in"], m["pink_in"]):
                cv2.line(view, p(q - perp), p(q + perp), (255, 255, 255), 3)
        else:
            cv2.drawContours(view, m["contour"], -1, (0, 255, 0), 3)
        cv2.line(view, p(m["rear"]), p(m["nose"]), (255, 255, 0), 3)
        cv2.circle(view, p(m["c"]), 8, (255, 255, 0), -1)
        cv2.circle(view, p(m["nose"]), 12, (0, 0, 255), -1)
        if m["fin"] is not None:
            cv2.drawContours(view, m["fin_contour"], -1, (0, 165, 255), 3)
            cv2.line(view, p(m["rear"]), p(m["fin"]), (0, 165, 255), 3)
    label = f"{run_name} t={t:6.2f}s"
    if row["found"]:
        label += f"  [{row['method']}]  heading {row['heading_deg']:6.1f}"
        if row["method"] == "bands":
            label += f"  gap {row['band_gap_mm']:5.1f}mm"
        if row["fin_found"]:
            label += f"  tail {row['tail_deg']:+6.1f}"
    else:
        label += "  NOT FOUND"
    cv2.putText(view, label, (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 255, 255), 4)


# The lab laptop powers itself off under heavy CPU load (3 times on 2026-12-19, with the fans
# reading 0 RPM), so tracking stays on one core and pauses to cool down
HOT_C, COOL_C = 72, 60


def cpu_temp_file():
    for d in Path("/sys/class/hwmon").glob("hwmon*"):
        if (d / "name").read_text().strip() in ("k10temp", "coretemp"):
            return d / "temp1_input"
    return None


def cool_down(temp_file):
    """If the CPU is at HOT_C or more, wait until it's back at COOL_C (at most a minute)."""
    read = lambda: int(temp_file.read_text()) / 1000
    if temp_file is None or read() < HOT_C:
        return
    for _ in range(200):
        time.sleep(0.3)
        if read() <= COOL_C:
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", help="run folder name, e.g. run02")
    parser.add_argument("--session", help="default: the latest session")
    parser.add_argument("--video", default="raw.mp4",
                        help="video in the run folder to track (default raw.mp4); any other is "
                             "taken as a trimmed copy of raw.mp4 and tracked whole")
    parser.add_argument("--no-video", action="store_true", help="skip overlay.mp4")
    parser.add_argument("--no-bands", action="store_true",
                        help="ignore the painted bands (dark-hull tracking only)")
    parser.add_argument("--no-band-scale", action="store_true",
                        help="keep the session's mm/px instead of rescaling by the band gap")
    parser.add_argument("--band-check", type=int, metavar="N",
                        help="only save <run>/band_check.png for frame N of the video (counted "
                             "from the start frame) with the band colors marked, and print the "
                             "blobs found; for tuning GREEN_HSV / PINK_HSV")
    args = parser.parse_args()
    temp_file = cpu_temp_file()
    os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "threads;1")
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})

    root, run, meta, start, times, bg, H, scale = load_run(args)
    if args.video == "raw.mp4":
        first_raw, skip = 0, start
    else:
        first_raw, skip = crop_offset(run, args.video, meta), 0
        start = first_raw
    cap = cv2.VideoCapture(str(run / args.video))
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    K, dist = load_lens(resolution=(w, h))
    last = first_raw + int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) - 1
    if last >= len(times):
        sys.exit(f"{args.video} runs past the end of frames.csv; is it from this run?")

    if args.band_check is not None:
        cap.set(cv2.CAP_PROP_POS_FRAMES, skip + args.band_check)
        ok, frame = cap.read()
        if not ok:
            sys.exit(f"No frame {args.band_check}")
        band_check(frame, bg, K, dist, H, run / "band_check.png")
        return

    print(f"{root.name}/{run.name}: {args.video}, raw frames {start}-{last}, scale "
          f"{scale['mm_per_px']:.4f} mm/px at {scale.get('depth_in')} in deep")
    for _ in range(skip):
        cap.grab()
    writer = None
    if not args.no_video:
        writer = cv2.VideoWriter(str(run / "overlay.mp4"), cv2.VideoWriter_fourcc(*'mp4v'), 30,
                                 (w // 2, h // 2))

    rows = []
    prev_dir = None
    i = start
    while True:
        cool_down(temp_file)
        ok, frame = cap.read()
        if not ok:
            break
        t = float(times[i] - times[start])
        cut = cut_row(frame)
        if cut is not None:
            frame[cut:] = bg[cut:]               # nothing below the cut is real
        mask = fish_mask(frame, bg)
        m = None if args.no_bands else measure_bands(frame, bg, mask, K, dist, H)
        if m is None:
            m = measure_dark(mask, prev_dir)
        if m is not None and cut is not None:
            if near_cut(m, cut):
                m = None
            elif m["fin"] is not None and max(c[:, 0, 1].max() for c in m["fin_contour"]) >= cut - 6:
                m["fin"] = None
        row = {"frame": i, "t_s": round(t, 4), "found": m is not None, "method": "",
               "edge": False, "cut_row": "" if cut is None else cut, "fin_found": False}
        if m is not None:
            prev_dir = m["nose_dir"]
            c_mm, nose_mm, rear_mm = to_mm([m["c"], m["nose"], m["rear"]], K, dist, H)
            fwd = nose_mm - rear_mm
            row.update({"method": m["method"], "edge": m["edge"], "x_mm": c_mm[0],
                        "y_mm": c_mm[1], "heading_deg": angle_deg(fwd),
                        "length_mm": float(np.linalg.norm(fwd)),
                        "nose_x_mm": nose_mm[0], "nose_y_mm": nose_mm[1],
                        "rear_x_mm": rear_mm[0], "rear_y_mm": rear_mm[1]})
            if m["method"] == "bands":
                gi, pi = to_mm([m["green_in"], m["pink_in"]], K, dist, H)
                row["band_gap_mm"] = float(np.linalg.norm(pi - gi))
            if m["fin"] is not None:
                fin_mm = to_mm([m["fin"]], K, dist, H)[0]
                back, to_fin = -fwd, fin_mm - rear_mm
                tail = np.degrees(np.arctan2(back[0] * to_fin[1] - back[1] * to_fin[0],
                                             back @ to_fin))
                row.update({"fin_found": True, "fin_x_mm": fin_mm[0], "fin_y_mm": fin_mm[1],
                            "tail_deg": float(-tail)})
        rows.append(row)

        if writer is not None:
            view = frame.copy()
            if cut is not None:     # camera glitch: below this line is the empty tank, not video
                cv2.line(view, (0, cut), (w, cut), (0, 0, 255), 4)
                cv2.putText(view, "frame cut off below (camera glitch)", (30, cut - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 255), 3)
            draw(view, m, row, run.name, t)
            writer.write(cv2.resize(view, (w // 2, h // 2), interpolation=cv2.INTER_AREA))
        i += 1
        if (i - start) % 300 == 0:
            print(f"  {i - start} frames")

    cap.release()
    if writer is not None:
        writer.release()
    if not rows:
        sys.exit("No frames after the start frame")

    bs = band_scale(rows, not args.no_band_scale)
    s = summarize(rows, meta.get("gait", {}).get("period_s"))
    add_speeds(rows, s, meta.get("gait", {}).get("period_s"))
    s.update(bs)
    cols = ["frame", "t_s", "found", "method", "edge", "x_mm", "y_mm", "heading_deg",
            "length_mm", "nose_x_mm", "nose_y_mm", "rear_x_mm", "rear_y_mm", "band_gap_mm",
            "speed_mm_s", "fwd_speed_mm_s", "fin_found", "fin_x_mm", "fin_y_mm", "tail_deg",
            "cut_row"]
    with open(run / "track.csv", "w") as f:
        f.write(",".join(cols) + "\n")
        for r in rows:
            vals = []
            for k in cols:
                v = r.get(k, "")
                vals.append(str(int(v)) if isinstance(v, bool)
                            else f"{v:.3f}" if isinstance(v, float) else str(v))
            f.write(",".join(vals) + "\n")

    mm_per_px = scale["mm_per_px"] * (bs["band_scale_factor"] if bs.get("band_scale_applied")
                                      else 1)
    s.update({"video": args.video, "scale_mm_per_px": round(mm_per_px, 4),
              "scale_depth_in": scale.get("depth_in"), "fish_depth_in": meta.get("fish_depth_in"),
              "start_frame": start})
    (run / "summary.json").write_text(json.dumps(s, indent=2) + "\n")
    print(json.dumps(s, indent=2))
    print(f"Wrote {run.relative_to(SESSIONS)}/: track.csv, summary.json"
          + ("" if args.no_video else ", overlay.mp4"))


if __name__ == "__main__":
    main()
