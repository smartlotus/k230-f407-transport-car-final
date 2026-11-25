"""Arm-camera intrinsic calibration (fx, fy, cx, cy, k1, k2) with OpenCV.

    python -B -m host.tools.calib_camera --images DIR --pattern 9x6 \
        --square-mm 25 [--output patch.json]
    python -B -m host.tools.calib_camera --corners corners.json \
        --pattern 9x6 --square-mm 25 [--output patch.json]

--images points at a directory of chessboard pictures (any resolution with a
16:9 aspect ratio); --corners takes a JSON list of detected corner sets
[{"width": W, "height": H, "corners": [[x, y], ...]}, ...] with pattern_w *
pattern_h points in row-major order. --pattern WxH is the inner-corner count,
--square-mm the square pitch.

The solve uses cv2.calibrateCamera with tangential distortion and k3 fixed to
zero (the contract model has only k1, k2). Intrinsics are then scaled to the
640x360 source image, pixel centers on integer coordinates:
fx' = fx/s, cx' = (cx+0.5)/s - 0.5 (y likewise), s = source width / 640.

Output: a config patch JSON for config/camera_arm.json plus RMS, per-image
residuals and rejected images. Requires numpy and opencv-python-headless; a
missing dependency is a clear CLI error and the tests skip.
"""
import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SRC_W, SRC_H = 640.0, 360.0
REJECT_RMS_FACTOR = 3.0
REJECT_RMS_MIN_PX = 1.0


class CalibError(ValueError):
    pass


def _cv():
    try:
        import cv2
        import numpy as np
    except ImportError as error:
        raise CalibError("calib_camera needs numpy and opencv-python-headless "
                         "(see requirements-host.txt): %s" % error)
    return cv2, np


def board_object_points(pattern, square_mm):
    """(cols, rows) inner corners on the z=0 plane, row-major, mm."""
    cols, rows = pattern
    import numpy as np
    pts = np.zeros((cols * rows, 3), dtype=np.float64)
    k = 0
    for r in range(rows):
        for c in range(cols):
            pts[k] = (c * square_mm, r * square_mm, 0.0)
            k += 1
    return pts


def detect_corners(image_path, pattern):
    """findChessboardCorners + cornerSubPix; None when not found."""
    cv2, np = _cv()
    img = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None
    found, corners = cv2.findChessboardCorners(img, pattern,
                                             cv2.CALIB_CB_ADAPTIVE_THRESH
                                             | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners = cv2.cornerSubPix(img, corners, (11, 11), (-1, -1), criteria)
    return {"width": int(img.shape[1]), "height": int(img.shape[0]),
            "corners": corners.reshape(-1, 2).tolist()}


def load_corner_sets(path):
    """JSON [{"width","height","corners":[[x,y],...]}] -> same dicts validated."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    views = data.get("views", data) if isinstance(data, dict) else data
    if not isinstance(views, list) or not views:
        raise CalibError("corners JSON needs a non-empty list of views")
    out = []
    for i, view in enumerate(views):
        try:
            w, h = int(view["width"]), int(view["height"])
            corners = view["corners"]
        except (KeyError, TypeError, ValueError):
            raise CalibError("corners view %d needs width,height,corners" % i)
        if not corners or any(len(c) != 2 for c in corners):
            raise CalibError("corners view %d malformed" % i)
        out.append({"width": w, "height": h, "corners": corners})
    return out


def _aspect_ok(w, h):
    return abs(w / h - 16.0 / 9.0) < 0.02


def calibrate_corners(views, pattern, square_mm, reject_outliers=True):
    """Solve intrinsics from detected corner sets; returns result dict.

    views: [{"width","height","corners":[[x,y],...]}] with len(corners) ==
    pattern_w * pattern_h. Returns camera intrinsics at 640x360 plus stats.
    """
    cv2, np = _cv()
    npts = pattern[0] * pattern[1]
    # OpenCV's calibration interface requires Point3f and Point2f arrays.
    obj = board_object_points(pattern, square_mm).astype(np.float32)
    good, rejected = [], []
    for i, view in enumerate(views):
        w, h = view["width"], view["height"]
        if not _aspect_ok(w, h):
            rejected.append({"index": i, "reason": "aspect %.4g not 16:9"
                             % (w / h)})
            continue
        corners = view["corners"]
        if len(corners) != npts:
            rejected.append({"index": i, "reason": "corner count %d != %d"
                             % (len(corners), npts)})
            continue
        good.append((i, view))
    if len(good) < 3:
        raise CalibError("need at least 3 usable views, got %d" % len(good))

    def solve(subset):
        obj_pts, img_pts, sizes = [], [], []
        for _i, view in subset:
            obj_pts.append(obj)
            img_pts.append(np.asarray(view["corners"], dtype=np.float32)
                           .reshape(-1, 1, 2))
            sizes.append((view["width"], view["height"]))
        # All views must share one image size for calibrateCamera.
        if len(set(sizes)) != 1:
            raise CalibError("all views must have the same width/height")
        flags = cv2.CALIB_ZERO_TANGENT_DIST
        for name in ("CALIB_FIX_K3", "CALIB_FIX_K4", "CALIB_FIX_K5",
                     "CALIB_FIX_K6"):
            flags |= getattr(cv2, name, 0)
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
            obj_pts, img_pts, sizes[0], None, None, flags=flags)
        # Per-image reprojection RMS in pixels.
        per = []
        for j, ((_i, view), ov, iv) in enumerate(zip(subset, obj_pts, img_pts)):
            proj, _ = cv2.projectPoints(ov, rvecs[j], tvecs[j], K, dist)
            err = np.linalg.norm(proj.reshape(-1, 2)
                                 - iv.reshape(-1, 2), axis=1)
            per.append({"index": subset[j][0],
                        "rms_px": float(np.sqrt(np.mean(err * err))),
                        "max_px": float(np.max(err))})
        return rms, K, dist, per

    rms, K, dist, per_image = solve(good)
    if reject_outliers and len(per_image) >= 4:
        med = sorted(v["rms_px"] for v in per_image)[len(per_image) // 2]
        cutoff = max(REJECT_RMS_MIN_PX, REJECT_RMS_FACTOR * med)
        keep = [g for g, v in zip(good, per_image)
                if v["rms_px"] <= cutoff]
        if len(keep) >= 3 and len(keep) < len(good):
            for g, v in zip(good, per_image):
                if v["rms_px"] > cutoff:
                    rejected.append({"index": g[0],
                                     "reason": "reprojection rms %.3g px"
                                               % v["rms_px"]})
            good = keep
            rms, K, dist, per_image = solve(good)
    return {"rms_native": float(rms), "K_native": K.tolist(),
            "dist_native": dist.reshape(-1).tolist(),
            "width": good[0][1]["width"], "height": good[0][1]["height"],
            "per_image": per_image, "rejected": rejected}


def scale_intrinsics(K, dist, src_w, src_h, dst_w=SRC_W, dst_h=SRC_H):
    """640x360 intrinsics: fx'=fx/s, cx'=(cx+0.5)/s-0.5, per-axis s."""
    sx, sy = src_w / dst_w, src_h / dst_h
    fx, fy = K[0][0] / sx, K[1][1] / sy
    cx = (K[0][2] + 0.5) / sx - 0.5
    cy = (K[1][2] + 0.5) / sy - 0.5
    # k1,k2 are functions of normalized coords: unchanged by pixel scaling.
    k1 = float(dist[0]) if len(dist) > 0 else 0.0
    k2 = float(dist[1]) if len(dist) > 1 else 0.0
    return {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "k1": k1, "k2": k2}


def build_patch(intr, rms_px):
    note = "calib_camera.py"
    keys = (("fx", "fx_px"), ("fy", "fy_px"), ("cx", "cx_px"),
            ("cy", "cy_px"), ("k1", "k1"), ("k2", "k2"))
    unit = {"fx_px": "px", "fy_px": "px", "cx_px": "px", "cy_px": "px",
            "k1": "", "k2": ""}
    leaves = {}
    for src, dst in keys:
        leaves[dst] = {"value": intr[src], "unit": unit[dst],
                       "source": "CALIBRATED", "note": note}
    return {"camera_arm": leaves,
            "stats": {"rms_px": rms_px}}


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = cli.add_mutually_exclusive_group(required=True)
    src.add_argument("--images", help="directory of chessboard images")
    src.add_argument("--corners", help="JSON of detected corner sets")
    cli.add_argument("--pattern", default="9x6",
                     help="inner corners WxH (default 9x6)")
    cli.add_argument("--square-mm", type=float, default=25.0)
    cli.add_argument("--output", help="write result JSON here (default stdout)")
    args = cli.parse_args(argv)
    try:
        try:
            cols, rows = (int(v) for v in args.pattern.lower().split("x"))
        except ValueError:
            raise CalibError("--pattern must look like 9x6")
        if cols < 2 or rows < 2:
            raise CalibError("--pattern needs at least 2x2 inner corners")
        if args.corners:
            views = load_corner_sets(args.corners)
        else:
            folder = Path(args.images)
            if not folder.is_dir():
                raise CalibError("--images is not a directory: %s" % folder)
            exts = {".png", ".jpg", ".jpeg", ".bmp", ".pgm", ".tif", ".tiff"}
            files = sorted(p for p in folder.iterdir()
                           if p.suffix.lower() in exts)
            views, rejected = [], []
            for path in files:
                view = detect_corners(path, (cols, rows))
                if view is None:
                    rejected.append({"file": path.name,
                                     "reason": "chessboard not found"})
                else:
                    views.append(view)
            if rejected:
                print("rejected %d image(s): %s"
                      % (len(rejected), ", ".join(r["file"]
                                                   for r in rejected)),
                      file=sys.stderr)
        result = calibrate_corners(views, (cols, rows), args.square_mm)
        intr = scale_intrinsics(result["K_native"], result["dist_native"],
                                result["width"], result["height"])
        out = {"patch": build_patch(intr, result["rms_native"]),
               "intrinsics_640x360": intr,
               "width": result["width"], "height": result["height"],
               "per_image": result["per_image"], "rejected": result["rejected"]}
        text = json.dumps(out, indent=1) + "\n"
        if args.output:
            Path(args.output).write_text(text, encoding="utf-8")
        else:
            sys.stdout.write(text)
        return 0
    except (CalibError, OSError, ValueError) as error:
        print("calib_camera: %s" % error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
