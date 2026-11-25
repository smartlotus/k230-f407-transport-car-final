"""Arm-camera extrinsic calibration from ground-grid correspondences.

    python -B -m host.tools.calib_extrinsic views.json [--intrinsics file.json]
        [--solve-pivot] [--output patch.json]

Input JSON: {"views": [{"theta_deg": ..., "height_mm": ..., "points":
[{"u": ..., "v": ..., "x_mm": ..., "y_mm": ..., "z_mm": 0}, ...]}, ...]}
with u,v source-image pixels (640x360, not 0.1 px units) and x_mm,y_mm body
coordinates. Intrinsics come from config/camera_arm.json unless --intrinsics
gives a JSON with fx,fy,cx,cy,k1,k2 (and optionally mount).

Solved quantities: the 3x3 installation rotation mount, r_cam, e_lat and the
shared height offset dh (true height = given height_mm + dh). --solve-pivot
adds pivot_x_mm/pivot_y_mm and requires at least two views whose theta differ
by >= 30 deg. Method: Levenberg-Marquardt on pixel reprojection error through
the contract forward model (docs/contracts/camera-model.md section 4,
host.ref.camera.body_to_pixel, distortion included), numerical Jacobian.

Output: a config patch JSON plus residual statistics on stdout (or --output).
Pure functions live above main() so tests call them directly; standard library
only.
"""
import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from host.ref import camera as camref

DEG = math.pi / 180.0
PIVOT_MIN_SEPARATION_DEG = 30.0
MIN_POINTS_PER_VIEW = 4
COLLINEAR_RATIO = 1e-6
MAX_ITER = 80


class CalibError(ValueError):
    pass


# --------------------------------------------------------------------------
# small matrix helpers (row-major 3x3 as flat lists of 9)
# --------------------------------------------------------------------------

def rodrigues(w):
    """Rotation vector (axis * angle, rad) -> 3x3 row-major list."""
    x, y, z = w
    angle = math.sqrt(x * x + y * y + z * z)
    if angle < 1e-15:
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    x, y, z = x / angle, y / angle, z / angle
    c, s, C = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
            y * x * C + z * s, c + y * y * C, y * z * C - x * s,
            z * x * C - y * s, z * y * C + x * s, c + z * z * C]


def mat_mul(a, b):
    return [sum(a[3 * i + k] * b[3 * k + j] for k in range(3))
            for i in range(3) for j in range(3)]


def mat_vec_t(m, v):
    """m^T * v for row-major m."""
    return [m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
            m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
            m[2] * v[0] + m[5] * v[1] + m[8] * v[2]]


def rotation_angle_deg(a, b):
    """Geodesic angle between rotations a and b, in degrees."""
    # trace(a^T b) = sum of elementwise products for row-major matrices
    tr = sum(x * y for x, y in zip(a, b))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def mount_candidates():
    """Lens straight down, rolled about the optical axis by 0/90/180/270 deg."""
    r0 = [1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0]
    out = []
    for k in range(4):
        a = k * math.pi / 2.0
        c, s = math.cos(a), math.sin(a)
        rz = [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0]
        out.append(mat_mul(r0, rz))
    return out


# --------------------------------------------------------------------------
# input handling and degeneracy checks
# --------------------------------------------------------------------------

def load_views(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return load_views_from_data(data)


def load_views_from_data(data):
    """Validate the {"views": [...]} structure; returns normalized views."""
    views = data.get("views") if isinstance(data, dict) else None
    if not isinstance(views, list) or not views:
        raise CalibError("input needs a non-empty \"views\" list")
    out = []
    for i, view in enumerate(views):
        theta = view.get("theta_deg")
        height = view.get("height_mm")
        points = view.get("points")
        if not isinstance(theta, (int, float)) or not isinstance(height, (int, float)):
            raise CalibError("view %d: theta_deg and height_mm must be numbers" % i)
        if not isinstance(points, list):
            raise CalibError("view %d: points must be a list" % i)
        pts = []
        for j, p in enumerate(points):
            try:
                pts.append({"u": float(p["u"]), "v": float(p["v"]),
                            "x_mm": float(p["x_mm"]), "y_mm": float(p["y_mm"]),
                            "z_mm": float(p.get("z_mm", 0.0))})
            except (KeyError, TypeError, ValueError):
                raise CalibError("view %d point %d: needs u,v,x_mm,y_mm" % (i, j))
        _check_view(i, pts)
        out.append({"theta_deg": float(theta), "height_mm": float(height),
                    "points": pts})
    return out


def _check_view(index, points):
    if len(points) < MIN_POINTS_PER_VIEW:
        raise CalibError("view %d: %d points, need at least %d"
                         % (index, len(points), MIN_POINTS_PER_VIEW))
    xs = [p["x_mm"] for p in points]
    ys = [p["y_mm"] for p in points]
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    syy = sum((y - my) ** 2 for y in ys)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    tr = sxx + syy
    det = sxx * syy - sxy * sxy
    disc = max(0.0, (tr * tr / 4.0) - det)
    lam_min = tr / 2.0 - math.sqrt(disc)
    lam_max = tr / 2.0 + math.sqrt(disc)
    if lam_max <= 0.0 or lam_min / lam_max < COLLINEAR_RATIO:
        raise CalibError("view %d: ground points are (near-)collinear" % index)


def load_intrinsics(path=None):
    """(model, mount_or_None): fx,fy,cx,cy,k1,k2 from config or a JSON file.

    model carries only the five scalars; the caller supplies base mount
    candidates separately so an UNKNOWN mount tries all four roll angles.
    """
    mount = None
    if path:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if "fx" not in data and isinstance(data.get("camera"), dict):
            data = data["camera"]
    else:
        from host.tools.gen_config import load as load_config
        cfg = load_config()
        src = cfg["camera_arm"]
        data = {"fx": src["fx_px"]["value"], "fy": src["fy_px"]["value"],
                "cx": src["cx_px"]["value"], "cy": src["cy_px"]["value"],
                "k1": src["k1"]["value"], "k2": src["k2"]["value"]}
        mount = src["mount"]["value"]
    try:
        model = {"fx": float(data["fx"]), "fy": float(data["fy"]),
                 "cx": float(data["cx"]), "cy": float(data["cy"]),
                 "k1": float(data["k1"]), "k2": float(data["k2"])}
    except (KeyError, TypeError, ValueError):
        raise CalibError("intrinsics need numeric fx,fy,cx,cy,k1,k2 "
                         "(config values are UNKNOWN: pass --intrinsics)")
    if mount is None and path:
        mount = data.get("mount")
    if mount is not None:
        if not camref.mount_is_rotation([float(v) for v in mount]):
            raise CalibError("intrinsics mount is not a valid rotation matrix")
        mount = [float(v) for v in mount]
    return model, mount


def load_vehicle_defaults():
    """pivot/radius/lateral/drive_height from config/vehicle.json (or None)."""
    try:
        from host.tools.gen_config import load as load_config
        cfg = load_config()
        arm = cfg["vehicle"]["arm"]
        get = lambda key: arm[key]["value"]
        return {"pivot_x_mm": get("pivot_x_mm"), "pivot_y_mm": get("pivot_y_mm"),
                "radius_mm": get("camera_radius_mm"),
                "lateral_mm": get("camera_lateral_mm"),
                "drive_height_mm": get("drive_height_mm")}
    except Exception:
        return None


# --------------------------------------------------------------------------
# parameter vector <-> model pieces
# --------------------------------------------------------------------------
# p = [w0, w1, w2, r_cam, e_lat, dh] (+ [pivot_x, pivot_y] with solve_pivot)
# mount = rodrigues(w) @ base_mount ; view height = height_mm + dh.

def _unpack(p, base_mount, solve_pivot):
    w = p[0:3]
    mount = mat_mul(rodrigues(w), base_mount)
    r_cam, e_lat, dh = p[3], p[4], p[5]
    pivot = (p[6], p[7]) if solve_pivot else None
    return mount, r_cam, e_lat, dh, pivot


def _step_sizes(solve_pivot):
    steps = [1e-6, 1e-6, 1e-6, 1e-3, 1e-3, 1e-3]
    if solve_pivot:
        steps += [1e-3, 1e-3]
    return steps


def _predict_px(model, mount, arm, view, point):
    m = dict(model)
    m["mount"] = mount
    r = camref.body_to_pixel(m, arm, view, point["x_mm"], point["y_mm"],
                             point["z_mm"])
    return r


def _residual_vector(p, data, model, base_mount, veh, solve_pivot):
    """predicted - observed pixel residuals, 2 per point."""
    mount, r_cam, e_lat, dh, pivot = _unpack(p, base_mount, solve_pivot)
    res = []
    for view in data:
        arm = {"pivot_x_mm": pivot[0] if pivot else veh["pivot_x_mm"],
               "pivot_y_mm": pivot[1] if pivot else veh["pivot_y_mm"],
               "radius_mm": r_cam, "lateral_mm": e_lat}
        v = {"theta_rad": view["theta_deg"] * DEG,
             "height_mm": view["height_mm"] + dh}
        for pt in view["points"]:
            r = _predict_px(model, mount, arm, v, pt)
            if r is None:
                # Behind the lens: push the residual out strongly but finitely.
                res.extend([1e3 + abs(pt["x_mm"]), 1e3 + abs(pt["y_mm"])])
            else:
                res.append(r[0] - pt["u"])
                res.append(r[1] - pt["v"])
    return res


def _cost(p, data, model, base_mount, veh, solve_pivot):
    r = _residual_vector(p, data, model, base_mount, veh, solve_pivot)
    return sum(v * v for v in r)


def _jacobian(p, data, model, base_mount, veh, solve_pivot):
    """Numerical Jacobian of the residual vector (forward differences)."""
    r0 = _residual_vector(p, data, model, base_mount, veh, solve_pivot)
    n, m = len(r0), len(p)
    J = [[0.0] * m for _ in range(n)]
    steps = _step_sizes(solve_pivot)
    for j in range(m):
        pj = list(p)
        pj[j] += steps[j]
        rj = _residual_vector(pj, data, model, base_mount, veh, solve_pivot)
        inv = 1.0 / steps[j]
        for i in range(n):
            J[i][j] = (rj[i] - r0[i]) * inv
    return r0, J


def _solve_linear(A, b):
    """Gaussian elimination with partial pivoting; A is n x n (list of lists)."""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-18:
            raise CalibError("singular normal equations")
        M[col], M[piv] = M[piv], M[col]
        for r in range(col + 1, n):
            f = M[r][col] / M[col][col]
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / M[r][r]
    return x


def _normal_eq(r, J):
    n, m = len(r), len(J[0])
    A = [[0.0] * m for _ in range(m)]
    g = [0.0] * m
    for i in range(n):
        ri = r[i]
        Ji = J[i]
        for a in range(m):
            g[a] += Ji[a] * ri
            Ja = Ji[a]
            row = A[a]
            for b in range(a, m):
                row[b] += Ja * Ji[b]
    for a in range(m):
        for b in range(a):
            A[a][b] = A[b][a]
    return A, g


def gauss_newton(p0, data, model, base_mount, veh, solve_pivot):
    """Levenberg-damped Gauss-Newton; returns (p, cost, iterations)."""
    p = list(p0)
    cost = _cost(p, data, model, base_mount, veh, solve_pivot)
    lam = 1e-3
    iters = 0
    for it in range(MAX_ITER):
        iters = it + 1
        r, J = _jacobian(p, data, model, base_mount, veh, solve_pivot)
        A, g = _normal_eq(r, J)
        improved = False
        for _ in range(15):
            Ad = [row[:] for row in A]
            for d in range(len(p)):
                Ad[d][d] += lam * (A[d][d] if abs(A[d][d]) > 1e-12 else 1.0)
            try:
                delta = _solve_linear(Ad, [-v for v in g])
            except CalibError:
                lam *= 10.0
                continue
            pn = [pi + di for pi, di in zip(p, delta)]
            cn = _cost(pn, data, model, base_mount, veh, solve_pivot)
            if cn < cost:
                p, cost = pn, cn
                lam = max(lam / 10.0, 1e-12)
                improved = True
                break
            lam *= 10.0
        if not improved:
            break
        if max(abs(d) for d in delta) < 1e-11:
            break
    return p, cost, iters


def _percentile(values, q):
    if not values:
        return 0.0
    s = sorted(values)
    k = (len(s) - 1) * q
    f = math.floor(k)
    c = min(f + 1, len(s) - 1)
    return s[f] + (s[c] - s[f]) * (k - f)


def _stats(values):
    if not values:
        return {"rms": 0.0, "p95": 0.0, "max": 0.0, "count": 0}
    return {"rms": math.sqrt(sum(v * v for v in values) / len(values)),
            "p95": _percentile(values, 0.95),
            "max": max(values), "count": len(values)}


def evaluate(p, data, model, base_mount, veh, solve_pivot):
    """Residual statistics for a solved parameter vector."""
    mount, r_cam, e_lat, dh, pivot = _unpack(p, base_mount, solve_pivot)
    m = dict(model)
    m["mount"] = mount
    per_view = []
    all_px = []
    all_gnd = []
    for view in data:
        arm = {"pivot_x_mm": pivot[0] if pivot else veh["pivot_x_mm"],
               "pivot_y_mm": pivot[1] if pivot else veh["pivot_y_mm"],
               "radius_mm": r_cam, "lateral_mm": e_lat}
        v = {"theta_rad": view["theta_deg"] * DEG,
             "height_mm": view["height_mm"] + dh}
        px_err, gnd_err = [], []
        for pt in view["points"]:
            pred = _predict_px(model, mount, arm, v, pt)
            if pred is None:
                px_err.append(float("inf"))
                continue
            px_err.append(math.hypot(pred[0] - pt["u"], pred[1] - pt["v"]))
            back = camref.pixel_to_body(m, arm, v, pt["u"], pt["v"], pt["z_mm"])
            if back is not None:
                gnd_err.append(math.hypot(back[0] - pt["x_mm"],
                                          back[1] - pt["y_mm"]))
        all_px.extend(px_err)
        all_gnd.extend(gnd_err)
        per_view.append({"theta_deg": view["theta_deg"],
                         "pixel": _stats(px_err), "ground_mm": _stats(gnd_err)})
    return {"pixel": _stats(all_px), "ground_mm": _stats(all_gnd),
            "per_view": per_view}


def solve(data, model, veh, base_mounts, solve_pivot=False):
    """Try every base mount, keep the lowest-cost result.

    Returns dict with mount, r_cam, e_lat, dh, pivot (if solved), cost, stats.
    """
    best = None
    for base in base_mounts:
        p0 = [0.0, 0.0, 0.0,
              veh["radius_mm"] if veh["radius_mm"] is not None else 180.0,
              veh["lateral_mm"] if veh["lateral_mm"] is not None else 0.0, 0.0]
        if solve_pivot:
            p0 += [veh["pivot_x_mm"] if veh["pivot_x_mm"] is not None else 0.0,
                   veh["pivot_y_mm"] if veh["pivot_y_mm"] is not None else 0.0]
        p, cost, iters = gauss_newton(p0, data, model, base, veh, solve_pivot)
        if best is None or cost < best[1]:
            best = (p, cost, base, iters)
    p, cost, base, iters = best
    mount, r_cam, e_lat, dh, pivot = _unpack(p, base, solve_pivot)
    stats = evaluate(p, data, model, base, veh, solve_pivot)
    return {"mount": mount, "r_cam": r_cam, "e_lat": e_lat, "dh": dh,
            "pivot": pivot, "cost": cost, "iterations": iters, "stats": stats,
            "base_mount": base}


def check_pivot_views(data):
    """--solve-pivot needs two views with theta separated by >= 30 deg."""
    thetas = sorted(v["theta_deg"] for v in data)
    for i in range(len(thetas)):
        for j in range(i + 1, len(thetas)):
            if abs(thetas[j] - thetas[i]) >= PIVOT_MIN_SEPARATION_DEG:
                return
    raise CalibError("--solve-pivot needs at least two views with theta "
                     "separated by >= %.0f deg" % PIVOT_MIN_SEPARATION_DEG)


def build_patch(result, veh):
    """Config-patch JSON: leaf-shaped entries with source CALIBRATED."""
    note = "calib_extrinsic.py"
    patch = {"camera_arm": {"mount": {"value": result["mount"], "unit": "",
                                      "source": "CALIBRATED", "note": note}},
             "vehicle": {"arm": {
                 "camera_radius_mm": {"value": result["r_cam"], "unit": "mm",
                                      "source": "CALIBRATED", "note": note},
                 "camera_lateral_mm": {"value": result["e_lat"], "unit": "mm",
                                       "source": "CALIBRATED", "note": note}}}}
    if result["pivot"] is not None:
        patch["vehicle"]["arm"]["pivot_x_mm"] = {
            "value": result["pivot"][0], "unit": "mm",
            "source": "CALIBRATED", "note": note}
        patch["vehicle"]["arm"]["pivot_y_mm"] = {
            "value": result["pivot"][1], "unit": "mm",
            "source": "CALIBRATED", "note": note}
    drive = veh.get("drive_height_mm") if veh else None
    if drive is not None:
        patch["vehicle"]["arm"]["drive_height_mm"] = {
            "value": drive + result["dh"], "unit": "mm",
            "source": "CALIBRATED",
            "note": "configured drive height + calibrated offset dh"}
    return patch


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("views", help="JSON with the views/points correspondences")
    cli.add_argument("--intrinsics", help="JSON with fx,fy,cx,cy,k1,k2[,mount]")
    cli.add_argument("--solve-pivot", action="store_true",
                     help="also solve pivot_x_mm/pivot_y_mm (>=2 views, "
                          "theta separated by >=30 deg)")
    cli.add_argument("--output", help="write the result JSON here "
                                       "(default: stdout)")
    args = cli.parse_args(argv)
    try:
        data = load_views(args.views)
        model, known_mount = load_intrinsics(args.intrinsics)
        veh = load_vehicle_defaults() or {
            "pivot_x_mm": None, "pivot_y_mm": None,
            "radius_mm": None, "lateral_mm": None, "drive_height_mm": None}
        base_mounts = [known_mount] if known_mount is not None \
            else mount_candidates()
        if args.solve_pivot:
            check_pivot_views(data)
        result = solve(data, model, veh, base_mounts, args.solve_pivot)
        out = {"patch": build_patch(result, veh),
               "dh_mm": result["dh"], "iterations": result["iterations"],
               "stats": result["stats"]}
        text = json.dumps(out, indent=1, ensure_ascii=False) + "\n"
        if args.output:
            Path(args.output).write_text(text, encoding="utf-8")
        else:
            sys.stdout.write(text)
        return 0
    except (CalibError, OSError, ValueError) as error:
        print("calib_extrinsic: %s" % error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
