"""Teach the arm TCP geometry from measured landing points (stdlib only).

Input JSON: {"samples": [{"theta_deg": ..., "slide_mm": ..., "x_mm": ...,
"y_mm": ...}, ...]} where (x_mm, y_mm) is the measured TCP landing point in
the body frame. The model is linear in the unknowns, solved by least squares:

    tcp = pivot + (r_cam + tcp_out + s) * u(theta) + tcp_lat * n(theta)

Default unknowns: r0 = r_cam + tcp_out and tcp_lat (pivot from vehicle.json).
--solve-pivot also solves pivot_x_mm/pivot_y_mm and requires the sample thetas
to span at least 60 degrees. Fewer than 4 samples is an error.

Output: a config patch JSON (leaf-shaped, source CALIBRATED) plus residual
statistics (rms / p95 / max of the landing-point errors) on stdout or --output.
"""
import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_VEHICLE = ROOT / "config" / "vehicle.json"
MIN_SAMPLES = 4
MIN_PIVOT_SPAN_DEG = 60.0


def _u_n(theta_rad):
    s, c = math.sin(theta_rad), math.cos(theta_rad)
    return (-s, c), (c, s)  # arm direction u, lateral n


def _rows(samples, solve_pivot):
    """Build (coefficients, rhs) rows; 2 equations per sample."""
    rows = []
    for smp in samples:
        theta = math.radians(smp["theta_deg"])
        slide = smp["slide_mm"]
        (ux, uy), (nx, ny) = _u_n(theta)
        if solve_pivot:
            # pivot + r0*u + lat*n = measured - s*u
            rows.append(([1.0, 0.0, ux, nx],
                         smp["x_mm"] - slide * ux))
            rows.append(([0.0, 1.0, uy, ny],
                         smp["y_mm"] - slide * uy))
        else:
            # r0*u + lat*n = measured - pivot - s*u  (pivot known)
            rows.append(([ux, nx],
                         smp["x_mm"] - PIVOT[0] - slide * ux))
            rows.append(([uy, ny],
                         smp["y_mm"] - PIVOT[1] - slide * uy))
    return rows


def _solve_normal(rows, n):
    """Least squares via normal equations with partial-pivot elimination."""
    ata = [[0.0] * n for _ in range(n)]
    atb = [0.0] * n
    for coeffs, rhs in rows:
        for i in range(n):
            atb[i] += coeffs[i] * rhs
            for j in range(n):
                ata[i][j] += coeffs[i] * coeffs[j]
    # Gaussian elimination with partial pivoting.
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(ata[r][col]))
        if abs(ata[pivot][col]) < 1e-12:
            raise ValueError("singular normal equations (degenerate sample set)")
        ata[col], ata[pivot] = ata[pivot], ata[col]
        atb[col], atb[pivot] = atb[pivot], atb[col]
        for r in range(col + 1, n):
            f = ata[r][col] / ata[col][col]
            for c in range(col, n):
                ata[r][c] -= f * ata[col][c]
            atb[r] -= f * atb[col]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (atb[r] - sum(ata[r][c] * x[c] for c in range(r + 1, n))) / ata[r][r]
    return x


def _predict(theta_deg, slide_mm, pivot, r0, lat):
    (ux, uy), (nx, ny) = _u_n(math.radians(theta_deg))
    return (pivot[0] + (r0 + slide_mm) * ux + lat * nx,
            pivot[1] + (r0 + slide_mm) * uy + lat * ny)


def _residuals(samples, pivot, r0, lat):
    errs = []
    for smp in samples:
        px, py = _predict(smp["theta_deg"], smp["slide_mm"], pivot, r0, lat)
        errs.append(math.hypot(px - smp["x_mm"], py - smp["y_mm"]))
    return errs


def _percentile(values, q):
    ordered = sorted(values)
    pos = (len(ordered) - 1) * q / 100.0
    low = int(pos)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (pos - low)


PIVOT = (0.0, 0.0)  # set in main() from vehicle.json unless --solve-pivot


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="samples JSON")
    parser.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE,
                        help="vehicle.json for pivot/camera_radius (default config/vehicle.json)")
    parser.add_argument("--solve-pivot", action="store_true",
                        help="also solve pivot_x_mm/pivot_y_mm (theta span >= 60 deg)")
    parser.add_argument("--output", type=Path, default=None,
                        help="write the patch JSON here (stdout otherwise)")
    args = parser.parse_args(argv)

    data = json.loads(args.input.read_text(encoding="utf-8"))
    samples = data.get("samples")
    if not isinstance(samples, list) or len(samples) < MIN_SAMPLES:
        raise SystemExit("need at least %d samples" % MIN_SAMPLES)
    for smp in samples:
        for key in ("theta_deg", "slide_mm", "x_mm", "y_mm"):
            if not isinstance(smp.get(key), (int, float)) or not math.isfinite(smp[key]):
                raise SystemExit("sample missing finite %s" % key)

    veh = json.loads(args.vehicle.read_text(encoding="utf-8"))
    arm = veh.get("arm", {})

    global PIVOT
    PIVOT = (float(arm["pivot_x_mm"]["value"]), float(arm["pivot_y_mm"]["value"]))
    camera_radius = float(arm["camera_radius_mm"]["value"])

    thetas = [smp["theta_deg"] for smp in samples]
    if args.solve_pivot and max(thetas) - min(thetas) < MIN_PIVOT_SPAN_DEG:
        raise SystemExit("theta span %.1f deg < %.0f deg; cannot solve pivot"
                         % (max(thetas) - min(thetas), MIN_PIVOT_SPAN_DEG))

    rows = _rows(samples, args.solve_pivot)
    n_unknown = 4 if args.solve_pivot else 2
    try:
        sol = _solve_normal(rows, n_unknown)
    except ValueError as e:
        raise SystemExit(str(e))
    if args.solve_pivot:
        pivot = (sol[0], sol[1])
        r0, lat = sol[2], sol[3]
    else:
        pivot = PIVOT
        r0, lat = sol

    errs = _residuals(samples, pivot, r0, lat)
    stats = {
        "samples": len(samples),
        "r0_mm": r0, "tcp_lat_mm": lat,
        "pivot_mm": list(pivot) if args.solve_pivot else None,
        "residual_rms_mm": math.sqrt(sum(e * e for e in errs) / len(errs)),
        "residual_p95_mm": _percentile(errs, 95),
        "residual_max_mm": max(errs),
    }

    note = "teach_arm.py least squares from %d measured landing points" % len(samples)
    patch = {"vehicle": {"arm": {
        "tcp_outward_mm": {"value": r0 - camera_radius, "unit": "mm",
                           "source": "CALIBRATED", "note": note},
        "tcp_lateral_mm": {"value": lat, "unit": "mm",
                           "source": "CALIBRATED", "note": note}}}}
    if args.solve_pivot:
        patch["vehicle"]["arm"]["pivot_x_mm"] = {
            "value": pivot[0], "unit": "mm", "source": "CALIBRATED", "note": note}
        patch["vehicle"]["arm"]["pivot_y_mm"] = {
            "value": pivot[1], "unit": "mm", "source": "CALIBRATED", "note": note}

    text = json.dumps({"patch": patch, "stats": stats}, indent=1, sort_keys=True)
    if args.output:
        args.output.write_text(text + "\n", encoding="utf-8")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
