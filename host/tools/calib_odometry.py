"""Fit RB-3 chassis calibration from recorded drill runs + tape measurements.

Each record is one drill run at telemetry level 2 (``sim kin --record`` or a
board capture); ``measured`` is the tape-measured final pose relative to the
start pose, in the start frame (x right, y forward, yaw counter-clockwise).

    python -B -m host.tools.calib_odometry runs.json [--output patch.json]
        [--json report.json]

runs.json:
    {"runs": [{"tlm": "drill1-a.tlm",
               "measured": {"x_mm": 4.0, "y_mm": 987.0, "yaw_deg": 0.6}}]}

For a candidate vector (wheel radius scale, lateral scale, half-span scale,
gyro scale) every record is replayed through the real core with the candidate
values configured (``host.tools.replay``) and the believed final pose is
compared to the measured one. Gauss-Newton on numeric derivatives minimises
the weighted residual (1 mm and 0.2 degree equal weight), starting from the
values each record was taken with.

A parameter the given runs cannot determine (lateral scale without a sideways
drill, half-span when heading comes from the gyro alone) is reported under
``not_estimated`` with the reason and never appears as a number.
"""
import argparse
import json
import math
import sys
from pathlib import Path

from host.tools import replay as rp
from host.tools import telemetry as tlm

NOTE = "calib_odometry.py"
PARAMS = ("radius_scale", "lateral_scale", "half_span_scale", "gyro_scale")
# One residual unit: 1 mm of position or 0.2 deg of yaw.
YAW_WEIGHT = 5.0
# A Jacobian column that never moves any residual this far (mm-equivalent
# per unit factor) carries no information.
ID_TOL = 1.0
FD_STEP = 1e-4
MAX_ITER = 20
CONVERGE = 1e-9

_S_X = tlm.S_NAMES.index("x")
_S_Y = tlm.S_NAMES.index("y")
_S_YAW = tlm.S_NAMES.index("yaw")
_S_STATE = tlm.S_NAMES.index("state")
_DONE = tlm.CAR_STATE_NAMES.index("DONE")


class CalibError(Exception):
    pass


def _vehicle_defaults():
    veh = json.loads(Path("config/vehicle.json").read_text())
    w = veh["wheels"]
    return {"radius_mm": float(w["radius_mm"]["value"]),
            "track_mm": float(w["track_mm"]["value"]),
            "wheelbase_mm": float(w["wheelbase_mm"]["value"]),
            "lateral_scale": float(w["lateral_scale"]["value"]),
            "gyro_scale": float(veh["imu"]["gyro_scale"]["value"])}


def _half_span(veh):
    """car_config.c: half_span_mm = (track_mm + wheelbase_mm) * 0.5."""
    return (veh["track_mm"] + veh["wheelbase_mm"]) * 0.5


def _base_factors(prep, veh):
    """The parameter values the record itself ran with (sidecar overrides
    the vehicle defaults)."""
    cfg = (prep["sidecar"].get("configure") or {})
    return {"radius_scale": float(cfg.get("wheels.radius_mm",
                                          veh["radius_mm"])),
            "lateral_scale": float(cfg.get("wheels.lateral_scale",
                                           veh["lateral_scale"])),
            "half_span_scale": float(cfg.get("wheels.half_span_mm",
                                             _half_span(veh))),
            "gyro_scale": float(cfg.get("localizer.gyro_scale",
                                        veh["gyro_scale"]))}


def _overrides(base, theta):
    return {"wheels.radius_mm": base["radius_scale"] * theta[0],
            "wheels.lateral_scale": base["lateral_scale"] * theta[1],
            "wheels.half_span_mm": base["half_span_scale"] * theta[2],
            "localizer.gyro_scale": base["gyro_scale"] * theta[3]}


def _believed_pose(res, name):
    """(x_mm, y_mm, yaw_rad, state) from the last S frame of a replay."""
    s_frames = res["s_frames"]
    if not s_frames:
        raise CalibError("%s: replay produced no S frames" % name)
    fields = s_frames[-1]["s_fields"]
    try:
        state = int(fields[_S_STATE])
        pose = (tlm.bits_f32(fields[_S_X]), tlm.bits_f32(fields[_S_Y]),
                tlm.bits_f32(fields[_S_YAW]))
    except (TypeError, ValueError, IndexError):
        raise CalibError("%s: final S frame is incomplete" % name)
    return pose[0], pose[1], pose[2], state


def _load_runs(runs_path):
    data = json.loads(Path(runs_path).read_text())
    runs = data.get("runs")
    if not isinstance(runs, list) or not runs:
        raise CalibError("%s: needs a non-empty 'runs' list" % runs_path)
    out = []
    for i, entry in enumerate(runs):
        if not isinstance(entry, dict) or "tlm" not in entry:
            raise CalibError("%s: run %d has no 'tlm'" % (runs_path, i))
        meas = entry.get("measured")
        if not isinstance(meas, dict):
            raise CalibError("%s: run %s has no 'measured' pose"
                             % (runs_path, entry["tlm"]))
        try:
            m = (float(meas["x_mm"]), float(meas["y_mm"]),
                 float(meas["yaw_deg"]))
        except (KeyError, TypeError, ValueError):
            raise CalibError("%s: run %s measured needs x_mm/y_mm/yaw_deg"
                             % (runs_path, entry["tlm"]))
        tlm_path = Path(entry["tlm"])
        if not tlm_path.is_absolute():
            tlm_path = Path(runs_path).parent / tlm_path
        out.append({"tlm": str(tlm_path), "measured": m})
    return out


def _prepare(runs, veh):
    """Parse + validate every record once; returns per-run dicts."""
    preps = []
    for run in runs:
        name = run["tlm"]
        if not Path(name).exists():
            raise CalibError("%s: no such record" % name)
        prep = rp.prepare_record(name)
        meta = prep["meta"]
        if meta.get("parse_errors"):
            raise CalibError("%s: %d telemetry parse error(s); corrupt record"
                             % (name, len(meta["parse_errors"])))
        if meta.get("error"):
            raise CalibError("%s: %s" % (name, meta["error"]))
        base = _base_factors(prep, veh)
        preps.append({"prep": prep, "base": base, "measured": run["measured"],
                      "name": name})
    return preps


def _residuals(preps, theta):
    """Weighted residuals over all runs; also returns per-run believed poses.

    The DONE check runs only on the baseline replay (calibrate calls it once
    at theta=1): under a candidate the replayed controller may not have
    reached the end of the recorded mission when the inputs stop, but the
    believed pose still integrates every recorded input, which is what the
    residual compares.
    """
    rows = []
    res = []
    states = []
    for p in preps:
        out = rp.replay_prepared(p["prep"], _overrides(p["base"], theta))
        if out["inject_failed_step"] is not None:
            raise CalibError("%s: replay failed at step %s"
                             % (p["name"], out["inject_failed_step"]))
        x, y, yaw, state = _believed_pose(out, p["name"])
        states.append((p["name"], state))
        mx, my, myaw = p["measured"]
        rows.append([x - mx, y - my,
                     (math.degrees(yaw) - myaw) * YAW_WEIGHT])
        res.extend(rows[-1])
    return res, rows, states


def _jacobian(preps, theta, f0):
    n, m = len(PARAMS), len(f0)
    J = [[0.0] * n for _ in range(m)]
    for j in range(n):
        tp = list(theta)
        tp[j] += FD_STEP
        fp, _r, _s = _residuals(preps, tp)
        for i in range(m):
            J[i][j] = (fp[i] - f0[i]) / FD_STEP
    return J


def _solve(A, b):
    """Gaussian elimination for a small dense system; None if singular."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            return None
        M[col], M[piv] = M[piv], M[col]
        for r in range(col + 1, n):
            f = M[r][col] / M[col][col]
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))) \
            / M[r][r]
    return x


def _std_errors(J_est, resid, n_est):
    """Standard errors from the residual Jacobian (unit-factor scale)."""
    m = len(resid)
    dof = m - n_est
    if dof <= 0:
        return [float("nan")] * n_est
    sigma2 = sum(v * v for v in resid) / dof
    JTJ = [[sum(J_est[i][a] * J_est[i][b] for i in range(m))
            for b in range(n_est)] for a in range(n_est)]
    out = []
    for a in range(n_est):
        inv_col = _solve(JTJ, [1.0 if k == a else 0.0 for k in range(n_est)])
        out.append(math.sqrt(abs(sigma2 * inv_col[a])) if inv_col else
                   float("nan"))
    return out


def calibrate(runs_path):
    runs = _load_runs(runs_path)
    veh = _vehicle_defaults()
    preps = _prepare(runs, veh)

    theta = [1.0, 1.0, 1.0, 1.0]
    r0, rows0, states0 = _residuals(preps, theta)
    for name, state in states0:
        if state != _DONE:
            raise CalibError("%s: drill did not reach DONE (state %s)"
                             % (name, tlm.CAR_STATE_NAMES[state]))
    J = _jacobian(preps, theta, r0)

    # Identifiability: a parameter whose column never moves a residual is
    # not estimable from these runs.
    est = []
    not_est = []
    for j, name in enumerate(PARAMS):
        col = max(abs(J[i][j]) for i in range(len(J)))
        if col >= ID_TOL:
            est.append(j)
        else:
            not_est.append({"parameter": name, "reason":
                            "no run's believed pose responds to %s" % name})
    n_est = len(est)
    n_res = len(r0)
    if n_res < 2 * n_est:
        raise CalibError("only %d residual component(s) for %d estimated "
                         "parameter(s); need at least two runs worth of data "
                         "per parameter" % (n_res, n_est))

    # Gauss-Newton on the estimable subset.
    cur = list(theta)
    for _ in range(MAX_ITER):
        res, _r, _s = _residuals(preps, cur)
        Je = [[J_[j] for j in est] for J_ in _jacobian(preps, cur, res)]
        JTJ = [[sum(Je[i][a] * Je[i][b] for i in range(n_res))
                for b in range(n_est)] for a in range(n_est)]
        JTr = [sum(Je[i][a] * res[i] for i in range(n_res))
               for a in range(n_est)]
        delta = _solve(JTJ, [-v for v in JTr])
        if delta is None:
            raise CalibError("singular fit (parameters not separable on "
                             "these runs)")
        for k, j in enumerate(est):
            cur[j] += delta[k]
        if max(abs(d) for d in delta) < CONVERGE:
            break
    res_f, rows_f, _s = _residuals(preps, cur)
    Jf = _jacobian(preps, cur, res_f)
    Je = [[J_[j] for j in est] for J_ in Jf]
    se = _std_errors(Je, res_f, n_est)

    base = preps[0]["base"]
    fitted = {}
    for k, j in enumerate(est):
        name = PARAMS[j]
        fitted[name] = {"factor": cur[j], "std_error": se[k],
                        "value": base[name] * cur[j]}

    report = {
        "runs": [{"tlm": p["name"], "measured": list(p["measured"]),
                  "residual_before": rows0[i],
                  "residual_after": rows_f[i]}
                 for i, p in enumerate(preps)],
        "rms_before": math.sqrt(sum(v * v for v in r0) / n_res),
        "rms_after": math.sqrt(sum(v * v for v in res_f) / n_res),
        "estimated": fitted,
        "not_estimated": not_est,
    }

    # Absolute patch values from the record bases (first run's base; all
    # runs of one session share it).
    patch = {"vehicle": {"wheels": {}, "imu": {}}}
    pw = patch["vehicle"]["wheels"]
    if "radius_scale" in fitted:
        pw["radius_mm"] = {"value": round(base["radius_scale"]
                                        * fitted["radius_scale"]["factor"], 3),
                           "unit": "mm", "source": "CALIBRATED", "note": NOTE}
    if "lateral_scale" in fitted:
        pw["lateral_scale"] = {"value": round(base["lateral_scale"]
                                            * fitted["lateral_scale"]["factor"],
                                            6),
                               "unit": "", "source": "CALIBRATED",
                               "note": NOTE}
    if "half_span_scale" in fitted:
        f = fitted["half_span_scale"]["factor"]
        pw["track_mm"] = {"value": round(veh["track_mm"] * f, 3),
                          "unit": "mm", "source": "CALIBRATED", "note": NOTE}
        pw["wheelbase_mm"] = {"value": round(veh["wheelbase_mm"] * f, 3),
                              "unit": "mm", "source": "CALIBRATED",
                              "note": NOTE}
    if "gyro_scale" in fitted:
        patch["vehicle"]["imu"]["gyro_scale"] = {
            "value": round(base["gyro_scale"]
                           * fitted["gyro_scale"]["factor"], 6),
            "unit": "", "source": "CALIBRATED", "note": NOTE}
    if not patch["vehicle"]["imu"]:
        patch["vehicle"].pop("imu")
    report["patch"] = patch
    return report


def main(argv=None):
    cli = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("runs", help="JSON list of records + measured poses")
    cli.add_argument("--output", help="write the config patch JSON here")
    cli.add_argument("--json", dest="report", help="write the fit report here")
    args = cli.parse_args(argv)
    try:
        report = calibrate(args.runs)
    except CalibError as e:
        print("calib_odometry: %s" % e, file=sys.stderr)
        return 2
    if args.report:
        Path(args.report).write_text(json.dumps(report, indent=2) + "\n")
    out = json.dumps(report["patch"], indent=2) + "\n"
    if args.output:
        Path(args.output).write_text(out)
    else:
        sys.stdout.write(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
