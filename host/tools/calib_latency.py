"""Calibrate camera_arm.latency_ms from a recorded telemetry session.

Replays one .tlm record through the host core once per candidate
``locu.latency_ms`` and scores each run by the mean magnitude of the
accepted visual corrections: ``fix_shift_mm / (fix_pose + fix_point)`` from
the final S frame (M2-4a). The candidate with the smallest mean wins; a
parabola through the winner and its neighbours gives the suggested value
(vertex, clamped to the sampled interval). Fails when fewer than 50 updates
were accepted or the curve is flat (<10% spread of the mean).

    python -B -m host.tools.calib_latency run.tlm [--json out.json]
        [--latencies 0,5,10,15,20]

The suggested value is emitted as a ``camera_arm.latency_ms`` patch; apply
it to config/camera_arm.json only after the RB-6 on-site procedure confirms
the record is representative.
"""
import argparse
import json
import sys
from pathlib import Path

from host.tools import replay as rp
from host.tools import telemetry as tlm

MIN_ACCEPTS = 50
FLAT_MARGIN = 0.10
# Default candidate grid per the brief: 0-120 ms in 5 ms steps.
DEFAULT_LATENCIES = [float(v) for v in range(0, 121, 5)]

_FIX_POSE = tlm.S_NAMES.index("fix_pose")
_FIX_POINT = tlm.S_NAMES.index("fix_point")
_FIX_SHIFT = tlm.S_NAMES.index("fix_shift_mm")


def _s_metric(s_fields):
    """(accepts, fix_shift_mm, mean_mm) from one S frame's fields; fields a
    record predates (padded None) count as no data."""
    fp = s_fields[_FIX_POSE] if _FIX_POSE < len(s_fields) else None
    fq = s_fields[_FIX_POINT] if _FIX_POINT < len(s_fields) else None
    fs = s_fields[_FIX_SHIFT] if _FIX_SHIFT < len(s_fields) else None
    if fp is None or fq is None or fs is None:
        return 0, 0.0, float("inf")
    accepts = int(fp) + int(fq)
    shift = tlm.bits_f32(fs)
    mean = shift / accepts if accepts else float("inf")
    return accepts, shift, mean


def _parabola_vertex(xs, ys, i):
    """Vertex x of the parabola through points i-1, i, i+1 (None at edges)."""
    if i <= 0 or i >= len(xs) - 1:
        return None
    x0, x1, x2 = xs[i - 1], xs[i], xs[i + 1]
    y0, y1, y2 = ys[i - 1], ys[i], ys[i + 1]
    # Second divided difference = Lagrange x^2 coefficient.
    d = (y0 / ((x0 - x1) * (x0 - x2)) +
         y1 / ((x1 - x0) * (x1 - x2)) +
         y2 / ((x2 - x0) * (x2 - x1)))
    # Newton form f(x) = y0 + d01*(x-x0) + d*(x-x0)*(x-x1) with
    # d01 = (y1-y0)/(x1-x0); f'(x) = d01 + d*(2x - x0 - x1) = 0 gives the
    # vertex, and a minimum needs an upward-opening curve, d > 0.
    if d <= 0.0:
        return None
    d01 = (y1 - y0) / (x1 - x0)
    xv = (x0 + x1) / 2.0 - d01 / (2.0 * d)
    if not (x0 <= xv <= x2):
        return None
    return xv


def calibrate(tlm_path, latencies=None, json_path=None):
    """Replay tlm_path under each candidate latency; returns the report."""
    path = Path(tlm_path)
    if not path.exists():
        raise FileNotFoundError(str(path))
    # Base latency: the record's own configure override, else 10 ms.
    sidecar = {}
    side_path = path.with_name(path.name + ".json")
    if side_path.exists():
        try:
            sidecar = json.loads(side_path.read_text())
        except ValueError:
            sidecar = {}
    base = float(((sidecar.get("configure") or {}).get("locu.latency_ms"))
                 or 10.0)
    xs = sorted({float(v) for v in latencies}) if latencies is not None \
        else list(DEFAULT_LATENCIES)
    if len(xs) < 3:
        raise ValueError("need at least 3 candidate latencies")

    runs = []
    for x in xs:
        res = rp.replay_status(str(path), {"locu.latency_ms": x})
        meta = res["meta"]
        entry = {"latency_ms": x,
                 "error": meta.get("error"),
                 "inject_failed_step": res["inject_failed_step"]}
        s_frames = res["s_frames"]
        if s_frames:
            accepts, shift, mean = _s_metric(s_frames[-1]["s_fields"])
            entry.update(accepts=accepts, fix_shift_mm=shift,
                         mean_correction_mm=mean)
        else:
            entry.update(accepts=0, fix_shift_mm=0.0,
                         mean_correction_mm=float("inf"))
        runs.append(entry)

    scored = [r for r in runs if r["accepts"] > 0]
    report = {
        "file": str(path),
        "base_latency_ms": base,
        "candidates": runs,
        "min_accepts": MIN_ACCEPTS,
        "flat_margin": FLAT_MARGIN,
    }
    if not scored:
        report["error"] = "no replay produced S frames"
        _emit(report, json_path)
        return report
    best_i = min(range(len(scored)),
                 key=lambda i: scored[i]["mean_correction_mm"])
    best = scored[best_i]
    report["best"] = best
    ys = [r["mean_correction_mm"] for r in scored]
    xs_s = [r["latency_ms"] for r in scored]
    ymin = min(ys)
    # Flat curve: the minimum is not distinguished from both ends -- each
    # end sits within FLAT_MARGIN of ymin (relative to ymin).
    end_gap = max((ys[0] - ymin) / ymin, (ys[-1] - ymin) / ymin) \
        if ymin > 0 else float("inf")
    report["end_gap"] = end_gap
    if best["accepts"] < MIN_ACCEPTS:
        report["error"] = ("only %d accepted updates (< %d); record has too "
                           "little visual data" % (best["accepts"], MIN_ACCEPTS))
        _emit(report, json_path)
        return report
    if end_gap < FLAT_MARGIN:
        report["error"] = ("correction curve flat (end gap %.3f < %.2f); "
                           "latency is not observable from this record"
                           % (end_gap, FLAT_MARGIN))
        _emit(report, json_path)
        return report
    xv = _parabola_vertex(xs_s, ys, best_i)
    suggested = xv if xv is not None else best["latency_ms"]
    report["suggested_latency_ms"] = round(suggested, 3)
    report["interpolated"] = xv is not None
    report["patch"] = {"camera_arm.latency_ms": report["suggested_latency_ms"]}
    _emit(report, json_path)
    return report


def _emit(report, json_path):
    text = json.dumps(report, indent=2, sort_keys=True)
    if json_path:
        Path(json_path).write_text(text + "\n")
    print(text)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("tlm", help="recorded telemetry file (.tlm)")
    ap.add_argument("--latencies", default=None,
                    help="comma-separated candidate latencies in ms; "
                         "default: base +/- offsets")
    ap.add_argument("--json", dest="json_path", default=None,
                    help="also write the report to this path")
    args = ap.parse_args(argv)
    latencies = None
    if args.latencies:
        latencies = [float(v) for v in args.latencies.split(",")]
    try:
        report = calibrate(args.tlm, latencies, args.json_path)
    except (FileNotFoundError, ValueError) as exc:
        print("calib_latency: %s" % exc, file=sys.stderr)
        return 2
    return 0 if "error" not in report else 1


if __name__ == "__main__":
    raise SystemExit(main())
