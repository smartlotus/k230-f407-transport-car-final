"""Evaluate the frozen field_heatmap ONNX models on synthetic preview views.

Generates 640x360 top-down views of research/field_keypoints/field_preview.png
with the R37 intrinsics, runs assets/models/field_heatmap{,_uint8}.onnx, picks
the model->source coordinate convention by measured bias, and reports per-class
P/R/F1, P95 pixel error and score distribution. Requires numpy, OpenCV and
onnxruntime (``uv run --with numpy --with opencv-python --with onnxruntime``).

All numbers describe synthetic preview renders only; they are not real-photo
conclusions.
"""
import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RESEARCH = ROOT / "research" / "field_keypoints"
K230 = ROOT / "k230"

# R37 render camera intrinsics at 640x360 (host/sim/kin/profiles/camera_r37.json).
INTRINSICS = dict(fx=328.0, fy=328.0, cx=319.5, cy=179.5, width=640, height=360)
CAMERA_HEIGHT_M = 0.4
FIELD_EXTENT_M = 1.34
YAW_BASES = (0.0, math.pi / 2, math.pi, 3 * math.pi / 2)
YAW_JITTER_DEG = 5.0
TRUTH_MARGIN_PX = 8.0
MATCH_RADIUS_CANDIDATE = 12.0
MATCH_RADIUS_METRIC = 8.0
MAX_POINTS = 12


def _missing(dependency):
    raise SystemExit("eval_keypoints requires %s; run under "
                     "`uv run --with numpy --with opencv-python --with onnxruntime`"
                     % dependency)


def _import_deps():
    for name in ("numpy", "cv2", "onnxruntime"):
        try:
            __import__(name)
        except ImportError:
            _missing(name)
    import numpy as np
    import cv2
    import onnxruntime as ort
    return np, cv2, ort


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _load_modules():
    np, cv2, ort = _import_deps()
    if str(K230) not in sys.path:
        sys.path.insert(0, str(K230))
    data = _load_module("field_keypoints_data", RESEARCH / "data.py")
    from app.perception.field_features import decode, to_source
    return np, cv2, ort, data, decode, to_source


def iter_views(data, np, preview_bgr, anchors, kinds, frames, seed):
    """Yield (image_bgr_640x360, [(kind, u, v)]) synthetic top-down views."""
    rng = np.random.default_rng(seed)
    for index in range(frames):
        x, y = rng.uniform(-FIELD_EXTENT_M, FIELD_EXTENT_M, size=2)
        yaw = YAW_BASES[index % len(YAW_BASES)] + math.radians(
            rng.uniform(-YAW_JITTER_DEG, YAW_JITTER_DEG))
        camera = data.camera_pose(float(x), float(y), float(yaw), CAMERA_HEIGHT_M)
        image = data.warp_view(preview_bgr, camera, INTRINSICS)
        uv = data.project(anchors, camera, INTRINSICS)
        truth = [(int(kinds[j]), float(u), float(v)) for j, (u, v) in enumerate(uv)
                 if TRUTH_MARGIN_PX <= u < INTRINSICS["width"] - TRUTH_MARGIN_PX
                 and TRUTH_MARGIN_PX <= v < INTRINSICS["height"] - TRUTH_MARGIN_PX]
        yield image, truth


def model_input(data, np, image_bgr):
    """640x360 BGR -> (1,3,96,160) uint8 tensor, board preprocessing."""
    planes = data.preprocess(image_bgr)  # (96,160,3) uint8 RGB, 3 pad rows each side
    return np.ascontiguousarray(planes.transpose(2, 0, 1)[None])


def _corner(x_model, y_model):
    return 4.0 * x_model, 4.0 * (y_model - 3.0)


def _match(detections, truth, radius):
    """Greedy one-to-one matching by score; returns [(kind, du, dv, dist, score)]."""
    used = [False] * len(truth)
    pairs = []
    for kind, u, v, score in sorted(detections, key=lambda row: -row[3]):
        best, best_d2 = -1, radius * radius
        for index, (tkind, tu, tv) in enumerate(truth):
            if used[index] or tkind != kind:
                continue
            d2 = (u - tu) ** 2 + (v - tv) ** 2
            if d2 < best_d2:
                best, best_d2 = index, d2
        if best >= 0:
            used[best] = True
            tkind, tu, tv = truth[best]
            pairs.append((kind, u - tu, v - tv, math.sqrt(best_d2), score))
    return pairs, sum(used)


def _percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    pos = (len(ordered) - 1) * q / 100.0
    low = int(pos)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (pos - low)


def evaluate(preview_path, mask_path, model_paths, frames, seed):
    """Run the full evaluation; returns a JSON-serialisable report dict."""
    np, cv2, ort, data, decode, to_source = _load_modules()
    mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
    if mask is None:
        raise SystemExit("cannot read mask %s" % mask_path)
    anchors, kinds = data.landmarks(mask)
    preview = cv2.imread(str(preview_path), cv2.IMREAD_COLOR)
    if preview is None:
        raise SystemExit("cannot read preview %s" % preview_path)
    sessions = {}
    for name, path in model_paths.items():
        sessions[name] = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])

    # Per frame: truth plus raw decode() rows per model (model coordinates).
    collected = []
    for image, truth in iter_views(data, np, preview, anchors, kinds, frames, seed):
        tensor = model_input(data, np, image)
        per_model = {}
        for name, session in sessions.items():
            feed = (tensor.astype(np.float32) / 255.0 if name == "float"
                    else tensor)
            input_name = session.get_inputs()[0].name
            logits = session.run(None, {input_name: feed})[0]
            per_model[name] = decode(logits)
        collected.append((truth, per_model))

    formulas = {"half_pixel": to_source, "corner": _corner}
    # Pass 1: candidate formula comparison at 12 px, pooled across models.
    pooled = {name: [] for name in formulas}
    per_model_formula = {name: {fname: [] for fname in formulas}
                         for name in sessions}
    detections_total = {name: 0 for name in sessions}
    truth_total = 0
    for truth, per_model in collected:
        truth_total += len(truth)
        for model_name, points in per_model.items():
            detections_total[model_name] += len(points)
            for fname, fn in formulas.items():
                mapped = [(kind, fn(float(xm), float(ym))[0],
                           fn(float(xm), float(ym))[1], score)
                          for kind, xm, ym, score in points]
                pairs, _ = _match(mapped, truth, MATCH_RADIUS_CANDIDATE)
                pooled[fname].extend((p[1], p[2]) for p in pairs)
                per_model_formula[model_name][fname].extend((p[1], p[2]) for p in pairs)

    flat = {name: [(d[0], d[1]) for d in rows] for name, rows in pooled.items()}
    stats = {}
    for name, rows in flat.items():
        n = len(rows)
        mean_du = sum(d[0] for d in rows) / n if n else float("nan")
        mean_dv = sum(d[1] for d in rows) / n if n else float("nan")
        var_du = sum((d[0] - mean_du) ** 2 for d in rows) / n if n else float("nan")
        var_dv = sum((d[1] - mean_dv) ** 2 for d in rows) / n if n else float("nan")
        stats[name] = {"matched": n, "mean_du": mean_du, "mean_dv": mean_dv,
                       "std_du": math.sqrt(var_du), "std_dv": math.sqrt(var_dv),
                       "se_du": math.sqrt(var_du / n) if n else float("nan"),
                       "se_dv": math.sqrt(var_dv / n) if n else float("nan")}
    bias = {name: math.hypot(s["mean_du"], s["mean_dv"]) for name, s in stats.items()}
    chosen = min(bias, key=bias.get)
    other = next(name for name in stats if name != chosen)
    a, b = stats[chosen], stats[other]
    se_diff = math.hypot(math.sqrt(a["se_du"] ** 2 + b["se_du"] ** 2),
                         math.sqrt(a["se_dv"] ** 2 + b["se_dv"] ** 2))
    delta = math.hypot(a["mean_du"] - b["mean_du"], a["mean_dv"] - b["mean_dv"])
    distinguishable = delta >= 3 * se_diff

    # Pass 2: per-class metrics at 8 px for the chosen formula, per model.
    per_model = {}
    for model_name in sessions:
        fn = formulas[chosen]
        by_kind = {}
        scores = []
        for truth, models in collected:
            points = models[model_name]
            mapped = [(kind, fn(float(xm), float(ym))[0], fn(float(xm), float(ym))[1], score)
                      for kind, xm, ym, score in points]
            pairs, _ = _match(mapped, truth, MATCH_RADIUS_METRIC)
            truth_kinds = {}
            for tkind, _, _ in truth:
                truth_kinds[tkind] = truth_kinds.get(tkind, 0) + 1
            det_kinds = {}
            for kind, _, _, _ in mapped:
                det_kinds[kind] = det_kinds.get(kind, 0) + 1
            scores.extend(p[4] for p in pairs)
            for p in pairs:
                by_kind.setdefault(p[0], {"tp": 0, "fp": 0, "fn": 0, "err": []})
                by_kind[p[0]]["tp"] += 1
                by_kind[p[0]]["err"].append(p[3])
            for kind in set(det_kinds) | set(truth_kinds):
                row = by_kind.setdefault(kind, {"tp": 0, "fp": 0, "fn": 0, "err": []})
                row["fp"] += det_kinds.get(kind, 0) - sum(
                    1 for p in pairs if p[0] == kind)
                row["fn"] += truth_kinds.get(kind, 0) - sum(
                    1 for p in pairs if p[0] == kind)
        classes = {}
        for kind in sorted(by_kind):
            row = by_kind[kind]
            tp, fp, fn = row["tp"], row["fp"], row["fn"]
            precision = tp / (tp + fp) if tp + fp else 0.0
            recall = tp / (tp + fn) if tp + fn else 0.0
            f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
            classes[str(kind)] = {
                "precision": precision, "recall": recall, "f1": f1,
                "p95_px": _percentile(row["err"], 95), "matched": tp,
            }
        per_model[model_name] = {
            "classes": classes,
            "detections": detections_total[model_name],
            "score_min": min(scores) if scores else None,
            "score_median": _percentile(scores, 50),
            "score_max": max(scores) if scores else None,
            "score_mean": sum(scores) / len(scores) if scores else None,
        }

    return {
        "status": "PASS" if distinguishable else "INCONCLUSIVE",
        "chosen_formula": chosen,
        "formula_comparison": {
            "radius_px": MATCH_RADIUS_CANDIDATE,
            "pooled": stats,
            "per_model": {m: {f: _formula_stats_rows(per_model_formula[m][f])
                              for f in formulas} for m in sessions},
            "bias_delta": delta, "se_diff": se_diff,
            "distinguishable": distinguishable,
        },
        "metric_radius_px": MATCH_RADIUS_METRIC,
        "truth_margin_px": TRUTH_MARGIN_PX,
        "frames": frames, "truth_points": truth_total,
        "models": per_model,
        "note": "Synthetic preview renders only; not real-photo conclusions.",
    }


def _formula_stats_rows(rows):
    n = len(rows)
    if not n:
        return {"matched": 0, "mean_du": None, "mean_dv": None,
                "std_du": None, "std_dv": None}
    mean_du = sum(d[0] for d in rows) / n
    mean_dv = sum(d[1] for d in rows) / n
    return {"matched": n, "mean_du": mean_du, "mean_dv": mean_dv,
            "std_du": (sum((d[0] - mean_du) ** 2 for d in rows) / n) ** .5,
            "std_dv": (sum((d[1] - mean_dv) ** 2 for d in rows) / n) ** .5}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path,
                        default=RESEARCH / "field_preview.png")
    parser.add_argument("--mask", type=Path, default=ROOT / "assets/field/field_mask.png")
    parser.add_argument("--models-dir", type=Path, default=ROOT / "assets/models")
    parser.add_argument("--frames", type=int, default=400)
    parser.add_argument("--seed", type=int, default=3708)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    model_paths = {
        "float": args.models_dir / "field_heatmap.onnx",
        "uint8": args.models_dir / "field_heatmap_uint8.onnx",
    }
    for name, path in model_paths.items():
        if not path.is_file():
            raise SystemExit("missing model %s" % path)
    report = evaluate(args.preview, args.mask, model_paths, args.frames, args.seed)
    report["inputs"] = {
        "preview": str(args.preview), "mask": str(args.mask),
        "models": {k: str(v) for k, v in model_paths.items()},
        "seed": args.seed,
    }
    text = json.dumps(report, indent=1, sort_keys=True)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n")
    print(text)
    if report["status"] != "PASS":
        raise SystemExit("formulas indistinguishable; see report")


if __name__ == "__main__":
    main()
