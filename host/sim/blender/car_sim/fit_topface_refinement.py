"""Run a bounded CPU color-logit calibration on low-height PROCESS captures."""

import argparse
from collections import Counter
import hashlib
from io import BytesIO
from pathlib import Path
import sys
from zipfile import ZipFile

import numpy as np
from scipy.optimize import minimize_scalar

from campaign_ledger import digest, read_json, write_json
from frame_identity import FrameIdentity
from mission_vision import inside, read_png
from perception import FrozenPerception, TOP_SHA, score_centers
from topface_audit import check_acquisition


FORMAL_SHA = "7d7b9a332e2b30d3d09e85245d6e39fd5f9a9d52b694f4bdb0d203585b0346d7"
FOCUS_HEIGHT_M = .320
OFFSET_LIMIT = 1.5
RECOGNITION_RADIUS_PX = 8


def low_process(frame):
    return (frame["pose"] == "PROCESS" and frame["feature"] == "pick_top"
            and abs(frame["world_from_camera"][2][3] - FOCUS_HEIGHT_M) <= .002)


def load_frames(episodes, audit):
    families = sorted({row["group"] for row in audit["frames"] if row["split"] == "development"})
    if len(families) < 6:
        raise ValueError("At least six development families are required for the held-out calibration probe")
    # Assign by family before reading the target outcomes. Holdout gets first
    # priority when frame similarity excludes a cross-partition repeat.
    held = set(families[::3])
    split_by_family = {group: "holdout" if group in held else "fit" for group in families}
    items = sorted((row for row in audit["frames"] if row["split"] == "development"),
                   key=lambda row: (row["group"] not in held, row["episode"], row["frame"]))
    frames, excluded, metadata = [], [], {}
    unique = FrameIdentity()
    for sample in items:
        if sample["episode"] not in metadata:
            folder = episodes / sample["episode"]
            published = read_json(folder / "receipt.json")["files"]
            if digest(folder / "dataset.json") != published.get("dataset.json"):
                raise ValueError(f"Published dataset differs: {sample['episode']}")
            dataset = read_json(folder / "dataset.json")
            if dataset["group"] != sample["group"] or dataset["split"] != sample["split"]:
                raise ValueError(f"Sample group mismatch: {sample['episode']}")
            metadata[sample["episode"]] = {row["rgb"]: row for row in dataset["frames"]}
        frame = metadata[sample["episode"]][sample["frame"]]
        if not low_process(frame):
            continue
        src = episodes / sample["episode"] / frame["rgb"]
        if digest(src) != sample["rgb_sha256"]:
            raise ValueError(f"Source frame differs: {src}")
        image = read_png(src)
        partition = split_by_family[sample["group"]]
        marker = f"{sample['episode']}/{sample['frame']}"
        duplicate = unique.inspect(image, partition, "PROCESS/refine", marker)
        if duplicate:
            excluded.append({"frame": marker, "partition": partition, "matched_frame": duplicate})
        else:
            frames.append((sample, frame, image, partition))
    if {partition for _, _, _, partition in frames} != {"fit", "holdout"}:
        raise ValueError("Calibration needs usable fit and held-out frames")
    return frames, excluded, split_by_family


def formal_model(archive):
    import torch

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "topface"))
    from nanodet_topface import NanoDetTopFace

    with ZipFile(archive) as zipped:
        names = [name for name in zipped.namelist() if name.endswith("/models/topface-best.pt")]
        if len(names) != 1:
            raise ValueError("The formal archive must contain exactly one best checkpoint")
        payload = zipped.read(names[0])
    if hashlib.sha256(payload).hexdigest() != FORMAL_SHA:
        raise ValueError("Formal model fingerprint differs from the frozen provenance")
    torch.set_num_threads(2)
    state = torch.load(BytesIO(payload), weights_only=True, map_location="cpu")
    detected = NanoDetTopFace().cpu().eval()
    detected.load_state_dict(state["model"], strict=True)
    return torch, detected


def training_values(frame, raw, geometry):
    points, scales = geometry.priors(320, 192)
    info = geometry.letterbox_parameters(320, 192)
    top, _, left, _ = info["padding_tblr"]
    offset = np.array([left, top])
    centers = (points + raw[:, 38:40] * scales[:, None] - offset) / info["gain"]
    bounds = (geometry.decode_boxes(raw, 320, 192) - np.tile(offset, 2)) / info["gain"]
    x0, y0, x1, y1 = frame["window_xyxy"]
    credible = ((centers[:, 0] >= x0) & (centers[:, 0] < x1) & (centers[:, 1] >= y0) & (centers[:, 1] < y1)
                & (geometry.sigmoid(raw[:, 40:42]).min(axis=1) >= .8)
                & (bounds[:, :2] >= 0).all(axis=1) & (bounds[:, 2:] <= (640, 360)).all(axis=1))
    if not credible.any():
        return
    for color in range(1, 7):
        truth = [row["center_xy"] for row in frame["topfaces"] if row["color_id"] == color
                 and inside(row["center_xy"], frame["window_xyxy"])]
        if truth:
            distance = np.linalg.norm(centers[:, None, :] - np.array(truth)[None, :, :], axis=2)
            match = credible & (distance.min(axis=1) <= RECOGNITION_RADIUS_PX)
            if match.any():
                yield color, True, float(raw[match, color - 1].max())
        else:
            yield color, False, float(raw[credible, color - 1].max())


def fit_offsets(rows):
    offsets, counts = np.zeros(6, np.float32), {}
    for color in range(1, 7):
        positives = np.array([value for cls, positive, value in rows if positive and cls == color])
        negatives = np.array([value for cls, positive, value in rows if not positive and cls == color])
        counts[str(color)] = {"positive": positives.size, "negative": negatives.size}
        if min(positives.size, negatives.size) < 2:
            continue

        def loss(shift):
            positive_loss = np.logaddexp(0, -positives - shift).mean()
            negative_loss = np.logaddexp(0, negatives + shift).mean()
            return (positive_loss + negative_loss) / 2 + .05 * shift**2

        solved = minimize_scalar(loss, bounds=(-OFFSET_LIMIT, OFFSET_LIMIT), method="bounded")
        if not solved.success:
            raise ValueError(f"Calibration did not converge for color {color}")
        offsets[color - 1] = solved.x
    return offsets, counts


def evaluate(rows, offsets, geometry):
    measures, centers, details = Counter(), [], []
    for source, frame, image, raw in rows:
        adjusted = raw.copy()
        adjusted[:, :6] += offsets
        decoded = geometry.decode(adjusted)
        flags = check_acquisition(image, decoded, frame)
        existing = score_centers(frame["topfaces"], decoded["detections"], 640, 360, 12)
        if flags["center_error_px"] is not None:
            centers.append(flags["center_error_px"])
        measures.update({key: value for key, value in flags.items() if key != "center_error_px"})
        match_counts = {key: value for key, value in existing.items() if key != "errors_px"}
        measures.update(match_counts)
        details.append({**source, **flags, **match_counts})
    return {"counts": dict(measures),
            "target_p95_px": float(np.percentile(centers, 95)) if centers else None, "frames": details}


def run(hub, episodes, audit_path, archive, output):
    if output.exists():
        raise FileExistsError(output)
    frames, excluded, split_by_family = load_frames(episodes, read_json(audit_path))
    frozen = FrozenPerception(hub)
    torch, formal = formal_model(archive)
    fit, holdout, errors = [], [], []
    for sample, frame, image, partition in frames:
        tensor, _ = frozen.geometry.preprocess_bgr(image)
        raw = frozen.top.run(None, {frozen.top.get_inputs()[0].name: tensor[None]})[0][0]
        with torch.inference_mode():
            original = formal(torch.from_numpy(tensor[None])).numpy()[0]
        errors.append(float(np.max(np.abs(original - raw))))
        if not np.allclose(original, raw, atol=1e-3, rtol=1e-5):
            raise ValueError(f"Formal logits differ from the frozen deployment on {sample['frame']}")
        if partition == "fit":
            fit.extend(training_values(frame, original, frozen.geometry))
        else:
            holdout.append((sample, frame, image, raw))
    offsets, support = fit_offsets(fit)
    baseline = evaluate(holdout, np.zeros_like(offsets), frozen.geometry)
    candidate = evaluate(holdout, offsets, frozen.geometry)
    b, c = baseline["counts"], candidate["counts"]
    regression = (c["unverified_acquisition"] > b["unverified_acquisition"]
                  or c["unmatched_predictions"] > b["unmatched_predictions"]
                  or any(before["unverified_acquisition"] < after["unverified_acquisition"]
                         for before, after in zip(baseline["frames"], candidate["frames"])))
    improved = c["target_missed"] < b["target_missed"]
    verdict = "KEEP_FROZEN" if regression or not improved else "PROVISIONAL_REQUIRES_INDEPENDENT_CLOSED_LOOP"
    output.mkdir(parents=True)
    candidate_path = output / "candidate.npz"
    np.savez(candidate_path, color_logit_offsets=offsets, frozen_onnx_sha256=TOP_SHA,
             formal_checkpoint_sha256=FORMAL_SHA, focus_height_m=FOCUS_HEIGHT_M)
    report = {"scope": "Offline development-family probe; simulation-only PROCESS refinement calibration",
              "decision": verdict, "formal_checkpoint": FORMAL_SHA, "frozen_onnx": TOP_SHA,
              "torch_runtime": str(torch.__version__), "formal_onnx_max_logit_delta": max(errors),
              "source_audit_sha256": digest(audit_path), "candidate_sha256": digest(candidate_path),
              "families": split_by_family, "exclusions": excluded, "fitted_offsets": offsets.tolist(),
              "frame_count_by_split": dict(Counter(row[-1] for row in frames)), "fit_support": support,
              "frozen_holdout": baseline, "candidate_holdout": candidate, "unsafe_regression": regression}
    write_json(output / "report.json", report)
    return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--hub", type=Path, required=True)
    cli.add_argument("--episodes", type=Path, required=True)
    cli.add_argument("--audit", type=Path, required=True)
    cli.add_argument("--formal-archive", type=Path, required=True)
    cli.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    verdict = run(args.hub, args.episodes, args.audit, args.formal_archive, args.out)
    print(verdict["decision"])
