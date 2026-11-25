"""Score frozen perception and optionally fit the local simulation road head."""

import argparse
from collections import Counter
import math
from pathlib import Path

import numpy as np

from campaign_ledger import digest, read_json, write_json
from fit_adapter import confusion, metrics, run as fit_road
from frame_identity import FrameIdentity
from mission_vision import acquisition, read_png
from perception import FrozenPerception, ROAD_SHA, TOP_SHA, load_road_truth, score_centers


def select_groups(datasets):
    groups = {}
    for episode, sample in datasets:
        split, group = sample["split"], sample["group"]
        if split not in {"development", "validation"} or groups.setdefault(group, split) != split:
            raise ValueError(f"Ineligible comparison split or overlapping family: {episode}")
    development = sorted(group for group, split in groups.items() if split == "development")
    test = set(development[::4])
    partitions = {group: "val" if split == "validation" else "test" if group in test else "train"
                  for group, split in groups.items()}
    if set(partitions.values()) != {"train", "val", "test"}:
        raise ValueError("Comparison requires distinct train, validation and internal test families")
    return partitions


def ranked_errors(values):
    return float(np.percentile(values, 95)) if values else None


def score_target(rgb, detections, frame):
    if frame["feature"] not in {"pick_top", "support_top"} or frame["window_xyxy"] is None:
        return {}, None
    window = frame["window_xyxy"]
    color = frame["target_color"]
    wanted = [item for item in frame["center_visibility"] if item["color_id"] == color
              and window[0] <= item["center_xy"][0] < window[2] and window[1] <= item["center_xy"][1] < window[3]]
    visible = [item for item in wanted if item["visible"]]
    result = acquisition([frame["pose"], frame["feature"], color], rgb, detections, window=window)
    acquired = result["status"] == "ACQUIRED"
    error = math.dist(visible[0]["center_xy"], result["center_xy"]) if acquired and len(visible) == 1 else None
    return {
        "requested": 1, "unique_visible_target": int(len(visible) == 1),
        "occluded_by_jaw": int(any(item["occluded_by_jaw"] for item in wanted)),
        "acquired": int(acquired), "visible_target_misses": int(len(visible) == 1 and not acquired),
        "wrong_or_unverified_target": int(acquired and (error is None or error > 12)),
        "observed_color_mismatch": int(result["reason"] == "OBSERVED_COLOR_MISMATCH"),
    }, error


def compare(hub, episodes, out, fit=True):
    candidates = [(episode, read_json(episode / "dataset.json"))
                  for episode in episodes if (episode / "dataset.json").is_file()]
    splits = select_groups(candidates)
    roots = {episode.parent for episode, _ in candidates}
    if len(roots) != 1:
        raise ValueError("Compare published cases from one campaign episodes directory")
    published = roots.pop()
    out.mkdir(parents=True, exist_ok=True)
    models = FrozenPerception(hub)
    frames, inventory, seen_images = [], [], {}
    near_duplicate = FrameIdentity()
    partition_order = {"val": 0, "test": 1, "train": 2}
    by_partition = {name: {"road": np.zeros(4, dtype=np.int64), "all": Counter(), "target": Counter(),
                           "all_errors_px": [], "target_errors_px": []}
                    for name in ("train", "val", "test")}
    # A paired release variant shares the scene before placement. Use one case for fitting labels.
    ordered = sorted(candidates, key=lambda item: (partition_order[splits[item[1]["group"]]], item[1]["key"]))
    for episode, meta in ordered:
        if meta["key"].endswith("-rigid"):
            continue
        split, group = splits[meta["group"]], meta["group"]
        receipt = read_json(episode / "receipt.json")["files"]
        if receipt.get("dataset.json") != digest(episode / "dataset.json"):
            raise ValueError(f"Published label inventory differs: {episode}")
        totals = by_partition[split]
        for frame in meta["frames"]:
            rgb_path, mask_path = episode / frame["rgb"], episode / frame["mask"]
            rgb_sha, mask_sha = digest(rgb_path), digest(mask_path)
            if receipt.get(frame["rgb"]) != rgb_sha or receipt.get(frame["mask"]) != mask_sha:
                raise ValueError(f"Published frame or mask differs: {rgb_path}")
            record = {"rgb": rgb_path.relative_to(published).as_posix(),
                      "mask": mask_path.relative_to(published).as_posix(),
                      "pose": frame["pose"], "split": split, "group": group,
                      "rgb_sha256": rgb_sha, "mask_sha256": mask_sha}
            if rgb_sha in seen_images:
                inventory.append({**record, "excluded": f"Identical PNG to {seen_images[rgb_sha]}"})
                continue
            seen_images[rgb_sha] = record["rgb"]
            rgb = read_png(rgb_path)
            overlap = near_duplicate.inspect(rgb, split, frame["pose"], record["rgb"])
            if overlap is not None:
                inventory.append({**record, "excluded": "Cross-partition near duplicate", "overlap": overlap})
                continue
            labels, found = models.observe(rgb)
            truth = load_road_truth(mask_path)
            valid = truth != 255
            if valid.any():
                totals["road"] += confusion(truth[valid] == 0, labels[valid] == 0)
                frames.append(record)
            all_score = score_centers(frame["topfaces"], found["detections"], 640, 360, 12)
            totals["all_errors_px"].extend(all_score.pop("errors_px"))
            totals["all"].update(all_score)
            target, error = score_target(rgb, found, frame)
            totals["target"].update(target)
            if error is not None:
                totals["target_errors_px"].append(error)
            inventory.append({**record, "feature": frame["feature"], "target_color": frame["target_color"],
                              "topface": all_score, "target": target, "target_error_px": error})
    grouped = {split: {"road": metrics(scores["road"]), "topface": dict(scores["all"]),
                       "target": dict(scores["target"]),
                       "topface_center_p95_px": ranked_errors(scores["all_errors_px"]),
                       "target_center_p95_px": ranked_errors(scores["target_errors_px"])}
               for split, scores in by_partition.items()}
    manifest = out / "adapter-input.json"
    write_json(manifest, {"paths_relative_to": "campaign/episodes", "frames": frames})
    write_json(out / "frame-evidence.json", inventory)

    val = grouped["val"]["road"]
    # Local fit is triggered by measured validation error on known non-road pixels.
    # The candidate remains provisional until the paired controller regression.
    trigger = val["false_drivable_rate"] is not None and val["false_drivable_rate"] > 0
    candidate = (fit_road(hub, manifest, out / "adapter", per_frame=1024, data_root=published)
                 if fit and trigger else None)
    candidate_scored = candidate and candidate["status"] == "SUPPORTED_ON_RENDERED_SPLITS"
    result = {"road": "REQUIRES_PAIRED_DRIVE" if candidate_scored else "KEEP_BASELINE",
              "topface": "KEEP_BASELINE", "road_triggered": trigger, "road_fit_ran": candidate is not None,
              "candidate": candidate and {"status": candidate["status"], "sha256": candidate["weights_sha256"],
                                          "validation": candidate["validation"]["all"], "test": candidate["test"]["all"]},
              "counts": {"episodes": len(candidates), "included_road_frames": len(frames),
                         "cross_partition_near_duplicates": sum("overlap" in row for row in inventory)},
              "partitions": splits, "metrics": grouped, "weights": {"road": ROAD_SHA, "topface": TOP_SHA},
              "infer_provider": "CPUExecutionProvider"}
    write_json(out / "model-comparison.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--episodes", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    compare(args.hub, [path for path in args.episodes.iterdir() if path.is_dir()], args.out)
