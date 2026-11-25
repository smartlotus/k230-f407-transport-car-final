"""Disaggregate frozen TopFace errors on published development and validation frames."""

import argparse
from collections import Counter, defaultdict
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from campaign_ledger import digest, read_json, write_json
from mission_vision import acquisition, inside, read_png
from perception import FrozenPerception, TOP_SHA, load_road_truth, score_centers


MATCH_RADIUS_PX = 12
WITNESS_FEATURES = (("ROAD", "road"), ("RAW", "pick_top"), ("PROCESS", "empty_rings"),
                    ("PROCESS", "pick_top"), ("BUFFER", "empty_rings"), ("BUFFER", "support_top"))
MASK_COLORS = ((107, 121, 138), (224, 185, 62), (222, 226, 233), (69, 131, 211),
               (17, 24, 34), (211, 107, 144), (125, 91, 210))


def audit(hub, episodes, sheet=None):
    models = FrozenPerception(hub)
    counts, errors = defaultdict(Counter), defaultdict(list)
    group_splits = {}
    frames, excluded = [], []
    seen = set()
    examples = {}
    mask_histogram = np.zeros(256, dtype=np.int64)
    for episode in sorted(episodes.iterdir()):
        if not episode.name.startswith(("development-", "validation-")):
            continue
        dataset = episode / "dataset.json"
        if not dataset.is_file():
            continue
        receipt = read_json(episode / "receipt.json")["files"]
        if receipt.get("dataset.json") != digest(dataset):
            raise ValueError(f"Dataset changed after publication: {episode.name}")
        meta = read_json(dataset)
        split, group = meta["split"], meta["group"]
        if split not in ("development", "validation") or group_splits.setdefault(group, split) != split:
            raise ValueError(f"Ineligible split or family crossing: {episode.name}")
        for frame in meta["frames"]:
            rgb = episode / frame["rgb"]
            mask = episode / frame["mask"]
            signature = digest(rgb)
            if receipt.get(frame["rgb"]) != signature:
                raise ValueError(f"RGB changed after publication: {rgb}")
            mask_sha = digest(mask)
            if receipt.get(frame["mask"]) != mask_sha:
                raise ValueError(f"Semantic mask changed after publication: {mask}")
            camera = np.asarray(frame["world_from_camera"], dtype=float)
            if (camera.shape != (4, 4) or not np.isfinite(camera).all()
                    or not np.allclose(camera[3], (0, 0, 0, 1))
                    or not np.allclose(camera[:3, :3].T @ camera[:3, :3], np.eye(3), atol=1e-5)):
                raise ValueError(f"Invalid camera transform in {rgb}")
            visible = [(obj["color_id"], tuple(obj["center_xy"])) for obj in frame["center_visibility"]
                       if obj["visible"]]
            projected = [(obj["color_id"], tuple(obj["center_xy"])) for obj in frame["topfaces"]]
            if Counter(visible) != Counter(projected) or any(
                    obj["visible"] and obj["occluded_by_jaw"] for obj in frame["center_visibility"]):
                raise ValueError(f"Conflicting visibility labels in {rgb}")
            identity = {"episode": episode.name, "frame": frame["rgb"], "group": group,
                        "split": split, "station": frame["pose"], "feature": frame["feature"],
                        "rgb_sha256": signature, "mask": frame["mask"], "mask_sha256": mask_sha}
            if signature in seen:
                excluded.append(identity)
                continue
            seen.add(signature)
            source = read_png(rgb)
            mask_histogram += np.bincount(load_road_truth(mask).ravel(), minlength=256)
            tensor, _ = models.geometry.preprocess_bgr(source)
            result = models.top.run(None, {models.top.get_inputs()[0].name: tensor[None]})[0]
            decoded = models.geometry.decode(result)
            station = frame["pose"]
            for color in range(1, 7):
                truth = [item for item in frame["topfaces"] if item["color_id"] == color]
                predicted = [item for item in decoded["detections"] if item["color_id"] == color]
                score = score_centers(truth, predicted, 640, 360, MATCH_RADIUS_PX)
                key = f"{split}/{station}/color-{color}"
                errors[key].extend(score.pop("errors_px"))
                counts[key].update(score)
                instances = [item for item in frame["center_visibility"] if item["color_id"] == color]
                counts[key].update(projected=len(instances), center_visible=sum(item["visible"] for item in instances),
                                   center_occluded_by_jaw=sum(item["occluded_by_jaw"] for item in instances))
            if frame["feature"] in {"pick_top", "support_top"} and frame["window_xyxy"] is not None:
                target = check_acquisition(source, decoded, frame)
                key = f"{split}/{station}/target-color-{frame['target_color']}"
                error = target.pop("center_error_px")
                if error is not None:
                    errors[key].append(error)
                counts[key].update(target)
                identity["target_outcome"] = {**target, "center_error_px": error}
            key = (station, frame["feature"])
            if sheet is not None and key in WITNESS_FEATURES:
                outcome = identity.get("target_outcome", {})
                priority = (sum(item["occluded_by_jaw"] for item in frame["center_visibility"]),
                            outcome.get("target_missed", 0) + outcome.get("unverified_acquisition", 0),
                            outcome.get("wrong_color_refused", 0))
                if key not in examples or priority > examples[key][0]:
                    examples[key] = priority, rgb, mask, frame, decoded["detections"], identity
            frames.append(identity)
    if not frames:
        raise ValueError("No published development or validation RGB labels were found")
    witnesses = write_contact_sheet(examples, sheet) if sheet is not None else None
    return {"model_sha256": TOP_SHA, "provider": "CPUExecutionProvider", "families": group_splits,
            "match_radius_px": MATCH_RADIUS_PX, "frame_count": len(frames), "duplicates": excluded,
            "metrics": {key: {**value, "center_error_samples": len(errors[key]),
                             "center_p95_px": float(np.percentile(errors[key], 95)) if errors[key] else None}
                        for key, value in counts.items()},
            "frames": frames, "visual_witnesses": witnesses,
            "mask_pixel_counts_320x180": {str(i): int(mask_histogram[i]) for i in (*range(7), 255)},
            "occlusion_label_scope": "The source's jaw field covers all Blender GRIPPER assembly meshes."}


def write_contact_sheet(examples, dest):
    cells = [examples[key] for key in WITNESS_FEATURES if key in examples]
    if not cells:
        raise ValueError("No known simulation frame types available for an overlay")
    w, h = 640, 360
    header_h, row_h = 62, h + 44
    canvas = Image.new("RGB", (w * 2, header_h + row_h * len(cells)), "#111b25")
    draw = ImageDraw.Draw(canvas)
    font = ImageFont.load_default(size=17)
    legend = ImageFont.load_default(size=14)
    draw.text((14, 10), "Camera frame  |  green circle: visible truth  |  orange cross: gripper occlusion  |  cyan plus: prediction",
              fill="#eaf1f6", font=font)
    offset = 14
    categories = ("Gray road", "Forbidden", "Background", "Blue", "Obstacle", "Material", "Marking", "Unlabeled")
    for category, color in zip(categories, (*MASK_COLORS, (36, 44, 56))):
        draw.rectangle((offset, 39, offset + 12, 51), fill=color)
        draw.text((offset + 17, 36), category, fill="#d3dfea", font=legend)
        offset += round(draw.textlength(category, font=legend)) + 34

    palette = np.full((256, 3), (36, 44, 56), dtype=np.uint8)
    palette[:len(MASK_COLORS)] = MASK_COLORS
    for index, (_, rgb, mask, frame, predictions, identity) in enumerate(cells):
        y = header_h + index * row_h
        caption = f"{identity['episode']}  |  {frame['pose']} / {frame['feature']}"
        draw.text((14, y + 8), caption, fill="#eaf1f6", font=font)
        draw.text((w + 14, y + 8), "Scene semantic mask", fill="#eaf1f6", font=font)
        with Image.open(rgb) as source:
            camera = source.convert("RGB")
        if camera.size != (w, h):
            raise ValueError(f"Unexpected camera resolution for {rgb}")
        marks = ImageDraw.Draw(camera)
        if frame["window_xyxy"] is not None:
            marks.rectangle(tuple(frame["window_xyxy"]), outline="#e9eaf0", width=1)
        for obj in frame["center_visibility"]:
            px, py = obj["center_xy"]
            if obj["visible"]:
                marks.ellipse((px - 8, py - 8, px + 8, py + 8), outline="#66ee95", width=2)
                marks.text((px + 10, py - 15), f"GT {obj['color_id']}", fill="#66ee95", font=legend,
                           stroke_width=1, stroke_fill="#17202b")
            elif obj["occluded_by_jaw"]:
                marks.line((px - 6, py - 6, px + 6, py + 6), fill="#ff9d5a", width=2)
                marks.line((px - 6, py + 6, px + 6, py - 6), fill="#ff9d5a", width=2)
        for item in predictions:
            px, py = item["center_xy_projected_3d"]
            marks.line((px - 5, py, px + 5, py), fill="#52ddff", width=2)
            marks.line((px, py - 5, px, py + 5), fill="#52ddff", width=2)
            marks.text((px + 9, py + 7), str(item["color_id"]), fill="#52ddff", font=legend,
                       stroke_width=1, stroke_fill="#17202b")
        canvas.paste(camera, (0, y + 34))
        semantic = Image.fromarray(palette[load_road_truth(mask)]).resize((w, h), Image.Resampling.NEAREST)
        canvas.paste(semantic, (w, y + 34))
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("xb") as stream:
        canvas.save(stream, format="PNG")
    return [item[-1] for item in cells]


def check_acquisition(source, decoded, frame):
    window, color = frame["window_xyxy"], frame["target_color"]
    instances = [item for item in frame["center_visibility"]
                 if item["color_id"] == color and inside(item["center_xy"], window)]
    visible = [item for item in instances if item["visible"]]
    raw = acquisition([frame["pose"], frame["feature"], color], source, decoded, window=window)
    acquired = raw["status"] == "ACQUIRED"
    error = math.dist(raw["center_xy"], visible[0]["center_xy"]) if acquired and len(visible) == 1 else None
    return {"requested": 1, "unique_visible": int(len(visible) == 1),
            "occluded_by_jaw": int(any(item["occluded_by_jaw"] for item in instances)),
            "target_missed": int(len(visible) == 1 and not acquired),
            "wrong_color_refused": int(raw["reason"] == "OBSERVED_COLOR_MISMATCH"),
            "unverified_acquisition": int(acquired and (error is None or error > MATCH_RADIUS_PX)),
            "center_error_px": error}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--episodes", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--contact-sheet", type=Path)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Select a new audit output")
    if args.contact_sheet and args.contact_sheet.exists():
        parser.error("Select a new contact sheet output")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.out, audit(args.hub, args.episodes, args.contact_sheet))
