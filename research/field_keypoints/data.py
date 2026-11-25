"""Build labels from the official field mask and Blender camera transforms."""

from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
from zipfile import ZipFile

import cv2
import numpy as np

WIDTH, HEIGHT, PAD = 160, 96, 3
STRIDE = 4
CLASSES = ("yellow_corner", "ring_center", "blue_corner", "field_corner")
SEMANTICS = (1, 6, 3, 255)
MAP_SIZE_M = 3.0


def digest(data):
    return hashlib.sha256(data).hexdigest()


def decode(blob, mode):
    img = cv2.imdecode(np.frombuffer(blob, dtype=np.uint8), mode)
    if img is None:
        raise ValueError("Cannot decode source PNG")
    return img


def map_to_world(col, row):
    return (col / 800 * MAP_SIZE_M - 1.5, 1.5 - row / 800 * MAP_SIZE_M)


def world_to_map(xy):
    return np.asarray(xy) * (800 / MAP_SIZE_M) * (1, -1) + 400.


def components(mask):
    return cv2.connectedComponentsWithStats(mask.astype(np.uint8))[2][1:]


def landmarks(mask):
    if mask.shape != (800, 800):
        raise ValueError("Unexpected official map dimensions")
    xy, labels = [], []
    for cls in (0, 2):
        for x, y, w, h, area in components(mask == SEMANTICS[cls]):
            if area != w * h:
                raise ValueError("Expected a rectangular field area")
            for pair in ((x, y), (x + w, y), (x, y + h), (x + w, y + h)):
                xy.append(map_to_world(*pair))
                labels.append(cls)
    rings = cv2.dilate((mask == 6).astype(np.uint8), np.ones((9, 9), np.uint8))
    for x, y, w, h, _ in components(rings):
        xy.append(map_to_world(x + w / 2, y + h / 2))
        labels.append(1)
    # Two right side outer corners coincide with blue start/finish landmarks.
    for y in (80, 720):
        xy.append(map_to_world(80, y))
        labels.append(3)
    if Counter(labels) != {0: 16, 1: 6, 2: 8, 3: 2}:
        raise ValueError(f"Unexpected mapped geometry {Counter(labels)}")
    return np.asarray(xy), np.asarray(labels)


def project(xy, camera, k):
    x, y = np.moveaxis(np.asarray(xy), -1, 0)
    world = np.stack((x, y, np.zeros_like(x)), axis=-1)
    local = (world - camera[:3, 3]) @ camera[:3, :3]
    depth = -local[..., 2]
    return np.stack((k["cx"] + k["fx"] * local[..., 0] / depth,
                     k["cy"] - k["fy"] * local[..., 1] / depth), axis=-1)


def inference_intrinsics(k):
    scale = k["width"] / WIDTH
    if k["height"] != (HEIGHT - 2 * PAD) * scale:
        raise ValueError("Unexpected camera aspect ratio")
    return dict(fx=k["fx"]/scale, fy=k["fy"]/scale,
                cx=(k["cx"]+.5)/scale-.5, cy=(k["cy"]+.5)/scale-.5+PAD,
                width=WIDTH, height=HEIGHT)


def visible_points(map_mask, anchors, kinds, camera, k, image_mask=None):
    uv_all = project(anchors, camera, k)
    uv_input = project(anchors, camera, inference_intrinsics(k))
    uv = np.full((len(anchors), 2), -1, dtype=np.float32)
    for i, (u, v) in enumerate(uv_all):
        margin = 5 if kinds[i] == 1 else 3
        if not (margin < u*WIDTH/k["width"] < WIDTH-margin and
                margin < v*WIDTH/k["width"] < HEIGHT-2*PAD-margin):
            continue
        if image_mask is not None:
            extent = .047 if kinds[i] == 1 else .032
            axis = np.linspace(-extent, extent, 9)
            du, dv = np.meshgrid(axis, axis)
            probes = anchors[i] + np.stack((du.ravel(), dv.ravel()), axis=1)
            map_uv = np.floor(world_to_map(probes)).astype(int)
            px = np.rint(project(probes, camera, k)).astype(int)
            valid = ((px[:, 0] >= 0) & (px[:, 0] < k["width"]) &
                     (px[:, 1] >= 0) & (px[:, 1] < k["height"]))
            native = map_mask[map_uv[valid, 1], map_uv[valid, 0]]
            seen = image_mask[px[valid, 1], px[valid, 0]]
            signature = native == SEMANTICS[kinds[i]]
            if len(native) < 42 or np.sum(signature) < 5:
                continue
            if np.mean(native == seen) < .73 or np.mean(seen[signature] == native[signature]) < .57:
                continue
        uv[i] = uv_input[i]
    return uv


def preprocess(bgr):
    if bgr.shape[:2] == (360, 640):
        # Fixed 4x half-pixel bilinear mapping used by the existing K230 path.
        src = bgr.astype(np.uint16)
        bgr = ((src[1::4, 1::4] + src[1::4, 2::4] +
                src[2::4, 1::4] + src[2::4, 2::4] + 2) // 4).astype(np.uint8)
    if bgr.shape[:2] != (90, 160):
        raise ValueError("Unexpected RGB shape")
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    return np.pad(rgb, ((PAD, PAD), (0, 0), (0, 0)), constant_values=114)


def load_blender(archive, map_mask, anchors, kinds, external=False):
    images, points, records = [], [], []
    groups = defaultdict(set)
    with ZipFile(archive) as z:
        rows = [json.loads(line) for line in z.read("data/manifest.jsonl").splitlines()]
        for row in sorted(rows, key=lambda r: (r["trajectory_id"], r["frame_index"])):
            meta = row["metadata"]
            blobs = [z.read("data/" + row[key + "_path"]) for key in ("image", "mask")]
            for blob, key in zip(blobs, ("image", "mask")):
                if digest(blob) != row[key + "_sha256"]:
                    raise ValueError(f"Asset hash differs for {row['sample_id']}")
            groups[row["trajectory_id"]].add(row["split"])
            camera = np.asarray(meta["camera_to_world_blender"])
            k = meta["intrinsics_pinhole"]
            mask = decode(blobs[1], cv2.IMREAD_GRAYSCALE)
            images.append(preprocess(decode(blobs[0], cv2.IMREAD_COLOR)))
            points.append(visible_points(map_mask, anchors, kinds, camera, k, mask))
            records.append({"id": row["sample_id"], "track": row["trajectory_id"],
                            "split": "external" if external else row["split"],
                            "time": row["timestamp_s"], "scenario": row["scenario"],
                            "truth": [float(camera[0, 3]), float(camera[1, 3]),
                                      math.atan2(camera[1, 0], camera[0, 0])],
                            "k": inference_intrinsics(k),
                            "calibration": {"z_m": float(camera[2, 3])}})
    if any(len(splits) != 1 for splits in groups.values()):
        raise ValueError("Source trajectories cross data partitions")
    return np.asarray(images), np.asarray(points), records


def camera_pose(x, y, yaw, height):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, -s, 0, x), (s, c, 0, y), (0, 0, 1, height), (0, 0, 0, 1)))


def warp_view(map_bgr, camera, k):
    corners = np.float32(((0, 0), (800, 0), (800, 800), (0, 800)))
    projected = project([map_to_world(x+.5, y+.5) for x,y in corners], camera, k)
    transform = cv2.getPerspectiveTransform(corners, projected.astype(np.float32))
    return cv2.warpPerspective(map_bgr, transform, (k["width"], k["height"]),
                               flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def augment(image, points, rng, occlude=False):
    im = image.astype(np.float32)
    shade = rng.uniform(-19, 19) * np.linspace(-1, 1, WIDTH)
    balance = rng.uniform(.91, 1.09, size=3)
    im = np.clip(im * balance * rng.uniform(.68, 1.21) + rng.uniform(-12, 12) +
                 shade[None, :, None] + rng.normal(0, 2., im.shape[:2])[..., None], 0, 255).astype(np.uint8)
    if rng.random() < .4:
        im = cv2.GaussianBlur(im, (3, 3), rng.uniform(.4, 1.2))
    if occlude and rng.random() < .35:
        x, y = rng.integers(0, WIDTH), rng.integers(PAD, HEIGHT-PAD)
        w, h = rng.integers(8, 29, size=2)
        im[y:y+h, x:x+w] = rng.integers(35, 180, size=3)
        covered = ((points[:, 0] >= x-3) & (points[:, 0] < x+w+3) &
                   (points[:, 1] >= y-3) & (points[:, 1] < y+h+3))
        points[covered] = -1
    im[:PAD], im[-PAD:] = 114, 114
    return im


def warp_train(preview, mask, anchors, kinds, count, seed):
    rng = np.random.default_rng(seed)
    base_k = dict(cx=79.5, cy=44.5, width=WIDTH, height=HEIGHT-2*PAD)
    images, targets = [], []
    for i in range(count):
        kind = i % len(CLASSES)
        center = anchors[rng.choice(np.flatnonzero(kinds == kind))]
        x, y = center + rng.uniform((-.28,-.18), (.28,.18))
        if i % 9 == 0:
            x, y = rng.uniform(-1.34, 1.34, size=2)
        camera = camera_pose(x, y, rng.uniform(-math.pi, math.pi), rng.uniform(.37, .43))
        f = rng.uniform(76., 91.)
        k = dict(base_k, fx=f, fy=f)
        points = visible_points(mask, anchors, kinds, camera, k)
        im = preprocess(warp_view(preview, camera, k))
        images.append(augment(im, points, rng, True))
        targets.append(points)
    return np.asarray(images), np.asarray(targets)


def load_data(args):
    mask_bytes = args.mask.read_bytes()
    if digest(mask_bytes) != "fa5f526d741e27af830cc4b5a6c3e945ef48442670db3aabd12bd642def6f8d2":
        raise ValueError("Official map hash differs")
    mask = decode(mask_bytes, cv2.IMREAD_GRAYSCALE)
    anchors, kinds = landmarks(mask)
    pilot = load_blender(args.pilot, mask, anchors, kinds)
    smoke = load_blender(args.smoke, mask, anchors, kinds, external=True)
    if {r["track"] for r in pilot[2]} & {r["track"] for r in smoke[2]}:
        raise ValueError("Independent replay tracks overlap")
    return mask, anchors, kinds, pilot, smoke


def data_arguments(parser):
    for key in ("mask", "preview", "pilot", "smoke"):
        parser.add_argument("--" + key, required=True, type=Path)
