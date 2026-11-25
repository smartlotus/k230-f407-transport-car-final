"""Run the archived a08 CameraXY routes on actual rendered navigation frames."""

import argparse
from collections import deque
import hashlib
import json
from pathlib import Path
import sys
from zipfile import ZipFile

import numpy as np
import onnxruntime as ort
from PIL import Image


ARCHIVE_SHA256 = "8ae867de0bf057d861a225c50e0f0b2efa429db4d6530122fb95ac9f5ef64648"
WEIGHTS = {
    "cnn1": (1, "59e2283519c8cc49f77d93c65ebc7663abcd46b374c22958db388c07af0e24cb"),
    "tcn4": (4, "6b85f7197a78730e9a577f41eb282c7f7a512e7e33e45ab5c761c975f27ea75b"),
}
AXIS = np.arange(-1.175, 1.2, .050)
X, Y = np.meshgrid(AXIS, AXIS)
ANCHORS = np.column_stack((X.ravel(), Y.ravel()))


def ai2d_input(path):
    with Image.open(path) as img:
        rgb = np.asarray(img.convert("RGB")).transpose(2, 0, 1)
    if rgb.shape != (3, 360, 640):
        raise ValueError("CameraXY input must be rendered at 640×360")
    # The delivered AI2D contract uses 4:1 half-pixel bilinear then RGB114 padding.
    total = rgb[:, 1::4, 1::4].astype(np.uint16)
    total += rgb[:, 1::4, 2::4]
    total += rgb[:, 2::4, 1::4]
    total += rgb[:, 2::4, 2::4]
    result = np.full((3, 96, 160), 114, dtype=np.uint8)
    result[:, 3:93] = (total + 2) // 4
    return result


class CameraXY:
    def __init__(self, archive, mode):
        with archive.open("rb") as f:
            if hashlib.file_digest(f, "sha256").hexdigest() != ARCHIVE_SHA256:
                raise ValueError("Archived a08 model ZIP identity differs")
        count, expected = WEIGHTS[mode]
        with ZipFile(archive) as z:
            raw = z.read(f"models/{mode}/camera_xy.onnx")
        if hashlib.sha256(raw).hexdigest() != expected:
            raise ValueError(f"{mode} ONNX identity differs")
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.model = ort.InferenceSession(raw, sess_options=options, providers=["CPUExecutionProvider"])
        if self.model.get_inputs()[0].shape != [1, 3 * count, 96, 160]:
            raise ValueError("ONNX history window differs")
        self.window = deque(maxlen=count)
        self.last_tick = None

    def observe(self, image, tick, prior_m):
        rgb = ai2d_input(image)
        # Render intervals are in virtual ticks. Break history across manipulation or gaps.
        if self.last_tick is None or tick - self.last_tick > 19:
            self.window.clear()
        self.last_tick = tick
        while len(self.window) < self.window.maxlen - 1:
            self.window.append(rgb)
        self.window.append(rgb)
        data = np.concatenate(self.window, axis=0)[None].astype(np.float32) / 255.
        logits = self.model.run(["location_logits"], {"rgb_window": data})[0][0]
        if logits.shape != (2304,) or not np.isfinite(logits).all():
            raise ValueError("Invalid model outputs")
        likelihood = np.exp(logits.astype(np.float64) - logits.max())
        likelihood /= likelihood.sum()
        distance2 = ((ANCHORS - prior_m) ** 2).sum(axis=1)
        local = distance2 <= .15 ** 2
        posterior = likelihood * np.exp(-distance2 / (2 * .060 ** 2))
        total = posterior.sum()
        local_mass = float(likelihood[local].sum())
        return {
            "raw_camera_xy_m": ANCHORS[int(logits.argmax())].tolist(),
            "conditioned_camera_xy_m": (posterior @ ANCHORS / total).tolist() if total > 0. else None,
            "local_visual_mass": local_mass,
            "raw_peak": float(likelihood.max()),
            "image_sha256": hashlib.sha256(image.read_bytes()).hexdigest(),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("mode", choices=WEIGHTS)
    args = parser.parse_args()
    xy = CameraXY(args.archive, args.mode)
    for line in sys.stdin:
        data = json.loads(line)
        result = xy.observe(Path(data["image"]), data["tick"], data["prior_m"])
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
