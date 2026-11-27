"""R37 field-landmark features for the v2 link (K frames).

``decode`` reproduces the frozen legacy decoder's points; ``to_source`` maps
160x96 padded model-input pixels to 640x360 source pixels per
docs/contracts/protocol-v2.md section 6. ``FieldFeatures`` wraps KPU
inference on CanMV; host tests inject ``detector`` instead.
"""
import math

ROWS, COLS = 24, 40
INPUT = (1, 3, 96, 160)
OUTPUT = (1, 12, ROWS, COLS)
MODEL_W, MODEL_H = 160, 96
SOURCE_W, SOURCE_H = 640, 360
PAD_ROWS = 3
STRIDE = 4
HALF = 1.5
MAX_POINTS = 12
THRESHOLD = -0.200670695
KMODEL_SHA256 = "2a3825cc6059cc7ce676497923f6253b30a8f7b94c5fb6abc6a866c02d27d26e"
U_MAX, V_MAX = 6399, 3599


def decode(logits, threshold=THRESHOLD, row_max=None):
    """Heatmap logits -> [(kind, x_model, y_model, score01)] in 160x96 model coords.

    ``logits`` is indexed ``logits[0][plane][row, col]`` (ulab and numpy both
    support this). Identical output to the frozen legacy ``decode``; the
    3x3 local-maximum check only runs on cells that pass ``threshold``.
    """
    points = []
    planes = logits[0]
    for kind in range(4):
        scores = planes[kind]
        # Native reduction skips threshold-negative rows. Neighborhood checks
        # still read the original logits, including nonfinite neighbors.
        maxima = row_max(scores, axis=1) if row_max is not None else None
        dx, dy = planes[kind * 2 + 4], planes[kind * 2 + 5]
        for row in range(ROWS):
            if maxima is not None and float(maxima[row]) < threshold:
                continue
            for col in range(COLS):
                value = float(scores[row, col])
                if not math.isfinite(value) or value < threshold:
                    continue
                peak = True
                for y in range(max(0, row - 1), min(ROWS, row + 2)):
                    for x in range(max(0, col - 1), min(COLS, col + 2)):
                        if float(scores[y, x]) > value:
                            peak = False
                            break
                    if not peak:
                        break
                if not peak:
                    continue
                ox, oy = float(dx[row, col]), float(dy[row, col])
                if not math.isfinite(ox) or not math.isfinite(oy):
                    continue
                ox, oy = max(-.6, min(.6, ox)), max(-.6, min(.6, oy))
                points.append((kind, STRIDE * (col + ox), STRIDE * (row + oy),
                               1 / (1 + math.exp(-min(50, value)))))
    points.sort(key=lambda row: -row[3])
    return points[:MAX_POINTS]


def to_source(x_model, y_model):
    """160x96 padded model-input pixel -> (u, v) float pixels in the 640x360 frame.

    The board resize is 4x half-pixel aligned, so a model-input pixel maps to
    source ``4 * coord + 1.5``; the top PAD_ROWS input rows are the 114 pad and
    do not exist in the source image.
    """
    return STRIDE * x_model + HALF, STRIDE * (y_model - PAD_ROWS) + HALF


def _sha256(path):
    import binascii
    import hashlib
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        while True:
            block = stream.read(4096)
            if not block:
                break
            h.update(block)
    return binascii.hexlify(h.digest()).decode()


class FieldFeatures:
    """Arm-camera field features; ``observe`` yields K-frame point rows."""

    camera_id = "ARM"

    def __init__(self, config, detector=None, model_path=None):
        from app.perception.common import setting
        self.config = config
        self.detector = detector
        self.use_row_max = setting(config, "R37_ROW_MAX", True)
        self.row_max = None
        self.model_path = model_path or setting(config, "FIELD_MODEL_PATH")
        self.kpu = self.ai2d = self.builder = self.buffer = self.tensor = None

    def start(self):
        if self.detector is not None:
            return
        if not self.model_path:
            raise ValueError("FIELD_MODEL_PATH is not configured")
        if _sha256(self.model_path) != KMODEL_SHA256:
            raise ValueError("Wrong R37 field heatmap kmodel")
        import nncase_runtime as nn
        from ulab import numpy as np
        self.row_max = np.max if self.use_row_max else None
        self.kpu = nn.kpu()
        self.kpu.load_kmodel(self.model_path)
        if self.kpu.inputs_size() != 1 or self.kpu.outputs_size() != 1:
            raise ValueError("Unexpected keypoint KModel graph")
        self.buffer = np.zeros(INPUT, dtype=np.uint8)
        self.tensor = nn.from_numpy(self.buffer)
        self.kpu.set_input_tensor(0, self.tensor)
        self.ai2d = nn.ai2d()
        self.ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
                            np.uint8, np.uint8)
        self.ai2d.set_pad_param(True, [0, 0, 0, 0, PAD_ROWS, PAD_ROWS, 0, 0], 0,
                                [114, 114, 114])
        self.ai2d.set_resize_param(True, nn.interp_method.tf_bilinear,
                                   nn.interp_mode.half_pixel)
        self.builder = self.ai2d.build([1, 3, SOURCE_H, SOURCE_W],
                                       [1, 3, MODEL_H, MODEL_W])

    def detect(self, raw):
        """Raw frame image -> decode() rows in 160x96 model coordinates."""
        if self.detector is not None:
            return self.detector(raw)
        import nncase_runtime as nn
        rgb = raw.to_rgb888(x_size=SOURCE_W, y_size=SOURCE_H)
        pixels = rgb.to_numpy_ref()
        if tuple(pixels.shape) != (SOURCE_H, SOURCE_W, 3):
            raise ValueError("Unexpected arm RGB buffer")
        planar = pixels.reshape((SOURCE_H * SOURCE_W, 3)).transpose().copy().reshape(
            (1, 3, SOURCE_H, SOURCE_W))
        self.builder.run(nn.from_numpy(planar), self.tensor)
        self.kpu.run()
        output = self.kpu.get_output_tensor(0).to_numpy()
        if tuple(output.shape) != OUTPUT:
            raise ValueError("Unexpected keypoint output tensor")
        return decode(output, row_max=self.row_max)

    def observe(self, frame):
        """Arm-camera frame -> ((kind, u10, v10, score100) ... , ()) or None."""
        if (not frame or frame.get("camera_id") != self.camera_id or
                frame.get("is_simulated")):
            return None
        found = self.detect(frame["image"])
        rows = []
        for kind, x_model, y_model, score in found:
            kind = int(kind)
            if not 0 <= kind <= 3:
                continue
            u, v = to_source(float(x_model), float(y_model))
            u10 = min(U_MAX, max(0, int(round(u * 10))))
            v10 = min(V_MAX, max(0, int(round(v * 10))))
            s100 = min(100, max(0, int(round(float(score) * 100))))
            rows.append((kind, u10, v10, s100))
        rows.sort(key=lambda row: -row[3])
        return tuple(rows[:MAX_POINTS]), ()

    def close(self):
        if self.kpu is not None or self.builder is not None:
            import gc
            import nncase_runtime as nn
            self.kpu = self.ai2d = self.builder = self.buffer = self.tensor = None
            gc.collect()
            nn.shrink_memory_pool()
