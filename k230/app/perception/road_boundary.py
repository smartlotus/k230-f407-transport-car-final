"""Bench-only comparison of RGB and RoadNet verification of road boundaries."""
import math

from app.perception.field_features import _sha256

SOURCE_W, SOURCE_H = 640, 360
SCALE = 4
INPUT = (1, 3, 192, 320)
OUTPUT = (1, 7, 192, 320)
ROADNET_SHA256 = "cba11c87ce36305ffac6dee18b65b4f1e5b47070e00a2f9e706d0aee72a4980e"
GRAY, YELLOW, BLUE = 0, 1, 3  # frozen RoadNet class order
EDGE_CLASSES = {YELLOW: 0, BLUE: 2}


def rgb_label(pixel):
    if pixel is None:
        return None
    r, g, b = pixel
    hi, lo = max(pixel), min(pixel)
    if 55 <= hi <= 205 and (hi - lo) * 5 <= hi:
        return GRAY
    if r >= 95 and g >= 85 and min(r, g) - b >= 32 and abs(r - g) <= 65:
        return YELLOW
    if b >= 75 and b - max(r, g) >= 24:
        return BLUE
    return None


def roadnet_label(logits, x, y):
    row, col = y // 2 + 6, x // 2
    best = second = -float("inf")
    kind = None
    for label in range(7):
        value = float(logits[0, label, row, col])
        if not math.isfinite(value):
            return None
        if value > best:
            kind, best, second = label, value, best
        elif value > second:
            second = value
    return kind if best - second >= 0.5 else None


def boundary_rows(segments, classify):
    """Verify both sides of each candidate and orient its right normal toward gray."""
    candidates = []
    for x1, y1, x2, y2 in segments:
        dx, dy = x2 - x1, y2 - y1
        length = math.sqrt(dx * dx + dy * dy)
        if length < 80:
            continue
        nrx, nry = 12 * dy / length, -12 * dx / length
        votes = {}
        for fraction in (0.25, 0.5, 0.75):
            u, v = x1 + fraction * dx, y1 + fraction * dy
            pair = []
            for direction in (1, -1):
                x, y = round(u + direction * nrx), round(v + direction * nry)
                pair.append(classify(x, y) if 0 <= x < SOURCE_W and 0 <= y < SOURCE_H else None)
            right, left = pair
            if right == GRAY and left in EDGE_CLASSES:
                key = EDGE_CLASSES[left], False
            elif left == GRAY and right in EDGE_CLASSES:
                key = EDGE_CLASSES[right], True
            else:
                continue
            votes[key] = votes.get(key, 0) + 1
        for (kind, reverse), count in votes.items():
            if count < 2:
                continue
            points = (x2, y2, x1, y1) if reverse else (x1, y1, x2, y2)
            middle = ((x1 + x2) // 2, (y1 + y2) // 2)
            row = (kind,) + tuple(value * 10 for value in points) + (count * 100 // 3,)
            candidates.append((count, length, middle, row))
    candidates.sort(key=lambda item: (-item[0], -item[1]))
    selected = []
    for _, _, center, row in candidates:
        if any(row[0] == old[0] and abs(center[0] - point[0]) <= 16 and
               abs(center[1] - point[1]) <= 16 for point, old in selected):
            continue
        selected.append((center, row))
        if len(selected) == 2:
            break
    return tuple(row for _, row in selected)


class RoadBoundary:
    def __init__(self, mode, model_path=None):
        if mode not in ("classical", "roadnet") or (mode == "roadnet" and not model_path):
            raise ValueError("RoadNet comparison requires the frozen roadnet.kmodel path")
        self.mode, self.model_path = mode, model_path
        self.inferences = 0
        self.nn = self.kpu = self.ai2d = self.builder = self.destination = self.backing = None

    def start(self):
        if self.mode != "roadnet" or self.kpu is not None:
            return
        if _sha256(self.model_path) != ROADNET_SHA256:
            raise ValueError("Wrong RoadNet KModel")
        import nncase_runtime as nn
        from ulab import numpy as np

        self.nn = nn
        try:
            self.kpu = nn.kpu()
            self.kpu.load_kmodel(self.model_path)
            if self.kpu.inputs_size() != 1 or self.kpu.outputs_size() != 1:
                raise ValueError("Unexpected RoadNet tensor count")
            self.backing = np.zeros(INPUT, dtype=np.uint8)
            self.destination = nn.from_numpy(self.backing)
            self.kpu.set_input_tensor(0, self.destination)
            self.ai2d = nn.ai2d()
            self.ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
                                 np.uint8, np.uint8)
            self.ai2d.set_pad_param(True, [0, 0, 0, 0, 6, 6, 0, 0], 0, [114] * 3)
            self.ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.builder = self.ai2d.build([1, 3, SOURCE_H, SOURCE_W], list(INPUT))
        except BaseException:
            self.close()
            raise

    def detect(self, picture):
        if (picture.width(), picture.height()) != (SOURCE_W, SOURCE_H):
            raise ValueError("Unexpected road boundary frame size")
        gray = picture.to_grayscale(x_size=SOURCE_W // SCALE, y_size=SOURCE_H // SCALE)
        native = gray.find_lines(threshold=600, theta_margin=8, rho_margin=8)
        # Native line magnitude caps side verification work on cluttered frames.
        native = sorted(native, key=lambda line: -line.magnitude())[:12]
        segments = [(line.x1() * SCALE + 2, line.y1() * SCALE + 2,
                     line.x2() * SCALE + 2, line.y2() * SCALE + 2) for line in native]
        if not segments:
            return ()
        if self.mode == "classical":
            return boundary_rows(segments, lambda x, y: rgb_label(picture.get_pixel(x, y, rgbtuple=1)))
        rgb = picture.to_rgb888()
        packed = rgb.to_numpy_ref()
        if tuple(packed.shape) != (SOURCE_H, SOURCE_W, 3):
            raise ValueError("Unexpected packed RoadNet RGB frame")
        planar = packed.reshape((SOURCE_W * SOURCE_H, 3)).transpose().copy()
        source = self.nn.from_numpy(planar.reshape((1, 3, SOURCE_H, SOURCE_W)))
        self.builder.run(source, self.destination)
        self.kpu.run()
        self.inferences += 1
        output = self.kpu.get_output_tensor(0)
        logits = output.to_numpy()
        if tuple(logits.shape) != OUTPUT:
            raise ValueError("Unexpected RoadNet output shape")
        return boundary_rows(segments, lambda x, y: roadnet_label(logits, x, y))

    def close(self):
        self.nn = self.kpu = self.ai2d = self.builder = self.destination = self.backing = None
