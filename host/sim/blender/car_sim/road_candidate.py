"""Apply a simulation-only gray-road adapter without changing the frozen logits."""

import numpy as np

from fit_adapter import FEATURES, probabilities
from perception import ROAD_SHA


class RoadCandidate:
    def __init__(self, path):
        with np.load(path, allow_pickle=False) as weights:
            if str(weights["frozen_onnx_sha256"]) != ROAD_SHA or tuple(weights["features"]) != FEATURES:
                raise ValueError("Road adapter feature or frozen weight fingerprint differs")
            self.weights = weights["weights"]
            self.bias = float(weights["bias"])
            self.threshold = float(weights["threshold"])
        if (self.weights.shape != (len(FEATURES),) or not np.isfinite(self.weights).all()
                or not np.isfinite(self.bias) or not 0 < self.threshold <= 1):
            raise ValueError("Invalid gray-road adapter coefficients")

    def classify(self, rgb, logits):
        gray = probabilities(rgb, logits, self.weights, self.bias) >= self.threshold
        non_gray = logits[..., 1:].argmax(axis=-1) + 1
        return np.where(gray, 0, non_gray).astype(np.uint8)
