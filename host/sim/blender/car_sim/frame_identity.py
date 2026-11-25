"""Identify near-repeated camera views across training and evaluation partitions."""

from collections import defaultdict

import cv2
import numpy as np


class FrameIdentity:
    def __init__(self, luminance_limit=.025, chroma_limit=1.5):
        self.luminance_limit = luminance_limit
        self.chroma_limit = chroma_limit
        self.references = defaultdict(list)

    @staticmethod
    def signature(image):
        small = cv2.resize(image, (32, 18), interpolation=cv2.INTER_AREA)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)
        light = lab[..., 0]
        normalized = (light - light.mean()) / max(float(light.std()), 10.)
        return normalized, lab[..., 1:]

    def inspect(self, rgb, partition, mode, source):
        light, chroma = self.signature(rgb)
        references = self.references[mode]
        for previous_partition, previous_source, previous_light, previous_chroma in references:
            if partition == previous_partition:
                continue
            gap = float(np.mean(np.abs(light - previous_light)))
            if gap > self.luminance_limit:
                continue
            color_gap = float(np.mean(np.abs(chroma - previous_chroma)))
            if color_gap <= self.chroma_limit:
                return {"source": previous_source, "partition": previous_partition,
                        "normalized_luminance_mae": gap, "lab_chroma_mae": color_gap}
        references.append((partition, source, light, chroma))
        return None
