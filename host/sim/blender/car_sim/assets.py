"""Locations of the portable, immutable R2 inputs."""

import argparse
import hashlib
import json
from pathlib import Path


ASSETS = {
    "manifest": "assets/r2/SHA256.json",
    "field": "assets/r2/field/field_gray_v1.blend",
    "floor_mask": "assets/r2/field/field_mask.png",
    "material": "assets/r2/material/material_block.glb",
    "cad_receipt": "assets/r2/material/model_validation.json",
    "road_onnx": "assets/r2/models/roadnet.onnx",
    "topface_onnx": "assets/r2/models/topface.onnx",
    "rules": "assets/r2/rules/official-2027-task.pdf",
}


def asset_path(hub, key):
    return Path(hub) / ASSETS[key]


def replay_dir(hub):
    return Path(hub) / "assets/r2/replay"


def verify(hub):
    manifest = asset_path(hub, "manifest")
    entries = json.loads(manifest.read_text(encoding="utf-8"))["files"]
    for name, expected in entries.items():
        file = manifest.parent / name
        if not file.is_file() or hashlib.sha256(file.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Frozen input differs: {name}")
    return len(entries)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true", required=True)
    parser.add_argument("--hub", type=Path, default=Path(__file__).resolve().parents[2])
    arguments = parser.parse_args()
    print(f"Verified {verify(arguments.hub)} frozen R2 workspace inputs")
