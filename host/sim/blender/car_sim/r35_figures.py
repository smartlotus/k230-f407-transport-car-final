"""Render an exportable summary of paired trajectories and measured XY errors."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from PIL import Image

from assets import asset_path
from campaign_ledger import read_json


COLORS = {"cnn1": "#1D65AA", "tcn4": "#C44826"}


def render(hub, audit, campaigns, out):
    with Image.open(asset_path(hub, "floor_mask")) as image:
        floor = np.array(image.convert("L"))
    palette = np.full((256, 3), (245, 245, 245), dtype=np.uint8)
    palette[0], palette[1], palette[3] = (227, 231, 236), (255, 241, 214), (177, 209, 234)
    fig, axes = plt.subplots(1, len(campaigns) + 1, figsize=(5.3 * (len(campaigns) + 1), 5.4),
                             layout="constrained")
    for base, ax in zip(campaigns, axes[:-1]):
        ax.imshow(palette[floor], extent=(-1.5, 1.5, -1.5, 1.5))
        ax.set_xlim(-1.25, 1.25)
        ax.set_ylim(-1.25, 1.25)
        ax.set_xlabel("Field X (m)")
        ax.set_ylabel("Field Y (m)")
        scenarios = read_json(base / "manifest.json")["cases"]
        for group in scenarios:
            ax.set_title(f"{group['start_id']} · {group['task']} · {group['variant']}")
        for case in sorted(base.glob("*-fused-*")):
            if not (case / "round-run.json").exists():
                continue
            run = read_json(case / "round-run.json")
            model = run["navigation_sensors"]["model"]
            for i, leg in enumerate(run["motion"]):
                path = np.array([leg["integrated_start"], *[
                    row["integrated_pose"] for row in leg["samples"]
                ]])
                ax.plot(path[:, 0], path[:, 1], color=COLORS[model], linewidth=1.4, alpha=.85,
                        linestyle="solid" if model == "cnn1" else "dashed",
                        label=f"{model.upper()} · {run['result']['status']}" if i == 0 else None)
            if model != "cnn1":
                continue
            for fixture in run["field_fixture_geometry"]:
                dynamic = "active_from_tick" in fixture
                ax.add_patch(Circle(fixture["center_m"], fixture["radius_m"],
                                    color="#5c2d65" if dynamic else "#77927d", alpha=.85))
                if dynamic:
                    x, y = fixture["center_m"]
                    ax.annotate("radar blocker", (x, y), (x + .08, y - .15), fontsize=8,
                                arrowprops={"arrowstyle": "-", "color": "#5c2d65"})
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="lower left", fontsize=8, framealpha=.9)

    ax = axes[-1]
    sets = list(audit["same_image_sequence"].values())
    pos = np.arange(len(sets))
    for i, (model, color) in enumerate(COLORS.items()):
        ax.bar(pos + (i - .5)*.30, [r[model]["global"]["median_mm"] for r in sets],
               width=.30, color=color, label=model.upper())
    if sets:
        ax.set_xticks(pos, [f"Start {i + 1}" for i in pos])
    ax.set_ylabel("Global median CameraXY error (mm)")
    ax.set_title("Same captured frames")
    ax.axhline(85, color="#555555", linewidth=1, linestyle="--", label="85 mm reference")
    ax.legend(loc="upper right", fontsize=8)
    ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(out, dpi=155)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--audit", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("campaigns", nargs="+", type=Path)
    args = parser.parse_args()
    render(args.hub, read_json(args.audit), args.campaigns, args.out)
