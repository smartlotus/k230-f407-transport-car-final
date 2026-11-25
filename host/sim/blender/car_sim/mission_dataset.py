"""Record frame labels from the settled Blender scene beside the control trace."""

from collections import Counter
from pathlib import Path

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

from build_scene import labels, write_json


class MissionDataset:
    def __init__(self, scene, rig, blocks, out, case):
        self.scene, self.rig, self.blocks, self.out, self.case = scene, rig, blocks, out, case
        self.frames = []
        self.seen = set()
        self.counts = Counter()
        self.coverage = Counter()

    def sample(self, request):
        if request.get("kind") == "qr" or self.scene.camera != self.rig["camera"]:
            return
        mode, feature, color = ("ROAD", "road", None) if request.get("kind") == "road" else request["description"]
        rgb = Path(request["image"]).relative_to(self.out).as_posix()
        family = (mode, feature)
        per_feature = 4 if feature == "empty_rings" else 6
        per_color = 3 if color is not None else per_feature
        group = (*family, color)
        # Reprocessing one camera exposure does not add a second data point.
        if rgb in self.seen or self.counts[family] >= per_feature or self.coverage[group] >= per_color:
            return
        self.seen.add(rgb)
        self.counts[family] += 1
        self.coverage[group] += 1
        camera = self.scene.camera
        mask = f"dataset/semantic-{len(self.frames):03d}.png"
        active = {key: block for key, block in self.blocks.items() if not block.hide_render}
        projected = labels(self.scene, camera, active, self.out / mask)
        origin = camera.matrix_world.translation
        deps = bpy.context.evaluated_depsgraph_get()
        annotations = []
        for (batch, block_color), obj in active.items():
            center = obj.matrix_world @ Vector((0, 0, .06))
            p = world_to_camera_view(self.scene, camera, center)
            if not (p.z > 0 and 0 <= p.x < 1 and 0 < p.y <= 1):
                continue
            hit, point, _, _, surface, _ = self.scene.ray_cast(deps, origin, center - origin, distance=8)
            visible = bool(hit and surface == obj and (point - center).length < .0002)
            annotations.append({"batch": batch, "color_id": block_color,
                                "center_xy": [640 * p.x, 360 * (1 - p.y)],
                                "visible": visible, "occluded_by_jaw": bool(
                                    hit and not visible and surface.name.startswith("GRIPPER |"))})
        self.frames.append({
            "rgb": rgb, "mask": mask, "pose": mode, "feature": feature, "target_color": color,
            "requested_slot": request.get("slot"), "window_xyxy": request.get("window"),
            "world_from_camera": [list(row) for row in camera.matrix_world],
            "topfaces": projected, "center_visibility": annotations,
        })

    def write(self, report):
        write_json(self.out / "dataset.json", {
            "split": self.case["split"], "group": self.case["layout_family"], "key": self.case["key"],
            "seed": self.case["seed"], "mode_counts": dict(Counter(row["pose"] for row in self.frames)),
            "feature_counts": {f"{mode}/{feature}": count for (mode, feature), count in self.counts.items()},
            "frames": self.frames,
            "episode": report,
        })
