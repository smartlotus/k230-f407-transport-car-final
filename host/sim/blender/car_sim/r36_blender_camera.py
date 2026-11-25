"""Blender CPU camera worker for the R36 visual-inertial bench."""

import json
from pathlib import Path
import sys

import bpy
from mathutils import Vector


def emission(name, color=None, path=None):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes = material.node_tree.nodes
    nodes.clear()
    output = nodes.new("ShaderNodeOutputMaterial")
    lamp = nodes.new("ShaderNodeEmission")
    material.node_tree.links.new(lamp.outputs[0], output.inputs["Surface"])
    if path:
        texture = nodes.new("ShaderNodeTexImage")
        texture.image = bpy.data.images.load(str(path), check_existing=True)
        texture.interpolation = "Closest"
        material.node_tree.links.new(texture.outputs["Color"], lamp.inputs["Color"])
    else:
        lamp.inputs["Color"].default_value = color
    return material


def plane(name, center, size, material):
    bpy.ops.mesh.primitive_plane_add(size=size, location=center)
    obj = bpy.context.object
    obj.name = name
    obj.data.materials.append(material)


def main(folder):
    spec = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    scene = bpy.context.scene
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene.view_settings.view_transform = "Standard"
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 1
    scene.cycles.use_denoising = False
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 4
    scene.render.resolution_x = spec["width"]
    scene.render.resolution_y = spec["height"]
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"

    plane("Floor", (0, 0, 0), 4., emission("Floor appearance", (.65, .65, .65, 1)))
    for key, coordinate in spec["landmarks_mm"].items():
        x, y = (value * .001 for value in coordinate)
        image = folder / f"tag-{key}.png"
        plane(f"AprilTag {key}", (x, y, .0001), .060, emission(key, path=image))
    optics = bpy.data.cameras.new("Fixed downward camera")
    optics.type = "ORTHO"
    optics.ortho_scale = spec["width"] * spec["mm_per_pixel"] * .001
    sensor = bpy.data.objects.new(optics.name, optics)
    scene.collection.objects.link(sensor)
    scene.camera = sensor
    print("R36_CAMERA_READY", flush=True)

    for line in sys.stdin:
        request = json.loads(line)
        x, y, yaw = request["pose"]
        sensor.location = Vector((x, y, .40))
        sensor.rotation_euler = (0., 0., yaw)
        scene.render.filepath = request["path"]
        bpy.ops.render.render(write_still=True)
        print("R36_CAMERA_DONE", flush=True)


if __name__ == "__main__":
    main(Path(sys.argv[sys.argv.index("--") + 1]))
