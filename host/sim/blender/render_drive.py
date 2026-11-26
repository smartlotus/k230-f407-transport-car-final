"""Persistent Blender subprocess for the live simulated arm camera."""
import json
import math
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

BLOCK_COLORS = {1: (.73, .014, .015), 2: (.72, .58, .008), 3: (.01, .04, .6),
                4: (.018, .47, .056), 5: (.016, .017, .019), 6: (.06, .50, .82)}
blocks = []
baked_blocks = {}


def show_materials(specs):
    for block in blocks[len(specs):]:
        block.hide_render = True
    if not specs:
        return
    if not blocks:
        spec = specs[0]
        before = set(bpy.context.scene.objects)
        bpy.ops.import_scene.gltf(filepath=spec["glb"])
        meshes = [obj for obj in bpy.context.scene.objects if obj not in before and obj.type == "MESH"]
        if len(meshes) != 1:
            raise ValueError("The frozen workcell CAD must contain one mesh")
        block = meshes[0]
        upright = Matrix.Rotation(-math.pi / 2, 4, 'X') @ block.matrix_world
        block.parent = None
        block.matrix_world = upright
        paint = bpy.data.materials.new("Workcell material color")
        paint.use_nodes = True
        block.data.materials.clear()
        block.data.materials.append(paint)
        blocks.append(block)
    while len(blocks) < len(specs):
        block = blocks[0].copy()
        material = blocks[0].material_slots[0].material.copy()
        block.material_slots[0].link = "OBJECT"
        block.material_slots[0].material = material
        bpy.context.scene.collection.objects.link(block)
        blocks.append(block)
    for block, spec in zip(blocks, specs):
        paint = next(node for node in block.material_slots[0].material.node_tree.nodes
                     if node.bl_idname == "ShaderNodeBsdfPrincipled")
        inputs = {socket.identifier: socket for socket in paint.inputs}
        inputs["Base Color"].default_value = (*BLOCK_COLORS[spec["color"]], 1.0)
        inputs["Roughness"].default_value = 0.42
        block.location = world(*spec["bottom_mm"])
        block.hide_render = False


def setup(samples, exposure, seed=None):
    scene = bpy.context.scene
    scene.camera.animation_data_clear()
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = False
    if seed is not None:
        scene.cycles.seed = seed
    scene.cycles.use_animated_seed = False
    # Stateless rendering: the same request must always give the same pixels.
    scene.render.use_persistent_data = False
    scene.render.resolution_x, scene.render.resolution_y = 640, 360
    scene.render.resolution_percentage = 100
    scene.render.threads_mode, scene.render.threads = "FIXED", 4
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.film_transparent = False
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.exposure = exposure
    scene["drive_exposure"] = exposure
    scene["drive_samples"] = samples
    # The original training scene has its own obstacles. RadarPeer selects
    # the route independently, so keep unrelated props out of these images.
    for obj in scene.objects:
        if obj.name.startswith("Obstacle "):
            obj.hide_render = True
        if obj.name.startswith("Block "):
            baked_blocks[obj.name] = obj.hide_render
    camera = scene.camera.data
    camera.type, camera.sensor_fit, camera.sensor_width = "PERSP", "HORIZONTAL", 32.0
    camera.clip_start = 0.01
    return scene


def world(x, y, z):
    return (1.2 - x / 1000, 1.2 - y / 1000, z / 1000)


def qr_board(texture):
    name = "Simulated task board"
    board = bpy.data.objects.get(name)
    if texture and board is None:
        bpy.ops.mesh.primitive_plane_add(size=1, location=world(-4, 1200, 155),
                                         rotation=(math.pi / 2, 0, -math.pi / 2))
        board = bpy.context.object
        board.name = name
        board.scale = (.080, .080, 1.)
        paper = bpy.data.materials.new("Simulated printed task")
        paper.use_nodes = True
        nodes = paper.node_tree.nodes
        image = nodes.new("ShaderNodeTexImage")
        image.image = bpy.data.images.load(texture)
        image.interpolation = "Closest"
        paint = next(node for node in nodes if node.bl_idname == "ShaderNodeBsdfPrincipled")
        inputs = {socket.identifier: socket for socket in paint.inputs}
        paper.node_tree.links.new(image.outputs["Color"], inputs["Base Color"])
        paper.node_tree.links.new(image.outputs["Color"], inputs["Emission Color"])
        inputs["Emission Strength"].default_value = .45
        board.data.materials.append(paper)
    if board is not None:
        board.hide_render = not texture


def view(scene, request):
    isolated = request.get("workcell", False)
    scene.view_settings.exposure = request.get("exposure", scene["drive_exposure"])
    scene.cycles.use_denoising = isolated
    scene.cycles.samples = max(16, scene["drive_samples"]) if isolated else scene["drive_samples"]
    for name, hidden in baked_blocks.items():
        scene.objects[name].hide_render = isolated or hidden
    specs = request.get("blocks")
    if specs is None:
        specs = [request["block"]] if "block" in request else []
    show_materials(specs)
    camera = scene.camera
    camera.data.lens = request["focal_px"] * camera.data.sensor_width / 640
    texture = request.get("qr_texture")
    qr_board(texture)
    if texture:
        dx, dy, dz = request["look_direction"]
        camera.rotation_euler = Vector((-dx, -dy, dz)).to_track_quat("-Z", "Y").to_euler()
    else:
        yaw = math.radians(request["heading_deg"]) + math.pi
        mount = request["mount"]
        optical_to_arm = Matrix([mount[i:i + 3] for i in range(0, 9, 3)])
        optical_to_blender_camera = Matrix.Diagonal(Vector((1.0, -1.0, -1.0)))
        camera.rotation_euler = (Matrix.Rotation(yaw, 3, "Z") @ optical_to_arm
                                 @ optical_to_blender_camera).to_euler()
    camera.location = world(*request["optical_mm"])
    scene.render.filepath = request["output"]
    bpy.context.view_layer.update()
    uv = []
    for point in request.get("probe_mm", []):
        p = world_to_camera_view(scene, camera, Vector(world(*point)))
        uv.append([640 * p.x - 0.5, 360 * (1 - p.y) - 0.5])
    if bpy.ops.render.render(write_still=True) != {"FINISHED"}:
        raise RuntimeError("Blender render did not finish")
    return {"probe_uv": uv}


def emit(response):
    print("K230_RENDER " + json.dumps(response, allow_nan=False), flush=True)


def main():
    args = sys.argv[sys.argv.index("--") + 1:]
    seed = int(args[2]) if len(args) > 2 else None   # default: the scene's own seed
    scene = setup(int(args[0]), float(args[1]), seed)
    emit({"blender": bpy.app.version_string})
    for line in sys.stdin:
        request = json.loads(line)
        try:
            emit(view(scene, request))
        except Exception as error:
            emit({"error": str(error)})
            raise


if __name__ == "__main__":
    main()
