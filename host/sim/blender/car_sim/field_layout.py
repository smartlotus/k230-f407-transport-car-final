"""Apply a declared field variant and export independent obstacle geometry."""


QR_NAMES = ("QR / A4 / assumed pose", "QR / task code")
OBSTACLE_NAMES = ("Obstacle 0", "Turntable")


def apply_layout(scene, layout):
    if not layout:
        return
    for name in QR_NAMES:
        board = scene.objects[name]
        board.location.y += layout["qr_y_offset_m"]
        board.location.z += layout["qr_z_offset_m"]
    obstacle = scene.objects["Obstacle 0"]
    obstacle.location.x, obstacle.location.y = layout["obstacle_center_m"]


def fixture_geometry(scene):
    obstacles = []
    for name in OBSTACLE_NAMES:
        obj = scene.objects[name]
        obstacles.append({"name": name, "center_m": [obj.location.x, obj.location.y],
                          "radius_m": max(obj.dimensions.x, obj.dimensions.y) / 2,
                          "top_m": obj.location.z + obj.dimensions.z / 2})
    return obstacles
