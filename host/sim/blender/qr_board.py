"""Simulated QR board with the K230 tracker and an OpenCV host image shim."""

from hashlib import sha256
import math

from app.perception.vision_adapter import VisionAdapter
from host.ref.camera import lens_body
from host.sim.blender.closed_loop import place_camera
from host.sim.blender.process_closed_loop import CAMERA_ARM, PROFILE


class QRImage:
    def __init__(self, gray, decoder):
        self.gray = gray
        self.decoder = decoder

    def width(self):
        return self.gray.shape[1]

    def height(self):
        return self.gray.shape[0]

    def to_grayscale(self):
        return self

    def find_qrcodes(self, *, roi):
        import cv2

        x, y, width, height = roi
        view = self.gray[y:y + height, x:x + width]
        code = self.decoder.detectAndDecode(view)[0]
        if not code:
            enlarged = cv2.resize(view, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
            code = self.decoder.detectAndDecode(enlarged)[0]
        return (QRPayload(code),) if code else ()


class QRPayload:
    def __init__(self, text):
        self.text = text

    def payload(self):
        return self.text


class RenderedQR:
    def __init__(self, rig, camera, model, out, task):
        import cv2
        import numpy as np

        self.rig = rig
        self.camera = camera
        self.model = model
        self.out = out
        self.cv = cv2
        self.decoder = cv2.QRCodeDetector()
        self.adapter = VisionAdapter({"MODE_CAMERA": {"QR": "QR"}, "CAMERA_IDS": ("QR",),
                                      "QR_ROI": (120, 50, 400, 260),
                                      "QR_REPEAT_CONFIRMED_OBSERVATION": True}, wire_pixels=True)
        self.profile = {**PROFILE, "pose_id": "blender-qr-assumed"}
        texture = out / "qr-texture.png"
        modules = cv2.QRCodeEncoder_create().encode(task)
        modules = np.pad(modules, 4, constant_values=255)
        pixels = cv2.resize(modules, (512, 512), interpolation=cv2.INTER_NEAREST)
        texture.write_bytes(cv2.imencode(".png", pixels)[1].tobytes())
        self.texture = camera._worker_path(texture)
        self.confirmed = out / "qr-confirmed.png"
        self.frames = []
        self.image = None
        self.previous_request = None

    def detect(self, frame):
        import numpy as np

        pose = self.rig.truth()
        arm = self.rig.car.arm_feedback()["actual"]
        view = dict(theta_rad=math.radians(arm["yaw_deg"]), height_mm=arm["lift_mm"])
        request = place_camera(pose, lens_body(CAMERA_ARM, view), view, self.model)
        yaw = math.radians(pose[2])
        # Bench QR optics are unmeasured. Use the archived board size with a
        # tighter, side-looking optical profile than the measured nadir view.
        request.update(qr_texture=self.texture, workcell=True, exposure=-1.4, focal_px=800.,
                       look_direction=(-math.cos(yaw), -math.sin(yaw), -math.tan(math.radians(24))))
        if self.previous_request != request:
            self.camera.render(request)
            self.png = self.camera.output.read_bytes()
            self.image = QRImage(self.cv.imdecode(np.frombuffer(self.png, dtype=np.uint8),
                                                 self.cv.IMREAD_GRAYSCALE), self.decoder)
            self.previous_request = request
            self.digest = sha256(self.png).hexdigest()
        row = self.adapter.detect("QR", {**frame, "camera_id": "QR", "image": self.image,
                                         "image_profile": self.profile, "is_simulated": False})
        self.frames.append(dict(frame_id=row["frame_id"], status=row["status"], reason=row["reason"],
                                payload=row["raw_payload"], image_sha256=self.digest))
        if row["status"] == "OK" and not self.confirmed.exists():
            self.confirmed.write_bytes(self.png)
        return row
