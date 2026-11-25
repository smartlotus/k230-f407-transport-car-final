"""Staged frame acquisition. No board is accessed by importing this module."""
from app.perception.common import now_ms, setting


class CameraManager:
    def __init__(self, config=None, sensor_factory=None, display=None, media=None, clock_ms=None, field_usb=None):
        if config is None:
            from app import config as defaults
            config = defaults
        self.config = config
        self.sensor_factory = sensor_factory
        self.display = display
        self.media = media
        self.field_usb = field_usb
        self.clock_ms = clock_ms or now_ms
        self.sensors = {}
        self.frame_id = 0
        self.started = False
        self.media_started = False
        self.display_started = False
        self.close_errors = []
        self.successful_cameras = set()

    def camera_for_mode(self, mode):
        camera_id = setting(self.config, "MODE_CAMERA", {}).get(mode)
        if camera_id is None:
            return None
        ids = tuple(setting(self.config, "CAMERA_IDS", (2,)))
        if camera_id not in ids and setting(self.config, "DESKTOP_SINGLE_CAMERA", False) and len(ids) == 1:
            return ids[0]
        return camera_id

    def _topface_channel(self, camera_id):
        device = setting(self.config, "CAMERA_ARM_DEVICE")
        return camera_id == (2 if device is None else device) and setting(self.config, "TOPFACE_MODEL_ROOT")

    def get_task_frame(self, mode):
        """Capture a task frame, retaining calibrated source geometry and logical role."""
        role = self.camera_for_mode(mode)
        if role not in ("ARM", "QR"):
            return self.get_frame(role, mode=mode)
        arm = setting(self.config, "CAMERA_ARM_DEVICE")
        qr = setting(self.config, "CAMERA_QR_DEVICE")
        device = qr if role == "QR" and qr is not None else arm
        if type(device) is int:
            frame = self.get_frame(device, mode=mode)
        elif device is not None and getattr(self.field_usb, "device", None) == device:
            frame = self.get_frame("UVC")
            if frame is not None:
                raw = frame["image"]
                if raw.width() * 360 != raw.height() * 640:
                    raise ValueError("ARM UVC source must have a 16:9 active image")
                frame["image"] = raw.to_rgb888(x_size=640, y_size=360).to_rgb565()
                frame["width"], frame["height"] = 640, 360
                frame["image_profile"] = {"width": 640, "height": 360, "crop": False,
                                          "hmirror": False, "vflip": False, "rotation": 0,
                                          "pose_id": self.field_usb.pose_id}
        else:
            return None
        if frame is not None:
            frame["camera_id"] = role
        return frame

    def start(self):
        if self.started:
            return self
        ids = tuple(setting(self.config, "CAMERA_IDS", (2,)))
        if ((not ids and self.field_usb is None) or len(set(ids)) != len(ids) or
                any(type(i) is not int or i not in (0, 1, 2) for i in ids)):
            raise ValueError("CAMERA_IDS must contain distinct CSI IDs")
        quarantine = tuple(setting(self.config, "CAMERA_QUARANTINE", ()))
        if any(i in quarantine for i in ids):
            raise ValueError("Quarantined camera requested; use explicit diagnostic configuration")
        priority = tuple(setting(self.config, "CAMERA_PRIORITY", (2, 1, 0)))
        if len(priority) != 3 or set(priority) != {0, 1, 2}:
            raise ValueError("CAMERA_PRIORITY must contain each CSI ID once")
        initialization=tuple(setting(self.config,'CAMERA_INIT_ORDER',priority))
        if len(initialization)!=3 or set(initialization)!={0,1,2}:
            raise ValueError('CAMERA_INIT_ORDER must contain each CSI ID once')
        ids = tuple(i for i in initialization if i in ids)
        if setting(self.config, "ROTATION", 0) != 0:
            raise ValueError("rotation requires an explicit verified image transform")
        for key, default in (("FIRST_FRAME_TIMEOUT_MS", 2000), ("SNAPSHOT_TIMEOUT_MS", 100)):
            timeout = setting(self.config, key, default)
            if type(timeout) is not int or not 1 <= timeout <= 2000:
                raise ValueError(key + " must be an integer in 1..2000 milliseconds")
        if ids and self.sensor_factory is None:
            from media.sensor import Sensor
            self.sensor_factory = Sensor
        if self.media is None:
            from media.media import MediaManager
            self.media = MediaManager
        if setting(self.config, "PREVIEW", False) and self.display is None:
            from media.display import Display
            self.display = Display
        try:
            if self.field_usb is not None:
                self.field_usb.prepare()
            for camera_id in ids:
                sensor = self.sensor_factory(id=camera_id,
                    width=setting(self.config, "SENSOR_WIDTH", 1920),
                    height=setting(self.config, "SENSOR_HEIGHT", 1080),
                    fps=setting(self.config, "SENSOR_FPS", 30))
                # Register before reset so a reset failure still releases this sensor.
                self.sensors[camera_id] = sensor
                sensor.reset()
                sensor.set_framesize(width=setting(self.config, "WIDTH", 640),
                    height=setting(self.config, "HEIGHT", 480), crop=setting(self.config, "CROP", False))
                sensor.set_pixformat(self.sensor_factory.RGB565)
                if self._topface_channel(camera_id):
                    sensor.set_framesize(width=640,height=360,crop=False,chn=2)
                    sensor.set_pixformat(self.sensor_factory.RGBP888,chn=2)
                sensor.set_hmirror(setting(self.config, "HMIRROR", False))
                sensor.set_vflip(setting(self.config, "VFLIP", False))
            if setting(self.config, "PREVIEW", False):
                self.display_started = True
                self.display.init(self.display.VIRT, width=setting(self.config, "WIDTH", 640),
                                  height=setting(self.config, "HEIGHT", 480), to_ide=True)
            self.media_started = True
            self.media.init()
            # The cached multi-sensor example starts the shared capture once.
            if ids:
                self.sensors[ids[0]].run()
            if self.field_usb is not None:
                self.field_usb.start()
            self.started = True
            return self
        except Exception:
            self.close()
            raise

    def get_frame(self, camera_id, mode=None):
        if not self.started:
            return None
        if camera_id == "UVC" and self.field_usb is not None:
            image = self.field_usb.snapshot()
            if image is None:
                return None
            self.frame_id += 1
            return {"image":image,"camera_id":camera_id,"frame_id":self.frame_id,
                    "timestamp_ms":self.clock_ms(),"pose_id":self.field_usb.pose_id,"is_simulated":False}
        if camera_id == "ARM":
            return self._arm_frame()
        if camera_id not in (0, 1, 2):
            return None
        if camera_id not in self.sensors:
            ids = tuple(self.sensors)
            mode_sources = setting(self.config, "MODE_CAMERA", {}).values()
            if setting(self.config, "DESKTOP_SINGLE_CAMERA", False) and len(ids) == 1 and camera_id in mode_sources:
                camera_id = ids[0]
            else:
                return None
        timeout_key = "SNAPSHOT_TIMEOUT_MS" if camera_id in self.successful_cameras else "FIRST_FRAME_TIMEOUT_MS"
        timeout_default = 100 if camera_id in self.successful_cameras else 2000
        # Give sensor startup a bounded first-frame window; never enable driver reboot.
        kwargs={'timeout':setting(self.config,timeout_key,timeout_default),'auto_reboot':False}
        if mode == "TOP" and self._topface_channel(camera_id):
            kwargs["chn"] = 2
        image = self.sensors[camera_id].snapshot(**kwargs)
        if image is None:
            return None
        width, height = image.width(), image.height()
        if (width, height) != (setting(self.config, "WIDTH", 640), setting(self.config, "HEIGHT", 480)):
            raise RuntimeError("actual frame dimensions differ from configured image profile")
        self.successful_cameras.add(camera_id)
        self.frame_id += 1
        profile = {"width": width, "height": height, "crop": setting(self.config, "CROP", False),
                   "hmirror": setting(self.config, "HMIRROR", False), "vflip": setting(self.config, "VFLIP", False),
                   "rotation": 0, "pose_id": setting(self.config, "POSE_ID")}
        return {"image": image, "camera_id": camera_id, "frame_id": self.frame_id,
                "timestamp_ms": self.clock_ms(), "width": width, "height": height,
                "image_profile": profile, "is_simulated": False}

    def _arm_frame(self):
        """Resolve the configured arm-camera device; CSI id or UVC name."""
        device = setting(self.config, "CAMERA_ARM_DEVICE")
        if device is None:
            raise ValueError("camera_arm.device is UNKNOWN: ARM camera role is unmapped")
        if type(device) is int and device in self.sensors:
            image = self.sensors[device].snapshot(
                timeout=setting(self.config, "SNAPSHOT_TIMEOUT_MS", 100), auto_reboot=False)
            if image is None:
                return None
            self.successful_cameras.add(device)
            self.frame_id += 1
            return {"image": image, "camera_id": "ARM", "frame_id": self.frame_id,
                    "timestamp_ms": self.clock_ms(), "width": image.width(),
                    "height": image.height(), "is_simulated": False}
        if self.field_usb is not None and getattr(self.field_usb, "device", None) == device:
            image = self.field_usb.snapshot()
            if image is None:
                return None
            self.frame_id += 1
            return {"image": image, "camera_id": "ARM", "frame_id": self.frame_id,
                    "timestamp_ms": self.clock_ms(), "pose_id": self.field_usb.pose_id,
                    "is_simulated": False}
        raise ValueError("ARM camera device %r has no capture path" % (device,))

    def show_frame(self, frame):
        """Optional raw preview; do not rewrite frame identity or image geometry."""
        if setting(self.config, "PREVIEW", False) and self.display_started and frame and frame.get("image") is not None:
            self.display.show_image(frame["image"])

    def close(self):
        self.close_errors = []
        if self.field_usb is not None:
            try:
                self.field_usb.close()
            except Exception as error:
                self.close_errors.append(str(error))
        for sensor in self.sensors.values():
            try:
                sensor.stop()
            except Exception as error:
                self.close_errors.append(str(error))
        self.sensors = {}
        self.successful_cameras = set()
        if self.display_started:
            try:
                self.display.deinit()
            except Exception as error:
                self.close_errors.append(str(error))
        if self.media_started:
            try:
                self.media.deinit()
            except Exception as error:
                self.close_errors.append(str(error))
        self.started = self.display_started = self.media_started = False
