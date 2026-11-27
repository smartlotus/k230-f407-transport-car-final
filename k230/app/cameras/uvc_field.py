"""USB field-camera lifecycle coordinated by CameraManager."""

class UvcFieldCamera:
    def __init__(self, device, pose_id, hardware_decode=False):
        if not device or not pose_id:
            raise ValueError("Specify the verified UVC identity and calibration pose ID")
        self.device = device
        self.pose_id = pose_id
        self.hardware_decode = hardware_decode
        self.uvc = None
        self.started = False

    def prepare(self):
        from media.uvc import UVC
        found, name = UVC.probe()
        if not found or name != self.device:
            raise ValueError("Expected calibrated field UVC camera")
        ok, mode = UVC.select_video_mode(UVC.video_mode(1280,720,UVC.FOURCC_MJPEG,30))
        if not ok or (mode.width,mode.height,mode.fourcc) != (1280,720,UVC.FOURCC_MJPEG):
            raise ValueError("Field UVC camera mode differs from calibration")
        self.uvc = UVC

    def start(self):
        self.started = True
        if self.uvc.start(cvt=self.hardware_decode) is False:
            raise RuntimeError("USB field camera failed to start")

    def snapshot(self):
        return self.uvc.snapshot(100) if self.started else None

    def close(self):
        if self.started:
            self.started = False
            self.uvc.stop()
