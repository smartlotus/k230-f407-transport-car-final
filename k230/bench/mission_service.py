"""Assemble the competition camera, v2 perception and M-frame LCD."""
import json
import sys


def configuration(defaults=None, generated=None):
    """Use measured device assignments and the shared 640x360 source geometry."""
    if defaults is None:
        from app import config as defaults
    if generated is None:
        from app import config_gen as generated
    cfg = {key: getattr(defaults, key) for key in dir(defaults) if key.isupper()}
    arm = generated.CAMERA_ARM_DEVICE
    qr = generated.CAMERA_QR_DEVICE
    if arm is not None and not (type(arm) is int and 0 <= arm <= 2 or
                                type(arm) is str and arm.strip()):
        raise ValueError("ARM camera must name a CSI device or a UVC device")
    if qr is not None and not (type(qr) is int and 0 <= qr <= 2 or
                               type(qr) is str and qr == arm):
        raise ValueError("QR must share the ARM camera or use a separate CSI device")
    size = (generated.CAMERA_ARM_WIDTH_PX, generated.CAMERA_ARM_HEIGHT_PX)
    if size != (640, 360) or any(cfg.get(k) for k in ("CROP", "HMIRROR", "VFLIP", "ROTATION")):
        raise ValueError("The v2 ARM source requires uncropped, unmirrored 640x360")
    csi = tuple(dict.fromkeys(device for device in (arm, qr) if type(device) is int))
    cfg.update(CONFIG_ID=generated.CONFIG_ID, CAMERA_ARM_DEVICE=arm, CAMERA_QR_DEVICE=qr,
               CAMERA_IDS=csi, WIDTH=size[0], HEIGHT=size[1], DEFAULT_MODE="IDLE",
               MODE_CAMERA={"QR": "QR", "COLOR": "ARM", "RING": "ARM", "TOP": "ARM"},
               QR_REPEAT_CONFIRMED_OBSERVATION=True)
    uart = dict(cfg.get("UART", {}))
    uart.update(uart_id=generated.BOARD_K230_UART_ID, tx_pin=generated.BOARD_K230_TX_PIN,
                rx_pin=generated.BOARD_K230_RX_PIN, baudrate=generated.BOARD_VISION_BAUD)
    configured = (all(type(uart[name]) is int for name in ("uart_id", "tx_pin", "rx_pin")) and
                  uart["tx_pin"] != uart["rx_pin"])
    uart.update(enabled=configured and uart.get("enabled") is True,
                pins_verified=configured and uart.get("pins_verified") is True)
    cfg["UART"] = uart
    return cfg


def _find_model(relative_path):
    import os
    for prefix in ("/sdcard/", ""):
        candidate = prefix + relative_path
        try:
            os.stat(candidate)
        except OSError:
            continue
        return candidate
    return None


def build_vision(cfg, model_root, make_backend=None, emit=None):
    from app.perception.topface import TopFaceBackend
    from app.perception.vision_adapter import VisionAdapter
    backend = None
    emit = emit or (lambda event: print(json.dumps(event)))
    if model_root is None:
        emit({"event": "TOPFACE", "status": "DISABLED", "reason": "MODEL_NOT_FOUND"})
    else:
        try:
            backend = (make_backend or TopFaceBackend)(model_root)
        except (OSError, ImportError, RuntimeError, ValueError) as error:
            emit({"event": "TOPFACE", "status": "DISABLED", "reason": str(error)})
    cfg["TOPFACE_MODEL_ROOT"] = model_root if backend is not None else None
    return VisionAdapter(cfg, topface_backend=backend, wire_pixels=True)


def main():
    if sys.implementation.name != "micropython":
        raise SystemExit("Run this service on CanMV")
    import image
    import os
    import time
    from media.display import Display
    from app.cameras.camera_manager import CameraManager
    from app.cameras.uvc_field import UvcFieldCamera
    from app.display.display_port import MissionLCD
    from app.display.mission_view import MissionView
    from app.link.uart_adapter import UartAdapter
    from app.runtime import run_loop

    os.exitpoint(os.EXITPOINT_ENABLE)
    Display.init(Display.ST7701, width=800, height=480, fps=30, to_ide=False)
    camera = uart = vision = None
    loop_owns_resources = False
    try:
        cfg = configuration()
        arm = cfg["CAMERA_ARM_DEVICE"]
        if arm is None:
            raise ValueError("camera_arm.device is UNKNOWN. Confirm ARM camera assignment.")
        uvc = UvcFieldCamera(arm, cfg.get("POSE_ID") or "mission-arm") if isinstance(arm, str) else None
        topface_path = _find_model("models/topface/topface.kmodel")
        vision = build_vision(cfg, topface_path.rsplit("/", 1)[0] if topface_path else None)
        camera = CameraManager(cfg, field_usb=uvc)
        uart = UartAdapter(cfg)
        camera.start()
        canvas = image.Image(800, 480, image.RGB565)
        lcd = MissionLCD(canvas, Display.show_image)
        lcd.reset()
        view = MissionView(lcd, time.ticks_ms)
        features = None
        model = (_find_model("models/field_heatmap.kmodel") or
                 _find_model("field_heatmap.kmodel"))
        if model is None:
            print('{"event":"FIELD_FEATURES","status":"DISABLED","reason":"field_heatmap.kmodel not found"}')
        else:
            try:
                from app.perception.field_features import FieldFeatures
                features = FieldFeatures(cfg, model_path=model)
            except Exception as error:
                print(json.dumps({"event": "FIELD_FEATURES", "status": "DISABLED", "reason": str(error)}))
        loop_owns_resources = True
        run_loop(camera, vision, uart, cfg, features=features, display=view,
                 exitpoint=os.exitpoint, sleep_ms=time.sleep_ms)
    finally:
        try:
            if not loop_owns_resources:
                try:
                    if vision is not None:
                        vision.close()
                finally:
                    try:
                        if camera is not None:
                            camera.close()
                    finally:
                        if uart is not None:
                            uart.close()
        finally:
            Display.deinit()


if __name__ == "__main__":
    main()
