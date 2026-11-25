"""CanMV configuration for the paired USART3 observation service."""

from . import config as base


VISION_KEYS = (
    "CAMERA_IDS", "CAMERA_PRIORITY", "MODE_CAMERA", "WIDTH", "HEIGHT",
    "CROP", "HMIRROR", "VFLIP", "ROTATION", "POSE_ID", "QR_ROI",
    "COLOR_CONFIG", "RING_CONFIG", "TOP_CONFIG",
)


class BridgeConfig:
    def __init__(self, uart_id, tx_pin, rx_pin, vision_settings=None):
        if any(type(value) is not int or value < 0 for value in (uart_id, tx_pin, rx_pin)):
            raise ValueError("Set UART_ID, TX_PIN and RX_PIN from the K230 carrier schematic")
        if tx_pin == rx_pin:
            raise ValueError("UART TX and RX must use different pins")

        for name in dir(base):
            if name.isupper():
                setattr(self, name, getattr(base, name))
        if vision_settings is not None:
            if not isinstance(vision_settings, dict) or any(key not in VISION_KEYS for key in vision_settings):
                raise ValueError("Invalid F407 camera profile key")
            for key, value in vision_settings.items():
                setattr(self, key, value)
        self.QR_REPEAT_CONFIRMED_OBSERVATION = True
        self.DEFAULT_MODE = "IDLE"
        self.DEFAULT_TARGET_ID = None
        self.DEFAULT_STATION = None
        self.UART_ENABLED = True
        self.UART_VERIFIED = True
        self.UART = dict(base.UART)
        self.UART.update(enabled=True, pins_verified=True, uart_id=uart_id,
                         tx_pin=tx_pin, rx_pin=rx_pin, baudrate=115200)


def main(uart_id, tx_pin, rx_pin, vision_settings=None, localization=None):
    import os
    import sys
    import time

    if sys.implementation.name != "micropython":
        raise SystemExit("Run this entry on K230 CanMV")
    config = BridgeConfig(uart_id, tx_pin, rx_pin, vision_settings)
    from .camera_manager import CameraManager
    from .main import run_loop
    from .uart_adapter import UartAdapter
    from .vision_adapter import VisionAdapter

    from .field_pose import FieldLocalizer

    field_usb = localizer = None
    if localization is not None:
        backend = localization.get("backend", "tag36h11")
        if backend == "keypoints":
            from .field_keypoints import KeypointLocalizer
            from .uvc_field import UvcFieldCamera
            localizer = KeypointLocalizer(localization)
            field_usb = UvcFieldCamera(localization["usb_id"], localizer.pose_id)
        elif backend == "tag36h11":
            localizer = FieldLocalizer(localization)
            if localizer.camera_id not in config.CAMERA_IDS:
                raise ValueError("Field pose camera is absent from CAMERA_IDS")
        else:
            raise ValueError("Unsupported field localization backend")

    # Create the camera and vision objects before opening the serial peripheral.
    camera = CameraManager(config, field_usb=field_usb)
    vision = VisionAdapter(config)
    uart = UartAdapter(config.UART)
    if not uart.enabled:
        reason = uart.reason
        try:
            camera.close()
        finally:
            uart.close()
        raise RuntimeError(reason)
    return run_loop(camera, vision, uart, config, exitpoint=os.exitpoint, sleep_ms=time.sleep_ms,
                    localizer=localizer)
