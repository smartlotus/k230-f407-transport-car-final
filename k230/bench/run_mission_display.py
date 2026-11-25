"""Standalone ST7701 LCD self-test for CanMV. Uses example data only."""

import sys


def main():
    if sys.implementation.name != "micropython":
        raise SystemExit("Run this display preview on CanMV")
    import image
    import os
    import time
    from media.display import Display
    from media.media import MediaManager
    from app.display.display_port import MissionLCD

    os.exitpoint(os.EXITPOINT_ENABLE)
    Display.init(Display.ST7701, width=800, height=480, fps=30, to_ide=False)
    media_ready = False
    try:
        MediaManager.init()
        media_ready = True
        canvas = image.Image(800, 480, image.RGB565)
        screen = MissionLCD(canvas, Display.show_image)
        screen.reset()
        time.sleep_ms(500)
        screen.show_task("156+123+516+231")
        time.sleep_ms(500)
        screen.show_stats({"picks": 12, "placements": 12})
        while True:
            os.exitpoint()
            time.sleep_ms(100)
    finally:
        try:
            Display.deinit()
        finally:
            if media_ready:
                MediaManager.deinit()


if __name__ == "__main__":
    main()
