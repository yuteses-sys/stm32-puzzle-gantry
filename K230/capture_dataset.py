"""
Detector-channel preview for collecting puzzle test images on the K230.

This program intentionally contains no A4, ROI, contour, or puzzle algorithm.
The IDE receives the same 640x360 RGB888 channel used by the vision algorithm,
while the physical LCD keeps the normal 800x480 video preview.
"""

import gc
import os
import time

import image
from media.display import Display
from media.media import MediaManager
from media.sensor import CAM_CHN_ID_0, CAM_CHN_ID_1, Sensor


BUILD_NAME = "V4.3"

CAMERA_WIDTH = 1920
CAMERA_HEIGHT = 1080
CAMERA_FPS = 30
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
VIDEO_CHANNEL = CAM_CHN_ID_0
DETECT_WIDTH = 640
DETECT_HEIGHT = 360
DETECT_CHANNEL = CAM_CHN_ID_1
IDE_PREVIEW_INTERVAL_FRAMES = 3

# Set this to False only when a completely clean screenshot is required.
SHOW_VERSION = True

COLOR_TEXT = (255, 80, 255, 80)
GC_INTERVAL_MS = 3000


def ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.monotonic() * 1000)


def ticks_diff(new_value, old_value):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(new_value, old_value)
    return new_value - old_value


class DatasetCaptureApp:
    def __init__(self):
        self.sensor = None
        self.osd = None
        self.display_initialized = False
        self.media_initialized = False

        self.frame_number = 0

    def init_camera(self):
        self.sensor = Sensor(
            width=CAMERA_WIDTH,
            height=CAMERA_HEIGHT,
            fps=CAMERA_FPS,
        )
        self.sensor.reset()
        self.sensor.set_framesize(
            width=DISPLAY_WIDTH,
            height=DISPLAY_HEIGHT,
            chn=VIDEO_CHANNEL,
        )
        self.sensor.set_pixformat(
            Sensor.YUV420SP,
            chn=VIDEO_CHANNEL,
        )

        self.sensor.set_framesize(
            width=DETECT_WIDTH,
            height=DETECT_HEIGHT,
            chn=DETECT_CHANNEL,
        )
        self.sensor.set_pixformat(
            Sensor.RGB888,
            chn=DETECT_CHANNEL,
        )
        bind_info = self.sensor.bind_info(
            x=0,
            y=0,
            chn=VIDEO_CHANNEL,
        )
        Display.bind_layer(
            **bind_info,
            layer=Display.LAYER_VIDEO1
        )
        Display.init(
            Display.ST7701,
            width=DISPLAY_WIDTH,
            height=DISPLAY_HEIGHT,
            osd_num=1,
            to_ide=False,
        )
        self.display_initialized = True

        self.osd = image.Image(
            DISPLAY_WIDTH,
            DISPLAY_HEIGHT,
            image.ARGB8888,
        )
        MediaManager.init()
        self.media_initialized = True
        self.sensor.run()
        time.sleep_ms(500)
        self.draw_overlay()

    def draw_overlay(self):
        self.osd.clear()
        if SHOW_VERSION:
            self.osd.draw_string_advanced(
                8,
                8,
                20,
                "{} DETECTOR CAPTURE".format(BUILD_NAME),
                color=COLOR_TEXT,
            )
        Display.show_image(
            self.osd,
            0,
            0,
            Display.LAYER_OSD3,
        )

    def run(self):
        try:
            self.init_camera()
            print(
                "[READY] {} raw preview, no vision algorithm".format(
                    BUILD_NAME
                )
            )
            print(
                "[CAPTURE] IDE=CH1 640x360 RGB888, LCD=CH0 800x480"
            )
            last_gc_ms = ticks_ms()
            while True:
                os.exitpoint()
                frame = None
                try:
                    if (
                        self.frame_number
                        % IDE_PREVIEW_INTERVAL_FRAMES == 0
                    ):
                        frame = self.sensor.snapshot(
                            chn=DETECT_CHANNEL
                        )
                        frame.compress_for_ide()
                finally:
                    if frame is not None:
                        del frame
                self.frame_number = (
                    self.frame_number + 1
                ) & 0xFFFFFFFF
                now_ms = ticks_ms()
                if ticks_diff(now_ms, last_gc_ms) >= GC_INTERVAL_MS:
                    gc.collect()
                    last_gc_ms = now_ms
                time.sleep_ms(20)
        finally:
            if self.sensor is not None:
                try:
                    self.sensor.stop()
                except Exception:
                    pass
            if self.display_initialized:
                try:
                    Display.deinit()
                except Exception:
                    pass
            if self.media_initialized:
                try:
                    time.sleep_ms(100)
                    MediaManager.deinit()
                except Exception:
                    pass
            print("[INFO] capture resources released")


if __name__ == "__main__":
    DatasetCaptureApp().run()
