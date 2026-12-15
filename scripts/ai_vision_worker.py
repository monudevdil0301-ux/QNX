#!/usr/bin/env python3
"""
NeuroSurg-RT Modular AI Perception Worker (Isolated User-Space Process)
- Modular DetectorModel interface with BaselineRGBDetector (heuristic confidence)
- Supports single image files and sequential video-frame directories
- Calibration (pixel -> mm) and temporal centroid tracking
- Never fabricates detections on missing, blank, or corrupt frames
"""

import glob
import json
import math
import os
import sys
import threading
import time
import numpy as np
from PIL import Image, ImageDraw

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEST_DATA_DIR = os.path.join(BASE_DIR, "test_data")
VIDEO_FRAMES_DIR = os.path.join(TEST_DATA_DIR, "video_seq")


def ensure_test_assets():
    os.makedirs(TEST_DATA_DIR, exist_ok=True)
    os.makedirs(VIDEO_FRAMES_DIR, exist_ok=True)

    nominal_path = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
    if not os.path.exists(nominal_path):
        img = Image.new("RGB", (320, 240), (18, 24, 34))
        d = ImageDraw.Draw(img)
        d.ellipse((46, 96, 94, 144), fill=(210, 30, 30))
        d.ellipse((198, 108, 222, 132), fill=(20, 220, 235))
        img.save(nominal_path)

    intrusion_path = os.path.join(TEST_DATA_DIR, "intrusion_artery.png")
    if not os.path.exists(intrusion_path):
        img = Image.new("RGB", (320, 240), (18, 24, 34))
        d = ImageDraw.Draw(img)
        d.ellipse((46, 96, 94, 144), fill=(210, 30, 30))
        d.ellipse((72, 110, 96, 134), fill=(20, 220, 235))
        img.save(intrusion_path)

    corrupt_path = os.path.join(TEST_DATA_DIR, "corrupt_empty.png")
    if not os.path.exists(corrupt_path):
        Image.new("RGB", (320, 240), (0, 0, 0)).save(corrupt_path)

    # Create 4-frame video sequence moving tool toward safe area
    for idx, tx in enumerate([220, 200, 180, 160]):
        fpath = os.path.join(VIDEO_FRAMES_DIR, f"frame_{idx:03d}.png")
        if not os.path.exists(fpath):
            img = Image.new("RGB", (320, 240), (18, 24, 34))
            d = ImageDraw.Draw(img)
            d.ellipse((46, 96, 94, 144), fill=(210, 30, 30))
            d.ellipse((tx - 12, 108, tx + 12, 132), fill=(20, 220, 235))
            img.save(fpath)


class DetectorModel:
    """Modular object-detection model interface."""
    name = "ABSTRACT_DETECTOR"
    is_heuristic = True

    def detect(self, rgb_array):
        raise NotImplementedError


class BaselineRGBDetector(DetectorModel):
    """Baseline deterministic RGB color-threshold segmentation (heuristic confidence)."""
    name = "BASELINE_RGB_SEGMENTATION_V1"
    is_heuristic = True

    def detect(self, rgb_array):
        r, g, b = rgb_array[:, :, 0], rgb_array[:, :, 1], rgb_array[:, :, 2]
        tool_mask = (g > 150) & (b > 150) & (r < 80)
        zone_mask = (r > 150) & (g < 80) & (b < 80)

        tool_count = int(np.sum(tool_mask))
        zone_count = int(np.sum(zone_mask))

        tool_px = None
        zone_px = None
        heuristic_conf = 0.0

        if tool_count >= 20:
            ty, tx = np.where(tool_mask)
            tool_px = (float(np.mean(tx)), float(np.mean(ty)))
            heuristic_conf = min(0.95, 0.55 + (min(tool_count, 600) / 600.0) * 0.40)

        if zone_count >= 20:
            zy, zx = np.where(zone_mask)
            zone_px = (float(np.mean(zx)), float(np.mean(zy)))

        return {
            "tool_px": tool_px,
            "zone_px": zone_px,
            "confidence": round(heuristic_conf, 3),
            "confidence_is_heuristic": self.is_heuristic,
            "model_name": self.name
        }


class WorkspaceTracker:
    """Camera pixel-to-mm calibration and temporal centroid tracking."""
    def __init__(self, mm_per_px=0.5, cx=160.0, cy=120.0):
        self.mm_per_px = mm_per_px
        self.cx = cx
        self.cy = cy
        self.prev_xy = None
        self.track_age = 0

    def px_to_mm(self, px):
        return ((px[0] - self.cx) * self.mm_per_px, (px[1] - self.cy) * self.mm_per_px)

    def update(self, tool_px):
        if tool_px is None:
            self.prev_xy = None
            self.track_age = 0
            return None
        x_mm, y_mm = self.px_to_mm(tool_px)
        if self.prev_xy is not None:
            # Smooth temporal filter
            x_mm = 0.7 * x_mm + 0.3 * self.prev_xy[0]
            y_mm = 0.7 * y_mm + 0.3 * self.prev_xy[1]
        self.prev_xy = (x_mm, y_mm)
        self.track_age += 1
        return (round(x_mm, 2), round(y_mm, 2))


def analyze_image_frame(image_path, detector, tracker, source_label=None):
    ts_ns = time.monotonic_ns()
    if not image_path or not os.path.exists(image_path):
        tracker.update(None)
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "perception_valid": False,
            "status_kind": "MISSING",
            "object_detected": False,
            "confidence": 0.0,
            "confidence_is_heuristic": detector.is_heuristic,
            "model_name": detector.name,
            "x_mm": 0.0, "y_mm": 0.0, "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": "CAMERA_UNAVAILABLE",
            "hazard_event": "No camera or image file available"
        }

    try:
        arr = np.asarray(Image.open(image_path).convert("RGB"), dtype=np.float32)
        if float(np.max(arr)) <= 0.0:
            raise ValueError("Blank/zero-signal frame")
    except Exception as e:
        tracker.update(None)
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "perception_valid": False,
            "status_kind": "CORRUPT",
            "object_detected": False,
            "confidence": 0.0,
            "confidence_is_heuristic": detector.is_heuristic,
            "model_name": detector.name,
            "x_mm": 0.0, "y_mm": 0.0, "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": "CORRUPT_FRAME",
            "hazard_event": f"Frame decode error: {e}"
        }

    det = detector.detect(arr)
    tracked = tracker.update(det["tool_px"])
    if tracked is None:
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "perception_valid": True,
            "status_kind": "VALID",
            "object_detected": False,
            "confidence": 0.0,
            "confidence_is_heuristic": det["confidence_is_heuristic"],
            "model_name": det["model_name"],
            "x_mm": 0.0, "y_mm": 0.0, "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": source_label or f"TEST_IMAGE:{os.path.basename(image_path)}",
            "hazard_event": "No tool object detected in frame"
        }

    dist_mm = 999.0
    intrusion = False
    hazard_msg = "Nominal workspace clearance"
    if det["zone_px"] is not None:
        zx_mm, zy_mm = tracker.px_to_mm(det["zone_px"])
        dist_mm = round(math.hypot(tracked[0] - zx_mm, tracked[1] - zy_mm), 2)
        if dist_mm < 12.0:
            intrusion = True
            hazard_msg = f"Restricted zone intrusion detected at {dist_mm:.1f}mm"

    return {
        "ts_ns": ts_ns,
        "pid": os.getpid(),
        "perception_valid": True,
        "status_kind": "VALID",
        "object_detected": True,
        "confidence": det["confidence"],
        "confidence_is_heuristic": det["confidence_is_heuristic"],
        "model_name": det["model_name"],
        "x_mm": tracked[0],
        "y_mm": tracked[1],
        "z_mm": 120.0,
        "track_age": tracker.track_age,
        "obstacle_distance_mm": dist_mm,
        "restricted_zone_intrusion": intrusion,
        "source_label": source_label or f"TEST_IMAGE:{os.path.basename(image_path)}",
        "hazard_event": hazard_msg
    }


def main():
    ensure_test_assets()
    detector = BaselineRGBDetector()
    tracker = WorkspaceTracker()

    current_mode = "image"
    current_image = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
    video_frames = sorted(glob.glob(os.path.join(VIDEO_FRAMES_DIR, "*.png")))
    video_idx = 0
    running = True

    def stdin_reader():
        nonlocal current_mode, current_image, video_frames, video_idx, running
        for line in sys.stdin:
            cmd = line.strip()
            if cmd == "EXIT":
                running = False
                break
            elif cmd == "CRASH":
                os._exit(139)  # Spontaneous crash simulation for supervision testing
            elif cmd.startswith("FRAME "):
                path = cmd[6:].strip()
                if path == "nominal":
                    current_mode = "image"
                    current_image = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
                elif path == "intrusion":
                    current_mode = "image"
                    current_image = os.path.join(TEST_DATA_DIR, "intrusion_artery.png")
                elif path == "corrupt":
                    current_mode = "image"
                    current_image = os.path.join(TEST_DATA_DIR, "corrupt_empty.png")
                elif path == "missing":
                    current_mode = "image"
                    current_image = os.path.join(TEST_DATA_DIR, "nonexistent_camera.png")
                elif path == "video":
                    current_mode = "video"
                    video_frames = sorted(glob.glob(os.path.join(VIDEO_FRAMES_DIR, "*.png")))
                    video_idx = 0
                else:
                    current_mode = "image"
                    current_image = path

    if len(sys.argv) > 1 and sys.argv[1] == "--oneshot":
        target = sys.argv[2] if len(sys.argv) > 2 else current_image
        print(json.dumps(analyze_image_frame(target, detector, tracker)), flush=True)
        return

    t = threading.Thread(target=stdin_reader, daemon=True)
    t.start()

    while running:
        if current_mode == "video" and video_frames:
            fpath = video_frames[video_idx % len(video_frames)]
            video_idx += 1
            res = analyze_image_frame(fpath, detector, tracker, source_label=f"VIDEO_FRAME:{os.path.basename(fpath)}")
        else:
            res = analyze_image_frame(current_image, detector, tracker)
        print(json.dumps(res), flush=True)
        time.sleep(0.1)


if __name__ == "__main__":
    main()
