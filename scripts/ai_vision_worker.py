#!/usr/bin/env python3
"""
NeuroSurg-RT Modular AI Vision Worker (Isolated User-Space Process)
Performs real image-based object & restricted-zone detection using Pillow + NumPy.
Never fabricates detections when camera input is missing or corrupt.
Communicates timestamped JSON perception events over stdout to the C Sentinel.
"""

import json
import math
import os
import sys
import time
import threading
import numpy as np
from PIL import Image, ImageDraw

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEST_DATA_DIR = os.path.join(BASE_DIR, "test_data")

# Workspace restricted zone & calibration (320x240 image -> mm cavity)
MM_PER_PIXEL = 0.5  # 160mm x 120mm field of view


def ensure_test_images():
    """Create explicitly labelled synthetic test images if not present."""
    os.makedirs(TEST_DATA_DIR, exist_ok=True)

    nominal_path = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
    if not os.path.exists(nominal_path):
        img = Image.new("RGB", (320, 240), (18, 24, 34))
        d = ImageDraw.Draw(img)
        # Restricted red zone (simulated vascular structure) at (70, 120)
        d.ellipse((46, 96, 94, 144), fill=(210, 30, 30))
        # Tool marker (cyan) safely away at (210, 120) -> ~70mm separation
        d.ellipse((198, 108, 222, 132), fill=(20, 220, 235))
        img.save(nominal_path)

    intrusion_path = os.path.join(TEST_DATA_DIR, "intrusion_artery.png")
    if not os.path.exists(intrusion_path):
        img = Image.new("RGB", (320, 240), (18, 24, 34))
        d = ImageDraw.Draw(img)
        # Restricted red zone at (70, 120)
        d.ellipse((46, 96, 94, 144), fill=(210, 30, 30))
        # Tool marker overlapping/intruding at (84, 122) -> ~7.1mm separation
        d.ellipse((72, 110, 96, 134), fill=(20, 220, 235))
        img.save(intrusion_path)

    corrupt_path = os.path.join(TEST_DATA_DIR, "corrupt_empty.png")
    if not os.path.exists(corrupt_path):
        img = Image.new("RGB", (320, 240), (0, 0, 0))
        img.save(corrupt_path)


def analyze_image_frame(image_path, source_label=None):
    """
    Run deterministic pixel-level RGB segmentation on an actual image file.
    Detects:
      - Tool marker: high green+blue, low red (cyan)
      - Restricted zone: high red, low green+blue (red)
    Returns structured perception dictionary without fabricating detections.
    """
    ts_ns = time.monotonic_ns()
    if not image_path or not os.path.exists(image_path):
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "object_detected": False,
            "confidence": 0.0,
            "x_mm": 0.0,
            "y_mm": 0.0,
            "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": "CAMERA_UNAVAILABLE",
            "hazard_event": "No camera or image file available"
        }

    try:
        img = Image.open(image_path).convert("RGB")
        arr = np.asarray(img, dtype=np.float32)
    except Exception as e:
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "object_detected": False,
            "confidence": 0.0,
            "x_mm": 0.0,
            "y_mm": 0.0,
            "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": "CORRUPT_FRAME",
            "hazard_event": f"Frame decode error: {e}"
        }

    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]

    # Segment cyan tool marker
    tool_mask = (g > 150) & (b > 150) & (r < 80)
    tool_count = int(np.sum(tool_mask))

    # Segment red restricted zone
    zone_mask = (r > 150) & (g < 80) & (b < 80)
    zone_count = int(np.sum(zone_mask))

    if tool_count < 20:
        return {
            "ts_ns": ts_ns,
            "pid": os.getpid(),
            "object_detected": False,
            "confidence": 0.0,
            "x_mm": 0.0,
            "y_mm": 0.0,
            "z_mm": 120.0,
            "obstacle_distance_mm": 999.0,
            "restricted_zone_intrusion": False,
            "source_label": source_label or f"TEST_IMAGE:{os.path.basename(image_path)}",
            "hazard_event": "No tool object detected in frame"
        }

    ty, tx = np.where(tool_mask)
    tool_cx, tool_cy = float(np.mean(tx)), float(np.mean(ty))

    # Convert image pixels (center = 160,120) to workspace mm
    x_mm = (tool_cx - 160.0) * MM_PER_PIXEL
    y_mm = (tool_cy - 120.0) * MM_PER_PIXEL
    z_mm = 120.0

    confidence = min(0.99, 0.65 + (min(tool_count, 600) / 600.0) * 0.34)

    dist_mm = 999.0
    intrusion = False
    hazard_msg = "Nominal workspace clearance"

    if zone_count >= 20:
        zy, zx = np.where(zone_mask)
        zone_cx, zone_cy = float(np.mean(zx)), float(np.mean(zy))
        dist_px = math.hypot(tool_cx - zone_cx, tool_cy - zone_cy)
        dist_mm = round(dist_px * MM_PER_PIXEL, 2)
        if dist_mm < 12.0:
            intrusion = True
            hazard_msg = f"Restricted zone intrusion detected at {dist_mm:.1f}mm"

    return {
        "ts_ns": ts_ns,
        "pid": os.getpid(),
        "object_detected": True,
        "confidence": round(confidence, 3),
        "x_mm": round(x_mm, 2),
        "y_mm": round(y_mm, 2),
        "z_mm": z_mm,
        "obstacle_distance_mm": dist_mm,
        "restricted_zone_intrusion": intrusion,
        "source_label": source_label or f"TEST_IMAGE:{os.path.basename(image_path)}",
        "hazard_event": hazard_msg
    }


def main():
    ensure_test_images()
    current_image = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
    running = True

    def stdin_reader():
        nonlocal current_image, running
        for line in sys.stdin:
            cmd = line.strip()
            if cmd == "EXIT":
                running = False
                break
            elif cmd.startswith("FRAME "):
                path = cmd[6:].strip()
                if path == "nominal":
                    current_image = os.path.join(TEST_DATA_DIR, "nominal_clear.png")
                elif path == "intrusion":
                    current_image = os.path.join(TEST_DATA_DIR, "intrusion_artery.png")
                elif path == "corrupt":
                    current_image = os.path.join(TEST_DATA_DIR, "corrupt_empty.png")
                elif path == "missing":
                    current_image = os.path.join(TEST_DATA_DIR, "nonexistent_camera.png")
                else:
                    current_image = path

    if len(sys.argv) > 1 and sys.argv[1] == "--oneshot":
        target = sys.argv[2] if len(sys.argv) > 2 else current_image
        print(json.dumps(analyze_image_frame(target)), flush=True)
        return

    t = threading.Thread(target=stdin_reader, daemon=True)
    t.start()

    while running:
        result = analyze_image_frame(current_image)
        print(json.dumps(result), flush=True)
        time.sleep(0.1)  # 10 Hz perception rate


if __name__ == "__main__":
    main()
