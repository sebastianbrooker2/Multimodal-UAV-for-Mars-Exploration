#!/usr/bin/env python3
"""
Live lidar mapper for the mars_drone.

Subscribes to /mars_drone/lidar via gz topic, accumulates point clouds
as the drone flies, and saves a .ply file you can open in MeshLab/Blender.
Also prints a live point count so you can see it growing.

Usage:
    python3 Tools/simulation/gz/lidar_mapper.py

Output:
    mars_map.ply  — open in MeshLab or Blender after the flight

Requirements:
    pip install numpy
"""
import json
import math
import signal
import struct
import subprocess
import sys
import threading
import time

import numpy as np

TOPIC   = "/mars_drone/lidar"
OUTFILE = "mars_map.ply"

points: list[np.ndarray] = []
_lock  = threading.Lock()
_stop  = threading.Event()


def parse_laserscan(line: str) -> np.ndarray | None:
    """
    gz topic -e outputs gz.msgs.LaserScan as text proto.
    We extract ranges + angles and convert to XYZ.
    This parser handles the text-proto format gz prints.
    """
    try:
        # Pull out the numeric fields we need
        import re

        # Horizontal angle min/increment and ranges
        h_min   = float(re.search(r'angle_min:\s*([\d\.\-e]+)', line).group(1))
        h_step  = float(re.search(r'angle_step:\s*([\d\.\-e]+)', line).group(1))
        v_min   = float(re.search(r'vertical_angle_min:\s*([\d\.\-e]+)', line).group(1))
        v_step  = float(re.search(r'vertical_angle_step:\s*([\d\.\-e]+)', line).group(1))
        h_count = int(re.search(r'count:\s*(\d+)', line).group(1))
        v_count = int(re.search(r'vertical_count:\s*(\d+)', line).group(1))

        ranges_str = re.search(r'ranges:\s*\[([^\]]+)\]', line)
        if not ranges_str:
            return None
        ranges = [float(x) for x in ranges_str.group(1).split(',')]

        if len(ranges) != h_count * v_count:
            return None

        pts = []
        for vi in range(v_count):
            v_angle = v_min + vi * v_step
            for hi in range(h_count):
                r = ranges[vi * h_count + hi]
                if not math.isfinite(r) or r <= 0.1 or r >= 99.9:
                    continue
                h_angle = h_min + hi * h_step
                x = r * math.cos(v_angle) * math.cos(h_angle)
                y = r * math.cos(v_angle) * math.sin(h_angle)
                z = r * math.sin(v_angle)
                pts.append([x, y, z])

        return np.array(pts, dtype=np.float32) if pts else None
    except Exception:
        return None


def listener():
    """Stream gz topic output and parse each scan."""
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", TOPIC],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    buf = ""
    while not _stop.is_set():
        char = proc.stdout.read(1)
        if not char:
            break
        buf += char
        # gz text-proto messages end with a blank line
        if buf.endswith("\n\n"):
            pts = parse_laserscan(buf.replace("\n", " "))
            if pts is not None and len(pts) > 0:
                with _lock:
                    points.append(pts)
            buf = ""
    proc.terminate()


def save_ply(path: str):
    if not points:
        print("No points to save.")
        return
    all_pts = np.concatenate(points, axis=0)
    n = len(all_pts)
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {n}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("end_header\n")
        for p in all_pts:
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")
    print(f"\nSaved {n:,} points → {path}")
    print("Open with: meshlab mars_map.ply")


def main():
    print(f"Listening on {TOPIC} …  Ctrl+C to stop and save map.\n")

    t = threading.Thread(target=listener, daemon=True)
    t.start()

    def shutdown(sig, frame):
        print("\nStopping …")
        _stop.set()

    signal.signal(signal.SIGINT, shutdown)

    last = 0
    while not _stop.is_set():
        with _lock:
            total = sum(len(p) for p in points)
        if total != last:
            scans = len(points)
            print(f"  {scans:4d} scans  |  {total:8,} points", end="\r")
            last = total
        time.sleep(0.5)

    save_ply(OUTFILE)


if __name__ == "__main__":
    # Check numpy
    try:
        import numpy
    except ImportError:
        print("Install numpy first:  pip install numpy")
        sys.exit(1)
    main()
