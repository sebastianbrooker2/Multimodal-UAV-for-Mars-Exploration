#!/usr/bin/env python3
"""
Live 2-D top-down map built from the Perseverance rover's lidar.

Uses the native gz.transport13 + gz.msgs10 Python bindings — no subprocess
text parsing, no format guessing.

Subscribes to:
  /rover/lidar           gz.msgs.LaserScan  — 360° mast lidar, 5 Hz
  /world/mars/pose/info  gz.msgs.Pose_V     — all model poses, ~60 Hz

Each scan is geo-referenced with the rover's current pose and the XY
projection is drawn live in a matplotlib window.

Ctrl-C: saves rover_map.ply + rover_map.png and exits.

Usage:
    python3 Tools/simulation/gz/rover_map.py

Requirements:
    pip install numpy matplotlib   (gz transport/msgs installed with Gazebo Harmonic)
"""

import os
import math
import signal
import sys
import threading
import time

# Gazebo Harmonic ships its Python bindings as a CPython 3.10 C-extension in
# the system dist-packages. They will NOT load under conda/venv Pythons (e.g.
# 3.13). If we can't import them here, re-exec under the system interpreter.
_GZ_SITE = "/usr/lib/python3/dist-packages"
_SYS_PY  = "/usr/bin/python3"
if _GZ_SITE not in sys.path:
    sys.path.insert(0, _GZ_SITE)


def _import_gz():
    import gz.transport13 as gz_transport
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.pose_v_pb2 import Pose_V
    return gz_transport, LaserScan, Pose_V


try:
    gz_transport, LaserScan, Pose_V = _import_gz()
except Exception as e:
    # Re-exec under the system Python (once) where the bindings live.
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        print(f"gz bindings unavailable here ({sys.executable}); "
              f"re-running under {_SYS_PY} …")
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    print(f"Expected them at {_GZ_SITE}. Is gz-harmonic installed?")
    sys.exit(1)

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors

# ── config ────────────────────────────────────────────────────────────────────
LIDAR_TOPIC  = "/rover/lidar"
POSE_TOPIC   = "/world/mars/pose/info"
MODEL_NAME   = "perseverance_lidar"
MAP_RADIUS   = 50.0    # metres shown around the rover
CELL_SIZE    = 0.3     # metres per scatter point (used only for display sizing)

# ── shared state ──────────────────────────────────────────────────────────────
_lock        = threading.Lock()
_stop        = threading.Event()

# list of Nx2 float32 arrays, world-frame XY
_world_pts: list[np.ndarray] = []

# latest rover pose: (tx, ty, tz, qx, qy, qz, qw)
_rover_pose = [0.7, 0.0, 3.2,  0.0, 0.0, 0.0, 1.0]

_scan_count = 0
_pose_count = 0


# ── quaternion rotate ─────────────────────────────────────────────────────────
def _qrot(q, pts: np.ndarray) -> np.ndarray:
    """Rotate Nx3 float32 array by quaternion [qx, qy, qz, qw]."""
    qx, qy, qz, qw = q
    R = np.array([
        [1 - 2*(qy*qy + qz*qz),     2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [    2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),     2*(qy*qz - qx*qw)],
        [    2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=np.float32)
    return pts @ R.T


# ── gz callbacks ──────────────────────────────────────────────────────────────
def _on_pose(raw: bytes, _info) -> None:
    global _pose_count
    msg = Pose_V()
    msg.ParseFromString(raw)
    for p in msg.pose:
        if p.name == MODEL_NAME:
            with _lock:
                _rover_pose[0] = p.position.x
                _rover_pose[1] = p.position.y
                _rover_pose[2] = p.position.z
                _rover_pose[3] = p.orientation.x
                _rover_pose[4] = p.orientation.y
                _rover_pose[5] = p.orientation.z
                _rover_pose[6] = p.orientation.w
            _pose_count += 1
            break


def _on_scan(raw: bytes, _info) -> None:
    global _scan_count
    msg = LaserScan()
    msg.ParseFromString(raw)

    h_min  = msg.angle_min
    h_step = msg.angle_step
    v_min  = msg.vertical_angle_min
    v_step = msg.vertical_angle_step
    hc     = msg.count
    vc     = msg.vertical_count
    ranges = list(msg.ranges)

    if len(ranges) != hc * vc or hc == 0:
        return

    pts = []
    for vi in range(vc):
        va = v_min + vi * v_step
        cos_va = math.cos(va)
        sin_va = math.sin(va)
        for hi in range(hc):
            r = ranges[vi * hc + hi]
            if not math.isfinite(r) or r < 0.1 or r > 49.5:
                continue
            ha = h_min + hi * h_step
            x = r * cos_va * math.cos(ha)
            y = r * cos_va * math.sin(ha)
            z = r * sin_va
            pts.append([x, y, z])

    if not pts:
        return

    local = np.array(pts, dtype=np.float32)

    with _lock:
        pose = list(_rover_pose)

    world = _qrot(pose[3:7], local)
    world[:, 0] += pose[0]
    world[:, 1] += pose[1]
    # keep only XY
    xy = world[:, :2].copy()

    with _lock:
        _world_pts.append(xy)
    _scan_count += 1


# ── PLY export ────────────────────────────────────────────────────────────────
def _save_ply(path: str) -> None:
    with _lock:
        if not _world_pts:
            print("No points collected — nothing to save.")
            return
        all_pts = np.concatenate(_world_pts, axis=0)
    n = len(all_pts)
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {n}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n")
        for p in all_pts:
            f.write(f"{p[0]:.4f} {p[1]:.4f} 0.0000\n")
    print(f"Saved {n:,} points → {path}  (open with: meshlab {path})")


# ── live map window ───────────────────────────────────────────────────────────
def _run_map() -> None:
    plt.ion()
    fig, ax = plt.subplots(figsize=(9, 9))
    fig.patch.set_facecolor("#140800")
    ax.set_facecolor("#140800")
    ax.set_title("Rover Lidar Map  (live — Ctrl-C to save & quit)",
                 color="#ffcc88", fontsize=12, pad=10)
    ax.set_xlabel("X  (m)", color="#cc8844")
    ax.set_ylabel("Y  (m)", color="#cc8844")
    ax.tick_params(colors="#cc8844")
    ax.set_aspect("equal")
    for sp in ax.spines.values():
        sp.set_edgecolor("#443322")

    sc = ax.scatter([], [], s=1.5, c=[], cmap="plasma",
                    norm=mcolors.Normalize(0, 1), alpha=0.75, linewidths=0)
    rover_dot, = ax.plot([], [], "o", color="#00ffaa", markersize=9, zorder=5,
                         label="Rover")
    ax.legend(facecolor="#281408", edgecolor="#443322", labelcolor="#ffcc88")
    status = ax.text(0.01, 0.99, "Waiting for data…", transform=ax.transAxes,
                     color="#ffcc88", fontsize=8, va="top",
                     fontfamily="monospace")

    prev_n = 0
    while not _stop.is_set():
        with _lock:
            n_chunks = len(_world_pts)
            pose = list(_rover_pose)

        if n_chunks != prev_n and n_chunks > 0:
            with _lock:
                all_pts = np.concatenate(_world_pts, axis=0)
                chunk_idx = np.concatenate(
                    [np.full(len(_world_pts[i]), i / max(n_chunks - 1, 1),
                             dtype=np.float32)
                     for i in range(n_chunks)]
                )

            sc.set_offsets(all_pts)
            sc.set_array(chunk_idx)

            rx, ry = pose[0], pose[1]
            rover_dot.set_data([rx], [ry])
            ax.set_xlim(rx - MAP_RADIUS, rx + MAP_RADIUS)
            ax.set_ylim(ry - MAP_RADIUS, ry + MAP_RADIUS)

            total_pts = len(all_pts)
            status.set_text(
                f"scans: {_scan_count:4d}  |  pts: {total_pts:7,}"
                f"  |  rover: ({rx:.1f}, {ry:.1f})"
                f"  |  pose msgs: {_pose_count}"
            )
            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            prev_n = n_chunks

        time.sleep(0.15)

    fig.savefig("rover_map.png", dpi=150, bbox_inches="tight",
                facecolor=fig.get_facecolor())
    print("Saved map image → rover_map.png")
    plt.ioff()
    plt.close(fig)


# ── main ──────────────────────────────────────────────────────────────────────
def main() -> None:
    node = gz_transport.Node()

    ok_pose = node.subscribe_raw(
        POSE_TOPIC, _on_pose, Pose_V.DESCRIPTOR.full_name,
        gz_transport.SubscribeOptions()
    )
    ok_scan = node.subscribe_raw(
        LIDAR_TOPIC, _on_scan, LaserScan.DESCRIPTOR.full_name,
        gz_transport.SubscribeOptions()
    )

    if not ok_pose:
        print(f"WARNING: failed to subscribe to {POSE_TOPIC} — points will be in rover-local frame")
    if not ok_scan:
        print(f"ERROR: failed to subscribe to {LIDAR_TOPIC}")
        sys.exit(1)

    print(f"Subscribed  lidar → {LIDAR_TOPIC}")
    print(f"Subscribed  pose  → {POSE_TOPIC}")
    print("Waiting for rover to move…  (is rover_random_walk.py running?)\n")

    def _shutdown(sig, frame):
        print("\nStopping…")
        _stop.set()

    signal.signal(signal.SIGINT, _shutdown)

    try:
        _run_map()
    except Exception as e:
        _stop.set()
        print(f"\nDisplay error ({e}) — running headless.")
        try:
            while not _stop.is_set():
                print(f"  scans: {_scan_count:4d}  pts: {sum(len(p) for p in _world_pts):7,}"
                      f"  pose_msgs: {_pose_count}", end="\r")
                time.sleep(0.5)
        except KeyboardInterrupt:
            _stop.set()

    _save_ply("rover_map.ply")


if __name__ == "__main__":
    main()
