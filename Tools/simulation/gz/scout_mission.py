#!/usr/bin/env python3
"""
Mars scout-mission demo — runs on the STANDALONE world (no PX4).

Story it tells:
  * The hybrid DRONE is the scout. It explores the terrain with its downward
    lidar — DRIVING between vantage points (cheap) and FLYING UP for wide aerial
    scans (expensive) — to build a height map. The ROVER stays put.
  * From that map the drone PLANS a flat, rover-safe route and hands over the
    waypoints (drawn as spheres + a line in the Gazebo scene).
  * The ROVER then FOLLOWS that route.
  * A solar panel trickle-charges the drone: not enough to sustain flight (net
    drain while flying) but it slowly recharges while driving/idle. The battery
    gauge + driving-vs-flying energy bars make the hybrid's value obvious.

Everything is commanded directly over gz topics, so there is no PX4 / EKF in
the loop — driving and flying both "just work".

Launch order:
    # terminal 1 — the standalone world:
    export GZ_SIM_RESOURCE_PATH=$HOME/PX4-Autopilot/Tools/simulation/gz/models:\
$HOME/.gz/models:$HOME/spaceros_gz_demos/spaceros_gz_demos/models
    gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf

    # terminal 2 — the mission (auto re-execs under system python for gz):
    python3 Tools/simulation/gz/scout_mission.py

Ctrl-C stops everything (zeros wheels + rotors) and saves the map image.
"""

import math
import os
import signal
import sys
import threading
import time

_GZ_SITE = "/usr/lib/python3/dist-packages"
_SYS_PY = "/usr/bin/python3"
if _GZ_SITE not in sys.path:
    sys.path.insert(0, _GZ_SITE)
try:
    import gz.transport13 as gz_transport
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.actuators_pb2 import Actuators
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.laserscan_pb2 import LaserScan
except Exception as e:
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    sys.exit(1)

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors

# ── topics ────────────────────────────────────────────────────────────────────
WORLD        = "mars"
POSE_TOPIC   = "/world/mars/pose/info"
DRONE_LIDAR  = "/mars_drone/lidar"     # the drone's terrain scanner (map source)
DRONE_NAME   = "mars_drone"
ROVER_NAME   = "perseverance_lidar"
DRONE_CMDVEL = "/mars_drone/cmd_vel"
DRONE_MOTORS = "/mars_drone/command/motor_speed"
ROVER_CMDVEL = "/model/perseverance_lidar/cmd_vel"

# ── tuning ────────────────────────────────────────────────────────────────────
WP_RADIUS    = 1.5      # m, "reached" threshold
DRIVE_SPEED  = 0.9      # m/s
TURN_SPEED   = 0.9      # rad/s
HEADING_TOL  = 0.35     # rad, drive forward only when roughly aligned

ROTOR_HOVER  = 752.0    # rad/s (≈ hover, visual)
ROTOR_CLIMB  = 900.0    # rad/s
ROTOR_LAND   = 300.0    # rad/s — blades still visibly spinning as it touches down
# Aerial scan is KINEMATIC (the drone is held at altitude via set_pose while the
# rotors spin for show) so it stays rock-stable for a long, watchable survey.
HOP_UP_S     = 7.0      # rise time
HOP_HOLD_S   = 22.0     # time spent flying the survey loop (the aerial scan)
HOP_DOWN_S   = 10.0     # descend time (slow & gentle so it sets down softly)
SCAN_RISE    = 7.0      # m the drone rises above its liftoff point to scan
FLY_RADIUS   = 4.0      # m radius of the survey loop it flies while scanning
FLY_LOOPS    = 2.0      # how many loops to fly during the scan
FLY_RATE     = 50.0     # Hz set-pose update rate (higher = smoother)

# battery: a constant solar trickle (not enough to sustain flight) minus the
# per-mode consumption. Net result: driving & idling SLOWLY recharge, flying
# drains hard. This is the whole point — fly sparingly, drive to recharge.
SOLAR = 0.55                                       # %/s solar recharge (always on)
COST  = {"DRIVING": 0.40, "FLYING": 0.80, "IDLE": 0.05}  # %/s consumption
#   net driving = +0.15/s (slow charge) · net flying = -0.25/s · net idle = +0.50/s
#   (flying still can't be sustained forever, but ~5x gentler than before)

# mission phasing / exploration
N_ROUTE_WP  = 5        # waypoints in the route handed to the rover
FRAME_HALF  = 20.0     # m — fixed half-width of the (non-zooming) map view
# drone exploration: vantage points (offsets from its start) it drives to; at
# each it flies up for an aerial terrain scan.
EXPLORE_OFFSETS = [(5, 2), (10, -2), (9, 7), (2, 10), (-4, 5)]

# terrain-aware waypoint planning
PLAN_CELL    = 2.0      # m grid cell for flatness scoring
PLAN_MIN_PTS = 5        # min lidar hits in a cell to judge it
PLAN_MIN_RNG = 3.0      # m, nearest a route waypoint may be to the rover
PLAN_MAX_RNG = 24.0     # m, farthest (drone explores a wide area)
WP_MIN_SEP   = 3.5      # m, min spacing between chosen waypoints

# fallback offsets (used only if the map is too sparse to plan from)
WAYPOINT_OFFSETS = [(6, 0), (6, 6), (0, 6), (-5, 4), (0, 0)]

# ── shared state ──────────────────────────────────────────────────────────────
_lock = threading.Lock()
_stop = threading.Event()

_drone_pose = [0.0, -4.0, 3.65, 0.0, 0.0, 0.0, 1.0]   # x y z qx qy qz qw
_rover_pose = [0.7, 0.0, 3.2, 0.0, 0.0, 0.0, 1.0]
_have_drone_start = [False]
_drone_start = [0.0, -4.0]

_map_pts: list[np.ndarray] = []        # world-frame XY of rover lidar hits
_drone_trail: list[tuple] = []
_rover_trail: list[tuple] = []

# mission status (read by the HUD)
_status = {
    "phase": "MAPPING",      # MAPPING / PLANNING / SCOUTING / DONE
    "mode": "IDLE",          # DRIVING / FLYING / IDLE
    "battery": 100.0,
    "e_drive": 0.0,          # % of battery consumed driving
    "e_fly": 0.0,            # % consumed flying
    "e_solar": 0.0,          # % recharged by solar
    "wp_index": 0,
    "wp_total": len(WAYPOINT_OFFSETS),
    "waypoints": [],         # list of (x, y, done)
    "msg": "starting…",
}


# ── math helpers ──────────────────────────────────────────────────────────────
def _yaw(q):
    qx, qy, qz, qw = q
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _qrot_xy(q, pts):
    """Rotate Nx3 by quaternion, return rotated (we only use XY downstream)."""
    qx, qy, qz, qw = q
    R = np.array([
        [1 - 2*(qy*qy + qz*qz),     2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [    2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),     2*(qy*qz - qx*qw)],
        [    2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=np.float32)
    return pts @ R.T


def _angle_wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── gz callbacks ──────────────────────────────────────────────────────────────
def _on_pose(raw, _info):
    msg = Pose_V()
    msg.ParseFromString(raw)
    for p in msg.pose:
        if p.name == DRONE_NAME:
            with _lock:
                _drone_pose[:] = [p.position.x, p.position.y, p.position.z,
                                  p.orientation.x, p.orientation.y,
                                  p.orientation.z, p.orientation.w]
                if not _have_drone_start[0]:
                    _drone_start[:] = [p.position.x, p.position.y]
                    _have_drone_start[0] = True
                _drone_trail.append((p.position.x, p.position.y))
        elif p.name == ROVER_NAME:
            with _lock:
                _rover_pose[:] = [p.position.x, p.position.y, p.position.z,
                                  p.orientation.x, p.orientation.y,
                                  p.orientation.z, p.orientation.w]
                _rover_trail.append((p.position.x, p.position.y))


def _on_lidar(raw, _info):
    msg = LaserScan()
    msg.ParseFromString(raw)
    hc, vc = msg.count, msg.vertical_count
    ranges = list(msg.ranges)
    if hc == 0 or len(ranges) != hc * vc:
        return
    pts = []
    for vi in range(vc):
        va = msg.vertical_angle_min + vi * msg.vertical_angle_step
        cva, sva = math.cos(va), math.sin(va)
        for hi in range(hc):
            r = ranges[vi * hc + hi]
            if not math.isfinite(r) or r < 0.2 or r > 45.0:
                continue
            ha = msg.angle_min + hi * msg.angle_step
            pts.append([r * cva * math.cos(ha), r * cva * math.sin(ha), r * sva])
    if not pts:
        return
    with _lock:
        pose = list(_drone_pose)        # drone-mounted scanner → georef with drone pose
    world = _qrot_xy(pose[3:7], np.array(pts, dtype=np.float32))
    world[:, 0] += pose[0]
    world[:, 1] += pose[1]
    world[:, 2] += pose[2]
    with _lock:
        _map_pts.append(world[:, :3].copy())   # keep XYZ for flatness scoring


# ── publishers ────────────────────────────────────────────────────────────────
class Commander:
    def __init__(self, node):
        self.cmd = node.advertise(DRONE_CMDVEL, Twist)
        self.mot = node.advertise(DRONE_MOTORS, Actuators)
        self.rov = node.advertise(ROVER_CMDVEL, Twist)

    def drive_drone(self, v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(w)
        self.cmd.publish(m)

    def drive_rover(self, v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(w)
        self.rov.publish(m)

    def rotors(self, vel):
        m = Actuators(); m.velocity[:] = [float(vel)] * 4
        self.mot.publish(m)


# ── battery accounting (solar recharge − per-mode consumption) ───────────────
_last = [time.monotonic()]


def _dt():
    now = time.monotonic(); d = now - _last[0]; _last[0] = now
    return min(d, 0.2)                      # clamp so a stall doesn't lurch the battery


def _update_battery(mode, dt):
    net = SOLAR - COST[mode]
    consumed = COST[mode] * dt
    with _lock:
        _status["battery"] = max(0.0, min(100.0, _status["battery"] + net * dt))
        _status["e_solar"] += SOLAR * dt
        if mode == "DRIVING":
            _status["e_drive"] += consumed
        elif mode == "FLYING":
            _status["e_fly"] += consumed
        _status["mode"] = mode


# ── terrain-aware route planning (drone → flat route for the rover) ──────────
def _plan_route(n, ref_xy):
    """From the drone's height map, pick n well-spread points on the FLATTEST
    terrain (low std-dev of lidar Z per grid cell), then order them into a
    nearest-neighbour route starting from ref_xy (the rover)."""
    from collections import defaultdict
    with _lock:
        if not _map_pts:
            return []
        pts = np.concatenate(_map_pts)            # XYZ
    if len(pts) > 8000:                           # downsample for speed
        pts = pts[np.random.choice(len(pts), 8000, replace=False)]

    cell = PLAN_CELL
    buckets = defaultdict(list)
    ix = np.floor(pts[:, 0] / cell).astype(int)
    iy = np.floor(pts[:, 1] / cell).astype(int)
    for i in range(len(pts)):
        buckets[(int(ix[i]), int(iy[i]))].append(pts[i, 2])

    cand = []   # (std_z, wx, wy)
    for (cx, cy), zl in buckets.items():
        if len(zl) < PLAN_MIN_PTS:
            continue
        wx, wy = (cx + 0.5) * cell, (cy + 0.5) * cell
        d = math.hypot(wx - ref_xy[0], wy - ref_xy[1])
        if d < PLAN_MIN_RNG or d > PLAN_MAX_RNG:
            continue
        cand.append((float(np.std(zl)), wx, wy))
    if not cand:
        return []

    cand.sort(key=lambda c: c[0])                 # flattest first
    flat = cand[:max(n * 3, len(cand) // 2)]      # consider the flattest pool

    # farthest-point sampling for good spread, seeded with the flattest cell
    chosen = [(flat[0][1], flat[0][2])]
    while len(chosen) < n and len(flat) > len(chosen):
        best, best_d = None, -1.0
        for _, wx, wy in flat:
            dmin = min(math.hypot(wx - c[0], wy - c[1]) for c in chosen)
            if dmin > best_d:
                best_d, best = dmin, (wx, wy)
        if best is None or best_d < WP_MIN_SEP:
            break
        chosen.append(best)

    # order into a nearest-neighbour route from ref_xy so the rover drives a
    # sensible path rather than criss-crossing
    route, remaining, cur = [], list(chosen), ref_xy
    while remaining:
        nxt = min(remaining, key=lambda p: math.hypot(p[0] - cur[0], p[1] - cur[1]))
        route.append(nxt); remaining.remove(nxt); cur = nxt
    return route


# ── draw markers in the Gazebo 3-D scene (real spawned models) ───────────────
# The /marker service is unreliable in gz-sim Harmonic, so we spawn actual tiny
# sphere models via the world's create/remove services — guaranteed visible.
_spawned: list[str] = []
_SURF_Z = 3.35   # martian surface ≈ 3.3 m; markers sit just above it


def _sphere_sdf(name, radius, rgb):
    r, g, b = rgb
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="l"><visual name="v">'
            f'<geometry><sphere><radius>{radius}</radius></sphere></geometry>'
            f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<emissive>{r} {g} {b} 1</emissive></material>'
            f'</visual></link></model></sdf>')


def _remove_model(node, name):
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.boolean_pb2 import Boolean
    e = Entity(); e.name = name
    try:
        e.type = Entity.MODEL
    except Exception:
        pass
    try:
        node.request(f"/world/{WORLD}/remove", e, Entity, Boolean, 800)
    except Exception:
        pass


def _spawn_sphere(node, name, x, y, z, radius, rgb):
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.boolean_pb2 import Boolean
    _remove_model(node, name)                     # clear stale copy from a prior run
    req = EntityFactory()
    req.sdf = _sphere_sdf(name, radius, rgb)
    req.name = name
    req.allow_renaming = False
    req.pose.position.x = float(x); req.pose.position.y = float(y); req.pose.position.z = float(z)
    req.pose.orientation.w = 1.0
    try:
        node.request(f"/world/{WORLD}/create", req, EntityFactory, Boolean, 2000)
        if name not in _spawned:
            _spawned.append(name)
    except Exception as e:
        print(f"  (spawn {name} failed: {e})")


def _draw_scene_markers(node, waypoints, ref_xy):
    """Bright yellow sphere at each rover-route waypoint, in the 3-D scene."""
    for i, (wx, wy) in enumerate(waypoints):
        _spawn_sphere(node, f"scout_wp_{i}", wx, wy, _SURF_Z + 0.5, 0.55, (1.0, 0.85, 0.15))


def _draw_path_line(node, ref_xy, waypoints):
    """Dotted route line: small cyan spheres along ref → wp1 → wp2 → …"""
    pts = [tuple(ref_xy)] + list(waypoints)
    j, step = 0, 1.5
    for a, b in zip(pts[:-1], pts[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(dist / step))
        for k in range(1, n):                      # skip endpoints (waypoints have big spheres)
            t = k / n
            _spawn_sphere(node, f"scout_dot_{j}",
                          a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                          _SURF_Z + 0.25, 0.13, (0.2, 0.8, 1.0))
            j += 1


def _set_marker_done(node, idx):
    """Recolour a reached waypoint green by respawning it."""
    with _lock:
        wp = _status["waypoints"]
        if idx >= len(wp):
            return
        x, y, _ = wp[idx]
    _spawn_sphere(node, f"scout_wp_{idx}", x, y, _SURF_Z + 0.5, 0.55, (0.3, 1.0, 0.4))


def _clear_scene_markers(node):
    for name in list(_spawned):
        _remove_model(node, name)
    _spawned.clear()


# ── navigation + flight helpers ──────────────────────────────────────────────
def _drone_xy_yaw():
    with _lock:
        return _drone_pose[0], _drone_pose[1], _yaw(_drone_pose[3:7])


def _rover_xy_yaw():
    with _lock:
        return _rover_pose[0], _rover_pose[1], _yaw(_rover_pose[3:7])


def _drive_to(target, get_pose, publish, batt_mode):
    """Drive a vehicle to target (tx,ty). batt_mode = the DRONE's battery mode
    during this action (DRIVING while the drone moves, IDLE while it waits)."""
    tx, ty = target
    while not _stop.is_set():
        x, y, yaw = get_pose()
        if math.hypot(tx - x, ty - y) < WP_RADIUS:
            publish(0.0, 0.0)
            return True
        err = _angle_wrap(math.atan2(ty - y, tx - x) - yaw)
        if abs(err) > HEADING_TOL:
            publish(0.0, math.copysign(TURN_SPEED, err))
        else:
            publish(DRIVE_SPEED, max(-TURN_SPEED, min(TURN_SPEED, 1.5 * err)))
        _update_battery(batt_mode, _dt())
        if _status["battery"] <= 0:
            publish(0.0, 0.0)
            return False
        time.sleep(0.05)
    return False


def _set_drone_pose(node, x, y, z, yaw):
    """Kinematically place the drone (used to hold a stable scan altitude)."""
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
    p = Pose()
    p.name = DRONE_NAME
    p.position.x = float(x); p.position.y = float(y); p.position.z = float(z)
    p.orientation.z = math.sin(yaw / 2.0); p.orientation.w = math.cos(yaw / 2.0)
    try:
        node.request("/world/mars/set_pose", p, Pose, Boolean, 500)
    except Exception:
        pass


def _flight_scan(cmd, node):
    """Kinematic aerial scan: rise, fly a smooth survey loop, descend. The drone
    is animated via set_pose at a high rate with the rotors held at steady hover
    thrust (≈ balanced, so physics barely fights the teleport → fluid motion).
    Orientation is kept level/fixed throughout so it never snaps."""
    x0, y0, yaw = _drone_xy_yaw()
    with _lock:
        z0 = _drone_pose[2]
    top = z0 + SCAN_RISE
    tick = 1.0 / FLY_RATE
    # circle centre offset so the loop *starts* exactly where the drone is
    cx, cy = x0 - FLY_RADIUS, y0

    cmd.rotors(ROTOR_HOVER)        # steady spin for the whole flight

    def step_to(x, y, z):
        _set_drone_pose(node, x, y, z, yaw)
        cmd.rotors(ROTOR_HOVER)
        _update_battery("FLYING", _dt())
        time.sleep(tick)

    # rise straight up
    t0 = time.monotonic()
    while not _stop.is_set():
        frac = (time.monotonic() - t0) / HOP_UP_S
        if frac >= 1.0:
            break
        step_to(x0, y0, z0 + (top - z0) * frac)
        if _status["battery"] <= 0:
            return

    # fly the survey loop (smooth circle around the vantage point)
    t0 = time.monotonic()
    while not _stop.is_set():
        frac = (time.monotonic() - t0) / HOP_HOLD_S
        if frac >= 1.0:
            break
        ang = 2.0 * math.pi * FLY_LOOPS * frac
        step_to(cx + FLY_RADIUS * math.cos(ang), cy + FLY_RADIUS * math.sin(ang), top)
        if _status["battery"] <= 0:
            return

    # descend straight down, easing the rotors toward landing speed
    t0 = time.monotonic()
    while not _stop.is_set():
        frac = (time.monotonic() - t0) / HOP_DOWN_S
        if frac >= 1.0:
            break
        _set_drone_pose(node, x0, y0, top + (z0 - top) * frac, yaw)
        cmd.rotors(ROTOR_HOVER + (ROTOR_LAND - ROTOR_HOVER) * frac)
        _update_battery("FLYING", _dt())
        time.sleep(tick)
        if _status["battery"] <= 0:
            return

    # SETTLE: hold the level ground pose while rotors ease to a stop. Repeatedly
    # teleporting to the *same* level pose bleeds off the residual velocity that
    # set_pose leaves behind, so it doesn't bounce or tip onto its back.
    t0 = time.monotonic()
    while not _stop.is_set() and (time.monotonic() - t0) < 1.5:
        f = (time.monotonic() - t0) / 1.5
        _set_drone_pose(node, x0, y0, z0, yaw)
        cmd.rotors(ROTOR_LAND * (1.0 - f))
        _update_battery("IDLE", _dt())
        time.sleep(tick)
    cmd.rotors(0.0)
    _set_drone_pose(node, x0, y0, z0, yaw)


# ── the scout mission state machine ──────────────────────────────────────────
def _mission(cmd: Commander, node):
    # Wait until we have the drone's real start pose.
    while not _stop.is_set():
        with _lock:
            ready = _have_drone_start[0]
            sx, sy = _drone_start
        if ready:
            break
        time.sleep(0.1)
    _last[0] = time.monotonic()

    # ── PHASE 1: EXPLORING — drone drives to vantage points & flies up to scan;
    #            the rover stays put. ─────────────────────────────────────────
    with _lock:
        _status["phase"] = "EXPLORING"
    cmd.drive_rover(0.0, 0.0)
    vantages = [(sx + dx, sy + dy) for dx, dy in EXPLORE_OFFSETS]
    for i, vp in enumerate(vantages):
        if _stop.is_set():
            break
        with _lock:
            _status["msg"] = f"driving to vantage {i + 1}/{len(vantages)} (saving power)"
        _drive_to(vp, _drone_xy_yaw, cmd.drive_drone, "DRIVING")
        if _stop.is_set() or _status["battery"] <= 0:
            break
        with _lock:
            _status["msg"] = f"aerial terrain scan {i + 1} (burning power)"
        cmd.drive_drone(0.0, 0.0)
        _flight_scan(cmd, node)
        if _status["battery"] <= 0:
            break

    # ── PHASE 2: PLANNING — pick a flat route for the rover from its position. ─
    with _lock:
        _status["phase"] = "PLANNING"; _status["mode"] = "IDLE"
        _status["msg"] = "planning a flat route for the rover…"
    cmd.drive_drone(0.0, 0.0)
    rx, ry, _ = _rover_xy_yaw()
    route = _plan_route(N_ROUTE_WP, (rx, ry))
    if len(route) < N_ROUTE_WP:
        # map too sparse — fall back to fixed offsets from the rover
        for dx, dy in WAYPOINT_OFFSETS:
            if len(route) >= N_ROUTE_WP:
                break
            route.append((rx + dx, ry + dy))
    with _lock:
        _status["waypoints"] = [(x, y, False) for x, y in route]
        _status["wp_total"] = len(route)
    _draw_scene_markers(node, route, (rx, ry))
    _draw_path_line(node, (rx, ry), route)
    time.sleep(1.5)   # show the planned route before the rover sets off

    # ── PHASE 3: GUIDING — rover follows the route; drone idles (recharging). ─
    with _lock:
        _status["phase"] = "GUIDING"
    for idx, wp in enumerate(route):
        if _stop.is_set() or _status["battery"] <= 0:
            break
        with _lock:
            _status["wp_index"] = idx
            _status["msg"] = f"rover driving to waypoint {idx + 1}/{len(route)}"
        cmd.drive_drone(0.0, 0.0)
        # drone is idle (recharging) while it watches the rover drive
        _drive_to(wp, _rover_xy_yaw, cmd.drive_rover, "IDLE")
        with _lock:
            w = _status["waypoints"]
            if idx < len(w):
                w[idx] = (w[idx][0], w[idx][1], True)
        _set_marker_done(node, idx)

    cmd.drive_drone(0.0, 0.0); cmd.drive_rover(0.0, 0.0); cmd.rotors(0.0)
    with _lock:
        _status["phase"] = "DONE"
        _status["mode"] = "IDLE"
        _status["msg"] = ("mission complete — rover reached the goal"
                          if _status["battery"] > 0 else "battery depleted")


# ── HUD ───────────────────────────────────────────────────────────────────────
def _run_hud():
    plt.ion()
    fig = plt.figure(figsize=(13, 8))
    fig.patch.set_facecolor("#140800")
    gs = fig.add_gridspec(1, 2, width_ratios=[3, 1])
    ax = fig.add_subplot(gs[0]); axb = fig.add_subplot(gs[1])

    for a in (ax, axb):
        a.set_facecolor("#140800")
        for sp in a.spines.values():
            sp.set_edgecolor("#443322")
        a.tick_params(colors="#cc8844")
    ax.set_title("Mars Scout Mission — drone maps terrain, plots a rover route",
                 color="#ffcc88", fontsize=13)
    ax.set_xlabel("X (m)", color="#cc8844"); ax.set_ylabel("Y (m)", color="#cc8844")
    ax.set_aspect("equal")

    mp = ax.scatter([], [], s=1.0, c="#aa6633", alpha=0.5, linewidths=0)
    rover_dot, = ax.plot([], [], "o", color="#ff5533", ms=11, label="Rover", zorder=6)
    rover_ln,  = ax.plot([], [], "-", color="#ff5533", lw=1, alpha=0.45)
    drone_dot, = ax.plot([], [], "^", color="#33e0ff", ms=12, label="Drone (scout)", zorder=7)
    drone_ln,  = ax.plot([], [], "-", color="#33e0ff", lw=1, alpha=0.5)
    wp_pending = ax.scatter([], [], s=120, facecolors="none", edgecolors="#ffdd55",
                            marker="*", linewidths=1.3, zorder=5, label="Rover route")
    wp_done    = ax.scatter([], [], s=120, c="#66ff88", marker="*", zorder=5)
    ax.legend(facecolor="#281408", edgecolor="#443322", labelcolor="#ffcc88", loc="upper right")

    axb.set_xlim(0, 1); axb.set_ylim(0, 1); axb.axis("off")

    frame_set = [False]

    while not _stop.is_set():
        with _lock:
            pts = np.concatenate(_map_pts) if _map_pts else np.empty((0, 3))
            dx, dy = _drone_pose[0], _drone_pose[1]
            rx, ry = _rover_pose[0], _rover_pose[1]
            dtrail = list(_drone_trail[-400:])
            rtrail = list(_rover_trail[-400:])
            wps = list(_status["waypoints"])
            st = dict(_status)
            sx, sy = _drone_start
            have_start = _have_drone_start[0]

        if len(pts):
            mp.set_offsets(pts[:, :2])
        rover_dot.set_data([rx], [ry]); drone_dot.set_data([dx], [dy])
        if dtrail:
            tr = np.array(dtrail); drone_ln.set_data(tr[:, 0], tr[:, 1])
        if rtrail:
            rr = np.array(rtrail); rover_ln.set_data(rr[:, 0], rr[:, 1])

        pend = [(x, y) for x, y, d in wps if not d]
        done = [(x, y) for x, y, d in wps if d]
        wp_pending.set_offsets(pend if pend else np.empty((0, 2)))
        wp_done.set_offsets(done if done else np.empty((0, 2)))

        # fixed (non-zooming) frame, centred on the drone's start once known
        if not frame_set[0] and have_start:
            ax.set_xlim(sx - FRAME_HALF, sx + FRAME_HALF)
            ax.set_ylim(sy - FRAME_HALF, sy + FRAME_HALF)
            frame_set[0] = True

        # ── right panel: battery + energy comparison + mode ──
        axb.clear(); axb.set_xlim(0, 1); axb.set_ylim(0, 1); axb.axis("off")
        bat = st["battery"]
        bcol = "#66ff88" if bat > 50 else ("#ffcc44" if bat > 20 else "#ff4444")
        axb.add_patch(plt.Rectangle((0.15, 0.45), 0.30, 0.50, fill=False, edgecolor="#ffcc88", lw=1.5))
        axb.add_patch(plt.Rectangle((0.15, 0.45), 0.30, 0.50 * bat / 100.0, color=bcol))
        axb.text(0.30, 0.97, f"BATTERY {bat:0.0f}%", color="#ffcc88", ha="center", fontsize=11)

        phase_col = {"EXPLORING": "#ffaa44", "PLANNING": "#ffdd55",
                     "GUIDING": "#66ff88", "DONE": "#999999"}.get(st["phase"], "#ffffff")
        axb.text(0.5, 0.44, f"PHASE: {st['phase']}", color=phase_col, ha="center", fontsize=11)

        mode_col = {"DRIVING": "#33e0ff", "FLYING": "#ff7733", "IDLE": "#999999"}[st["mode"]]
        axb.text(0.5, 0.38, st["mode"], color=mode_col, ha="center", fontsize=20, fontweight="bold")
        axb.text(0.5, 0.31, st["msg"], color="#ccaa88", ha="center", fontsize=7)

        # energy consumed driving vs flying, with the solar recharge for context
        tot = max(st["e_drive"], st["e_fly"], 1.0)
        axb.text(0.5, 0.24, "Energy consumed", color="#ffcc88", ha="center", fontsize=9)
        axb.add_patch(plt.Rectangle((0.1, 0.16), 0.8 * st["e_drive"] / tot, 0.045, color="#33e0ff"))
        axb.text(0.1, 0.115, f"drive {st['e_drive']:0.1f}%", color="#33e0ff", fontsize=8)
        axb.add_patch(plt.Rectangle((0.1, 0.07), 0.8 * st["e_fly"] / tot, 0.045, color="#ff7733"))
        axb.text(0.1, 0.025, f"fly {st['e_fly']:0.1f}%", color="#ff7733", fontsize=8)
        axb.text(0.5, -0.04, f"☀ solar recharged {st['e_solar']:0.1f}%",
                 color="#ffe080", ha="center", fontsize=8)

        fig.canvas.draw_idle(); fig.canvas.flush_events()
        time.sleep(0.1)

    try:
        fig.savefig("scout_mission.png", dpi=150, bbox_inches="tight",
                    facecolor=fig.get_facecolor())
        print("Saved → scout_mission.png")
    except Exception:
        pass
    plt.close(fig)


# ── main ──────────────────────────────────────────────────────────────────────
def main():
    node = gz_transport.Node()
    node.subscribe_raw(POSE_TOPIC, _on_pose, Pose_V.DESCRIPTOR.full_name,
                       gz_transport.SubscribeOptions())
    node.subscribe_raw(DRONE_LIDAR, _on_lidar, LaserScan.DESCRIPTOR.full_name,
                       gz_transport.SubscribeOptions())
    cmd = Commander(node)

    print("Scout mission running. Ctrl-C to stop.")
    print("(make sure the standalone world is up: gz sim -r .../mars_freeflight.sdf)")

    def shutdown(sig, frame):
        _stop.set()
    signal.signal(signal.SIGINT, shutdown)

    threading.Thread(target=_mission, args=(cmd, node), daemon=True).start()

    try:
        _run_hud()
    except Exception as e:
        print(f"HUD unavailable ({e}); running headless. Ctrl-C to stop.")
        while not _stop.is_set():
            with _lock:
                st = dict(_status)
            print(f"  {st['mode']:8s} bat={st['battery']:5.1f}%  "
                  f"drive={st['e_drive']:.1f}% fly={st['e_fly']:.1f}%  {st['msg']}", end="\r")
            time.sleep(0.3)

    # stop everything + clear the spawned scene markers
    cmd.drive_drone(0.0, 0.0); cmd.rotors(0.0); cmd.drive_rover(0.0, 0.0)
    _clear_scene_markers(node)
    time.sleep(0.2)
    print("\nStopped.")


if __name__ == "__main__":
    main()
