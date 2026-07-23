#!/usr/bin/env python3
"""
Rover waypoint patrol with a VISIBLE route, plus the drone circling overhead.

The Perseverance rover drives a hardcoded waypoint route with a live route
display in the Gazebo world: glowing yellow BALLS mark the next two waypoints,
small cyan circles trail between them — and the display always shows only
what lies AHEAD: trail circles vanish as the rover passes them, each ball
vanishes on arrival, and the next leg pops up. (Real spawned models — the
/marker service is unreliable in this Harmonic setup. Marker heights track the
rover's own z, since there is no terrain-height API and the surface
undulates.) At the last waypoint the rover drives the route back in reverse,
forever. Meanwhile the mars_drone starts already hovering (teleported to
altitude) and, per DRONE_MODE, either ORBITS the rover or flies CHASE CAM
behind it — always looking at the rover. No PX4 — ground-truth pose + real
rotor thrust.

CAMERA: don't Follow the rover model itself — its pose has ~180° roll baked
in and gz applies the follow offset in the target's frame, so the camera ends
up under the map. Instead Follow "cam_center": the small glowing dot riding
1 m above the rover (right-click it in the 3-D view or the Entity Tree). It
faces the rover's driving direction and stays upright. (Following the drone
also works.)

    gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf   # terminal 1
    python3 Tools/simulation/gz/rover_waypoints.py             # terminal 2

Controls:  Q quit (lands the drone, stops the rover, removes the route markers)
"""

import json
import math
import os
import select
import signal
import struct
import sys
import termios
import threading
import time
import tty

_GZ_SITE = "/usr/lib/python3/dist-packages"
_SYS_PY = "/usr/bin/python3"
if _GZ_SITE not in sys.path:
    sys.path.insert(0, _GZ_SITE)
try:
    import gz.transport13 as gz_transport
    from gz.msgs10.actuators_pb2 import Actuators
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_factory_pb2 import EntityFactory
except Exception as e:
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    sys.exit(1)

# ── the route (edit me!) ─────────────────────────────────────────────────────
# Constant-length legs, one TURN angle per waypoint. TURNS[i] is the change of
# direction IN DEGREES relative to the previous leg (+ = turn left, − = turn
# right, 0 = straight on). The first leg heads START_HEADING (world frame:
# 0° = +X, 90° = +Y). Tune the angles one by one; coordinates are generated.
LEG_DIST      = 6.0            # m between consecutive waypoints
START_XY      = (0.7, 0.0)     # rover spawn
START_HEADING = 20.0           # degrees, direction of the first leg
TURNS = [0, -60, -45, -55, -70, -50]      # ← tune me, one angle per waypoint


def _build_route():
    route, (x, y) = [], START_XY
    h = math.radians(START_HEADING)
    for t in TURNS:
        h += math.radians(t)
        x += LEG_DIST * math.cos(h)
        y += LEG_DIST * math.sin(h)
        route.append((round(x, 2), round(y, 2)))
    return route


ROUTE = _build_route()

WORLD = "mars"
ROVER = "perseverance_lidar"
DRONE = "mars_drone"
POSE_TOPIC   = f"/world/{WORLD}/pose/info"
ROVER_CMDVEL = f"/model/{ROVER}/cmd_vel"
MOTORS       = f"/{DRONE}/command/motor_speed"
SETPOSE_SVC  = f"/world/{WORLD}/set_pose"

# ── route visuals (spawned models; /marker is unreliable here) ───────────────
# Marker heights come from sampling the martian_surface mesh directly (there
# is no terrain-height service): each marker sits relative to the REAL ground
# at its own (x, y). Falls back to the rover's z if the mesh can't be loaded.
_WP_LIFT  = 1.0          # ball centre above the true ground at the waypoint
_DOT_GEOM = "<sphere><radius>0.09</radius></sphere>"
_DOT_LIFT = _WP_LIFT     # trail circles float level with the ball centres
DOT_STEP  = 1.0          # m between trail circles
WP_AHEAD  = 2            # upcoming waypoint balls shown (trail spans only these)

# terrain mesh + its SDF transform (models/martian_surface/model.sdf)
_TERRAIN_GLB = os.path.expanduser(
    "~/spaceros_gz_demos/spaceros_gz_demos/models/martian_surface/resources/martian_surface.glb")
_TERRAIN_SCALE = 100.0
_TERRAIN_POSE_T = (40.0, 0.0, -25.0)
_TERRAIN_ROLL = 1.57

# ── rover driving (same gains as scout_mission._drive_to) ────────────────────
WP_RADIUS   = 1.5        # m arrival radius
HEADING_TOL = 0.35       # rad: turn in place beyond this
DRIVE_SPEED = 0.9        # m/s
TURN_SPEED  = 0.9        # rad/s

# ── drone behaviour ──────────────────────────────────────────────────────────
DRONE_MODE = "orbit"     # "orbit": circle the rover | "chase": follow behind it
ORBIT_R    = 5.0         # m circle radius around the rover
ORBIT_RATE = 0.25        # rad/s around the circle
ORBIT_ALT  = 8.0         # m above the rover while orbiting
CHASE_BACK = 4.0         # m behind the rover, along its heading
CHASE_ALT  = 5.0         # m above the rover while chasing
FLY_ALT    = ORBIT_ALT if DRONE_MODE == "orbit" else CHASE_ALT
ALT_SLEW   = 2.0         # m/s altitude setpoint slew (gentle climbs/landing)
YAW_LP     = 0.03        # per-tick low-pass on rover heading — keeps the chase
                         # point from whipping when the rover spins in place

# ── airframe / controller constants (identical to swarm_fly.py) ──────────────
MASS    = 5.2
GRAV    = 3.71
KF      = 8.54858e-6
W_MAX   = 1000.0
F_MAX   = KF * W_MAX * W_MAX
HOVER_T = MASS * GRAV
KP_Z, KD_Z     = 11.0, 9.0
KP_ATT, KD_ATT = 26.0, 9.0
KP_YAW         = 3.0
D_MAX          = 4.0
DYAW_MAX       = 2.0
ROLL_SIGN, PITCH_SIGN, YAW_SIGN = +1, -1, -1
KP_POS   = 0.9
MAX_VEL  = 4.0
KV_TILT  = 0.13
MAX_TILT = 0.25
KP_HEAD  = 1.2
MAX_YAWRATE = 1.5
CTRL_HZ  = 100.0


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── ground-truth state (rover + drone) ───────────────────────────────────────
_lock = threading.Lock()
_state = {n: {"x": 0.0, "y": 0.0, "z": 3.5, "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
              "t": 0.0, "have": False} for n in (ROVER, DRONE)}
_route_seen: set = set()   # route_* models actually present in the world


def _on_pose(raw, _info):
    msg = Pose_V(); msg.ParseFromString(raw)
    # sim-time stamp: wall-clock gaps between burst-delivered messages can be
    # ~0 and blow up finite-difference velocities (see swarm_fly.py)
    stamp = msg.header.stamp
    now = stamp.sec + stamp.nsec * 1e-9
    if now <= 0.0:
        now = time.monotonic()
    for p in msg.pose:
        if p.name.startswith("route_"):
            _route_seen.add(p.name)
        if p.name in _state:
            q = p.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with _lock:
                s = _state[p.name]
                s.update(x=p.position.x, y=p.position.y, z=p.position.z,
                         roll=roll, pitch=pitch, yaw=yaw, t=now, have=True)


# ── route visuals: spawned sphere models (pattern from scout_mission.py) ─────
_spawned: list[str] = []


# ── terrain height from the martian_surface mesh ─────────────────────────────
_terrain = None          # set by _load_terrain(); callable (x, y) -> ground z


def _load_terrain():
    """Parse the GLB terrain mesh once and return a height(x, y) sampler
    (inverse-distance-weighted z of nearby vertices, world frame). Validated
    against measured vehicle rest heights to within a few cm."""
    import numpy as np
    with open(_TERRAIN_GLB, "rb") as f:
        data = f.read()
    magic, _ver, length = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF":
        raise ValueError("not a GLB")
    off, js, blob = 12, None, None
    while off < length:
        clen, ctype = struct.unpack_from("<I4s", data, off)
        off += 8
        chunk = data[off:off + clen]
        off += clen
        if ctype == b"JSON":
            js = json.loads(chunk)
        elif ctype == b"BIN\x00":
            blob = chunk

    def accessor(idx):
        acc = js["accessors"][idx]
        bv = js["bufferViews"][acc["bufferView"]]
        n, ncomp = acc["count"], {"VEC3": 3}[acc["type"]]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        return np.frombuffer(blob, "<f4", n * ncomp, start).reshape(n, ncomp)

    def node_matrix(node):
        if "matrix" in node:
            return np.array(node["matrix"], float).reshape(4, 4).T
        m = np.eye(4)
        if "scale" in node:
            m = m @ np.diag(list(node["scale"]) + [1.0])
        if "rotation" in node:
            x, y, z, w = node["rotation"]
            r = np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            m4 = np.eye(4); m4[:3, :3] = r
            m = m4 @ m
        if "translation" in node:
            t = np.eye(4); t[:3, 3] = node["translation"]
            m = t @ m
        return m

    verts, nodes = [], js.get("nodes", [])

    def walk(idx, pm):
        node = nodes[idx]
        m = pm @ node_matrix(node)
        if "mesh" in node:
            for prim in js["meshes"][node["mesh"]]["primitives"]:
                if "POSITION" in prim["attributes"]:
                    v = accessor(prim["attributes"]["POSITION"]).astype(float)
                    v4 = np.hstack([v, np.ones((len(v), 1))])
                    verts.append((m @ v4.T).T[:, :3])
        for c in node.get("children", []):
            walk(c, m)

    scene = js.get("scenes", [{}])[js.get("scene", 0)]
    for root in scene.get("nodes", range(len(nodes))):
        walk(root, np.eye(4))
    v = np.vstack(verts) * _TERRAIN_SCALE
    c, s = math.cos(_TERRAIN_ROLL), math.sin(_TERRAIN_ROLL)
    v = v @ np.array([[1, 0, 0], [0, c, -s], [0, s, c]]).T + np.array(_TERRAIN_POSE_T)

    def height(x, y):
        r = 1.5
        while r < 20.0:
            m = (np.abs(v[:, 0] - x) < r) & (np.abs(v[:, 1] - y) < r)
            if m.sum() >= 3:
                pts = v[m]
                d = np.hypot(pts[:, 0] - x, pts[:, 1] - y) + 1e-6
                w = 1.0 / d**2
                return float((pts[:, 2] * w).sum() / w.sum())
            r *= 2
        return float("nan")

    return height


def _ground_z(x, y, zref):
    """True terrain height at (x, y); falls back to rover-z minus its ~0.2 m
    origin offset when the mesh isn't available."""
    if _terrain is not None:
        z = _terrain(x, y)
        if not math.isnan(z):
            return z
    return zref - 0.2


def _material(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<emissive>{r} {g} {b} 1</emissive></material>')


def _marker_sdf(name, geom, rgb):
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="l"><visual name="v">'
            f'<geometry>{geom}</geometry>{_material(rgb)}'
            f'</visual></link></model></sdf>')


def _wp_sdf(name, rgb):
    """Waypoint beacon: ball on a thin stem planted in the ground."""
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="l">'
            f'<visual name="ball"><geometry><sphere><radius>0.55</radius></sphere>'
            f'</geometry>{_material(rgb)}</visual>'
            f'<visual name="stem"><pose>0 0 -0.55 0 0 0</pose>'
            f'<geometry><cylinder><radius>0.05</radius><length>1.3</length></cylinder>'
            f'</geometry>{_material(rgb)}</visual>'
            f'</link></model></sdf>')




def _remove_model(node, name):
    e = Entity(); e.name = name
    try:
        e.type = Entity.MODEL
    except Exception:
        pass
    try:
        node.request(f"/world/{WORLD}/remove", e, Entity, Boolean, 300)
    except Exception:
        pass
    _route_seen.discard(name)
    if name in _spawned:
        _spawned.remove(name)


def _spawn_model(node, name, x, y, z, sdf):
    req = EntityFactory()
    req.sdf = sdf
    req.name = name
    req.allow_renaming = False
    req.pose.position.x = float(x); req.pose.position.y = float(y); req.pose.position.z = float(z)
    req.pose.orientation.w = 1.0
    try:
        node.request(f"/world/{WORLD}/create", req, EntityFactory, Boolean, 500)
        if name not in _spawned:
            _spawned.append(name)
    except Exception as e:
        print(f"  (spawn {name} failed: {e})")


def _spawn_marker(node, name, x, y, z, geom, rgb):
    _spawn_model(node, name, x, y, z, _marker_sdf(name, geom, rgb))


def _spawn_wp(node, i, zref):
    wx, wy = ROUTE[i]
    _spawn_model(node, f"route_wp_{i}", wx, wy, _ground_z(wx, wy, zref) + _WP_LIFT,
                 _wp_sdf(f"route_wp_{i}", (1.0, 0.85, 0.15)))


def _purge_stale(node):
    """Remove route_* markers left over from a crashed prior run. Only names
    that actually exist (seen on the pose topic) — gz never answers removes of
    non-existent models, so a blind remove burns its whole timeout per call."""
    for name in sorted(_route_seen):
        _remove_model(node, name)


def _clear_route(node):
    for name in list(_spawned):
        _remove_model(node, name)
    _spawned.clear()


# ── upright follow-target riding the rover ───────────────────────────────────
# Following the rover directly aims the camera under the map: its model pose
# has ~180° roll baked in and gz applies the follow offset in the target's
# frame. "cam_center" rides 1 m above the rover's centre, faces its driving
# direction, and stays upright. It has a SMALL VISIBLE dot: the GUI's Follow
# anchors on the target's bounding box, so a visual-less model gives it
# nothing to track (why the earlier invisible version failed). Right-click the
# dot (or cam_center in the Entity Tree) → Follow.
CAM_NAME = "cam_center"
CAM_LIFT = FLY_ALT       # ride at the drone's altitude above the rover
_CAM_SDF = (f'<sdf version="1.9"><model name="{CAM_NAME}"><static>false</static>'
            '<link name="l"><gravity>false</gravity>'
            '<inertial><mass>0.01</mass><inertia>'
            '<ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz>'
            '<iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz>'
            '</inertia></inertial>'
            # fully transparent, but the visual must EXIST: Follow anchors on
            # the target's bounding box (a visual-less model can't be followed)
            '<visual name="v"><transparency>1.0</transparency>'
            '<geometry><sphere><radius>0.10</radius></sphere>'
            '</geometry><material><ambient>0.9 0.9 0.9 1</ambient>'
            '<diffuse>0.9 0.9 0.9 1</diffuse></material></visual>'
            '</link></model></sdf>')


def _cam_center_updater(node, stop):
    """Teleport cam_center onto the rover (upright, yaw-only) at ~20 Hz.
    Own thread: node.request() blocks and must never run in a control loop."""
    while not stop["q"]:
        with _lock:
            st = dict(_state[ROVER])
        if st["have"]:
            p = Pose(); p.name = CAM_NAME
            p.position.x = st["x"]; p.position.y = st["y"]
            p.position.z = st["z"] + CAM_LIFT
            half = st["yaw"] / 2.0
            p.orientation.z = math.sin(half)
            p.orientation.w = math.cos(half)
            try:
                node.request(SETPOSE_SVC, p, Pose, Boolean, 50)
            except Exception:
                pass
        time.sleep(0.05)


# ── rover patrol thread (20 Hz, scout_mission._drive_to pattern) ─────────────
def _rover_patrol(node, pub, stop):
    """Drive the route out-and-back forever, managing the route display:
    only the next WP_AHEAD waypoint balls exist, the trail circles exist only
    between those balls, and trail circles vanish as the rover passes them —
    so the display is always just what lies AHEAD. Marker spawns/removals
    block briefly, but that's fine in THIS thread — the rover coasts on its
    last cmd_vel (never block the drone's control loop)."""
    def drive(v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(w)
        pub.publish(m)

    visible: set = set()
    dot_id = [0]

    def sync_wps(want, zref):
        for i in sorted(visible - want):
            _remove_model(node, f"route_wp_{i}")
            visible.discard(i)
        for i in sorted(want - visible):
            _spawn_wp(node, i, zref)
            visible.add(i)

    def spawn_trail(a, b, zref):
        """Small circles every DOT_STEP m along a→b; returns {name: (x, y)}."""
        dots = {}
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(dist / DOT_STEP))
        for k in range(1, n):                      # endpoints have waypoint balls
            t = k / n
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            name = f"route_dot_{dot_id[0]}"; dot_id[0] += 1
            _spawn_marker(node, name, x, y, _ground_z(x, y, zref) + _DOT_LIFT,
                          _DOT_GEOM, (0.2, 0.8, 1.0))
            dots[name] = (x, y)
        return dots

    order = list(range(len(ROUTE)))
    first_pass = True
    leg_next = {}                                  # trail of the FOLLOWING leg
    while not stop["q"]:
        # after the first pass the route starts where it just ended — skip
        # re-visiting (and re-flashing the ball of) that waypoint
        seq = order if first_pass else order[1:]
        first_pass = False
        for k, i in enumerate(seq):
            if stop["q"]:
                break
            with _lock:
                st = dict(_state[ROVER])
            zref = st["z"]
            tx, ty = ROUTE[i]
            sync_wps(set(seq[k:k + WP_AHEAD]), zref)
            # current-leg trail: inherit the previous "following leg" (it led
            # here), else draw rover → target fresh
            leg_cur = leg_next if leg_next else \
                spawn_trail((st["x"], st["y"]), (tx, ty), zref)
            leg_next = spawn_trail((tx, ty), ROUTE[seq[k + 1]], zref) \
                if k + 1 < len(seq) else {}
            while not stop["q"]:
                with _lock:
                    st = dict(_state[ROVER])
                d_target = math.hypot(tx - st["x"], ty - st["y"])
                if d_target < WP_RADIUS:
                    break
                # trail only AHEAD: drop circles the rover has passed (their
                # distance-to-target exceeds the rover's)
                for name, (dx, dy) in list(leg_cur.items()):
                    if math.hypot(tx - dx, ty - dy) > d_target - 0.3:
                        _remove_model(node, name)
                        del leg_cur[name]
                err = _wrap(math.atan2(ty - st["y"], tx - st["x"]) - st["yaw"])
                if abs(err) > HEADING_TOL:
                    drive(0.0, math.copysign(TURN_SPEED, err))
                else:
                    drive(DRIVE_SPEED, _clamp(1.5 * err, -TURN_SPEED, TURN_SPEED))
                time.sleep(0.05)
            # reached (or quitting): ball + any leftover current-leg circles go
            _remove_model(node, f"route_wp_{i}")
            visible.discard(i)
            for name in list(leg_cur):
                _remove_model(node, name)
        order.reverse()                            # out-and-back patrol
    drive(0.0, 0.0)


# ── drone controller (identical cascade to swarm_fly.DroneCtl) ───────────────
class DroneCtl:
    def __init__(self, node):
        self.pub = node.advertise(MOTORS, Actuators)
        self.vx = self.vy = self.vz = 0.0
        self.rrate = self.prate = self.yrate = 0.0
        self.prev = None
        self.ground_z = 3.61

    def update_rates(self, st):
        if self.prev is None:
            self.prev = dict(st)
            self.ground_z = st["z"]
            return
        if st["t"] == self.prev["t"]:
            return                                  # no new pose sample yet
        ddt = max(1e-3, st["t"] - self.prev["t"])   # floor guards burst delivery
        a = 0.5

        def _v(cur, num):                           # filtered rate, clamped sane
            return _clamp((1 - a) * cur + a * num / ddt, -25.0, 25.0)

        self.vx = _v(self.vx, st["x"] - self.prev["x"])
        self.vy = _v(self.vy, st["y"] - self.prev["y"])
        self.vz = _v(self.vz, st["z"] - self.prev["z"])
        self.rrate = _v(self.rrate, _wrap(st["roll"] - self.prev["roll"]))
        self.prate = _v(self.prate, _wrap(st["pitch"] - self.prev["pitch"]))
        self.yrate = _v(self.yrate, _wrap(st["yaw"] - self.prev["yaw"]))
        self.prev = dict(st)

    def publish_motors(self, f0, f1, f2, f3):
        def w(f):
            return math.sqrt(max(0.0, min(F_MAX, f)) / KF)
        m = Actuators(); m.velocity[:] = [w(f0), w(f1), w(f2), w(f3)]
        self.pub.publish(m)

    def stop(self):
        m = Actuators(); m.velocity[:] = [0.0, 0.0, 0.0, 0.0]
        self.pub.publish(m)

    def control(self, st, sp_x, sp_y, sp_z, sp_yaw):
        yaw = st["yaw"]
        vtx = _clamp(KP_POS * (sp_x - st["x"]), -MAX_VEL, MAX_VEL)
        vty = _clamp(KP_POS * (sp_y - st["y"]), -MAX_VEL, MAX_VEL)
        c, s = math.cos(yaw), math.sin(yaw)
        tv_fwd = vtx * c + vty * s
        tv_strafe = -(-vtx * s + vty * c)
        body_fwd = self.vx * c + self.vy * s
        body_left = -self.vx * s + self.vy * c
        pitch_sp = _clamp(KV_TILT * (tv_fwd - body_fwd), -MAX_TILT, MAX_TILT)
        roll_sp = _clamp(KV_TILT * (tv_strafe + body_left), -MAX_TILT, MAX_TILT)
        yawrate_sp = _clamp(KP_HEAD * _wrap(sp_yaw - yaw), -MAX_YAWRATE, MAX_YAWRATE)

        T = _clamp(HOVER_T + KP_Z * (sp_z - st["z"]) - KD_Z * self.vz, 0.0, 4 * F_MAX)
        base = T / 4.0
        Mp = _clamp(KP_ATT * (pitch_sp - st["pitch"]) - KD_ATT * self.prate, -D_MAX, D_MAX)
        Mr = _clamp(KP_ATT * (roll_sp - st["roll"]) - KD_ATT * self.rrate, -D_MAX, D_MAX)
        My = _clamp(KP_YAW * (yawrate_sp - self.yrate), -DYAW_MAX, DYAW_MAX)
        f0 = base + PITCH_SIGN * Mp + YAW_SIGN * My
        f1 = base - PITCH_SIGN * Mp + YAW_SIGN * My
        f2 = base + ROLL_SIGN * Mr - YAW_SIGN * My
        f3 = base - ROLL_SIGN * Mr - YAW_SIGN * My
        self.publish_motors(f0, f1, f2, f3)


def read_keys():
    keys = []
    while select.select([sys.stdin], [], [], 0)[0]:
        c = sys.stdin.read(1)
        if c != "\x1b":
            keys.append(c.lower())
    return keys


def main():
    node = gz_transport.Node()
    node.subscribe_raw(POSE_TOPIC, _on_pose, Pose_V.DESCRIPTOR.full_name,
                       gz_transport.SubscribeOptions())
    rover_pub = node.advertise(ROVER_CMDVEL, Twist)
    ctl = DroneCtl(node)

    interactive = sys.stdin.isatty()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd) if interactive else None
    stop = {"q": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(q=True))
    test_sec = float(os.environ.get("TEST_SEC", "0")) if not interactive else 0.0
    t_start = time.monotonic()

    print(__doc__)
    print("Route (from TURNS):", "  ".join(f"{i}:({x:+.1f},{y:+.1f})"
                                           for i, (x, y) in enumerate(ROUTE)))
    global _terrain
    try:
        _terrain = _load_terrain()
        print("Terrain mesh loaded — markers use true ground heights.")
    except Exception as e:
        print(f"(terrain mesh unavailable, using rover height as reference: {e})")
    print("Waiting for rover + drone poses…")
    while not stop["q"]:
        with _lock:
            if all(_state[n]["have"] for n in (ROVER, DRONE)):
                break
        time.sleep(0.05)

    time.sleep(0.5)                               # let _route_seen fill from pose info
    _purge_stale(node)

    # "spawn hovering": teleport the drone straight to cruise altitude BEFORE
    # any motor runs. Ground takeoffs occasionally tip the drone on its wheels
    # and a tumbling drone can career into the rover — skip the ground entirely.
    with _lock:
        dz = dict(_state[DRONE]); rz = dict(_state[ROVER])
    p = Pose(); p.name = DRONE
    p.position.x = dz["x"]; p.position.y = dz["y"]
    p.position.z = rz["z"] + FLY_ALT
    p.orientation.w = 1.0
    try:
        node.request(SETPOSE_SVC, p, Pose, Boolean, 500)
    except Exception:
        pass
    time.sleep(0.4)                               # let poses reflect the new spot

    # upright follow-target for the GUI camera (see _CAM_SDF)
    _remove_model(node, "rover_cam")              # clear older-named leftovers
    _remove_model(node, CAM_NAME)                 # clear stale copy, if any
    _spawn_model(node, CAM_NAME, rz["x"], rz["y"], rz["z"] + CAM_LIFT, _CAM_SDF)
    threading.Thread(target=_cam_center_updater, args=(node, stop),
                     daemon=True).start()
    t_start = time.monotonic()                    # test clock starts after setup

    rover_thread = threading.Thread(target=_rover_patrol, args=(node, rover_pub, stop),
                                    daemon=True)
    rover_thread.start()

    # drone: already hovering (teleported) — settle in place, then chase the
    # rover from behind/above. Altitude reference is the ROVER's live z: it
    # stands on the terrain, so this tracks the surface.
    phase = "settle"
    home_xy = None
    alt_sp = None
    theta = None                                   # orbit angle
    ryaw_f = None                                  # low-passed rover heading
    landing = False
    dt = 1.0 / CTRL_HZ
    last_status = 0.0

    try:
        if interactive:
            tty.setraw(fd)
        while True:
            if test_sec and time.monotonic() - t_start > test_sec:
                stop["q"] = True
            for k in (read_keys() if interactive else []):
                if k == "q":
                    stop["q"] = True
            if stop["q"] and not landing:
                landing = True
                t_land = time.monotonic()
            if landing and time.monotonic() - t_land > 20.0:
                break                              # landing safety timeout

            with _lock:
                dst = dict(_state[DRONE])
                rst = dict(_state[ROVER])
            ctl.update_rates(dst)

            if alt_sp is None:                     # first tick
                alt_sp = dst["z"]                  # already at (teleported) altitude
                home_xy = (dst["x"], dst["y"])
            # landing aims BELOW the terrain reference: the touchdown check
            # (descent stalls with setpoint below) cuts the motors at whatever
            # height the ground actually is
            alt_target = (rst["z"] - 2.0) if landing else rst["z"] + FLY_ALT
            alt_sp += _clamp(alt_target - alt_sp, -ALT_SLEW * dt, ALT_SLEW * dt)

            if phase == "settle":
                # hold position while the hover stabilises after the teleport
                sp_x, sp_y = home_xy
                sp_yaw = dst["yaw"]
                if dst["z"] > rst["z"] + FLY_ALT - 0.8 and abs(ctl.vz) < 0.5:
                    phase = DRONE_MODE             # steady — begin the show
                    ryaw_f = rst["yaw"]
            elif phase == "orbit":
                # circle the rover: seeded from where the drone is so it joins
                # the circle smoothly, advancing steadily thereafter
                if theta is None:
                    theta = math.atan2(dst["y"] - rst["y"], dst["x"] - rst["x"])
                elif not landing:
                    theta += ORBIT_RATE * dt
                sp_x = rst["x"] + ORBIT_R * math.cos(theta)
                sp_y = rst["y"] + ORBIT_R * math.sin(theta)
                sp_yaw = _wrap(theta + math.pi)    # face the rover
            else:
                # chase-cam slot: CHASE_BACK m behind the rover along its
                # (low-passed) heading, looking at it
                ryaw_f = _wrap(ryaw_f + YAW_LP * _wrap(rst["yaw"] - ryaw_f))
                sp_x = rst["x"] - CHASE_BACK * math.cos(ryaw_f)
                sp_y = rst["y"] - CHASE_BACK * math.sin(ryaw_f)
                sp_yaw = math.atan2(rst["y"] - dst["y"], rst["x"] - dst["x"])

            # touchdown: descent has stopped though the setpoint is well below —
            # we're on the ground (terrain height differs from the takeoff spot,
            # so "z back at original ground_z" is NOT a reliable check)
            if landing and abs(ctl.vz) < 0.15 and alt_sp <= dst["z"] - 0.4:
                ctl.stop()
                break
            ctl.control(dst, sp_x, sp_y, alt_sp, sp_yaw)

            now = time.monotonic()
            if now - last_status > 0.25:
                d = math.hypot(dst["x"] - rst["x"], dst["y"] - rst["y"])
                mode = "LANDING" if landing else phase.upper()
                s = (f"[{mode}] rover=({rst['x']:+.1f},{rst['y']:+.1f})  "
                     f"drone alt={dst['z']-rst['z']:+.1f}m  chase d={d:.1f}m"
                     f"   (Q = quit)")
                sys.stdout.write("\r\x1b[K" + s); sys.stdout.flush()
                last_status = now

            time.sleep(dt)
    finally:
        stop["q"] = True
        if interactive:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        ctl.stop()
        m = Twist(); rover_pub.publish(m)          # stop the rover
        rover_thread.join(timeout=2.0)
        print("\nRemoving route markers…")
        _clear_route(node)
        print("Stopped.")


if __name__ == "__main__":
    main()
