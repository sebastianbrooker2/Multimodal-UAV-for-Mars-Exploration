#!/usr/bin/env python3
"""
Manual keyboard control for the mars_drone — drive on the ground, then take off
and fly. Runs on the STANDALONE world (no PX4):

    gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf   # terminal 1
    python3 Tools/simulation/gz/manual_control.py              # terminal 2

How it works (two modes):
  • GROUND  — real physics. Keys send velocity to the DiffDrive wheels.
  • FLIGHT  — kinematic. The drone is moved via set_pose (rotors spun for show),
              so it's perfectly stable and controllable. Toggle with E.

Controls
  GROUND:  W/S drive fwd/back   A/D turn   SPACE stop   E take off   Q quit
  FLIGHT:  W/S fwd/back   A/D yaw   ↑/↓ altitude   ←/→ strafe   SPACE hover
           E land    Q land & quit
"""

import math
import os
import select
import signal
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
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.actuators_pb2 import Actuators
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean
except Exception as e:
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    sys.exit(1)

# ── config ────────────────────────────────────────────────────────────────────
WORLD        = "mars"
DRONE_NAME   = "mars_drone"
POSE_TOPIC   = "/world/mars/pose/info"
CMDVEL       = "/mars_drone/cmd_vel"
MOTORS       = "/mars_drone/command/motor_speed"
SETPOSE_SVC  = "/world/mars/set_pose"

DRIVE_SPEED  = 0.9     # m/s ground
DRIVE_TURN   = 0.9     # rad/s ground
FLY_SPEED    = 2.5     # m/s flight translate
FLY_STRAFE   = 2.0     # m/s flight sideways
FLY_YAW      = 1.0     # rad/s flight yaw
FLY_CLIMB    = 4.0     # m/s flight vertical
ROTOR_HOVER  = 752.0   # rad/s (visual)
TAKEOFF_RISE = 2.5     # m it auto-rises on takeoff
RATE         = 50.0    # Hz control loop

# ── shared pose (from gz) ─────────────────────────────────────────────────────
_lock = threading.Lock()
_pose = [0.0, -4.0, 3.65, 0.0]   # x y z yaw
_have_pose = [False]


def _on_pose(raw, _info):
    msg = Pose_V(); msg.ParseFromString(raw)
    for p in msg.pose:
        if p.name == DRONE_NAME:
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            with _lock:
                _pose[:] = [p.position.x, p.position.y, p.position.z, yaw]
                _have_pose[0] = True
            return


# ── keyboard (raw, non-blocking, arrow-aware) ─────────────────────────────────
def read_keys():
    keys = []
    while select.select([sys.stdin], [], [], 0)[0]:
        c = sys.stdin.read(1)
        if c == "\x1b":                       # escape — maybe an arrow key
            # Arrows arrive as ESC [ A/B/C/D (CSI) OR ESC O A/B/C/D (SS3,
            # "application cursor mode") depending on the terminal. Accept both.
            if select.select([sys.stdin], [], [], 0.05)[0]:
                prefix = sys.stdin.read(1)
                if prefix in ("[", "O") and select.select([sys.stdin], [], [], 0.05)[0]:
                    code = sys.stdin.read(1)
                    arrow = {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(code)
                    if arrow:
                        keys.append(arrow)
                else:
                    keys.append("ESC")
            else:
                keys.append("ESC")
        else:
            keys.append(c.lower())
    return [k for k in keys if k]


# ── publishers ────────────────────────────────────────────────────────────────
class Out:
    def __init__(self, node):
        self.node = node
        self.cmd = node.advertise(CMDVEL, Twist)
        self.mot = node.advertise(MOTORS, Actuators)

    def drive(self, v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(w); self.cmd.publish(m)

    def rotors(self, vel):
        m = Actuators(); m.velocity[:] = [float(vel)] * 4; self.mot.publish(m)

    def set_pose(self, x, y, z, yaw):
        p = Pose(); p.name = DRONE_NAME
        p.position.x = float(x); p.position.y = float(y); p.position.z = float(z)
        p.orientation.z = math.sin(yaw / 2); p.orientation.w = math.cos(yaw / 2)
        try:
            self.node.request(SETPOSE_SVC, p, Pose, Boolean, 200)
        except Exception:
            pass


def main():
    node = gz_transport.Node()
    node.subscribe_raw(POSE_TOPIC, _on_pose, Pose_V.DESCRIPTOR.full_name,
                       gz_transport.SubscribeOptions())
    out = Out(node)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    stop = {"q": False}

    def shutdown(sig, frame):
        stop["q"] = True
    signal.signal(signal.SIGINT, shutdown)

    mode = "GROUND"
    lin = ang = 0.0                          # ground velocity state
    fvel = svel = yawrate = vvel = 0.0       # flight velocity state
    tgt = [0.0, 0.0, 0.0, 0.0]               # flight target x y z yaw
    ground_z = 3.61
    tick = 1.0 / RATE
    last_status = 0.0

    print(__doc__)
    print("Ready. (GROUND mode)\n")
    try:
        tty.setraw(fd)
        while not stop["q"]:
            keys = read_keys()

            if mode == "GROUND":
                for k in keys:
                    if k == "w": lin = DRIVE_SPEED
                    elif k == "s": lin = -DRIVE_SPEED
                    elif k == "a": ang = DRIVE_TURN
                    elif k == "d": ang = -DRIVE_TURN
                    elif k == " ": lin = ang = 0.0
                    elif k == "q": stop["q"] = True
                    elif k == "e":
                        # take off: capture current pose, rise kinematically
                        with _lock:
                            x, y, z, yaw = _pose
                        ground_z = z
                        tgt[:] = [x, y, z, yaw]
                        out.drive(0.0, 0.0)
                        lin = ang = 0.0
                        _takeoff(out, tgt, ground_z, stop)
                        fvel = svel = yawrate = vvel = 0.0
                        mode = "FLIGHT"
                out.drive(lin, ang)
                out.rotors(0.0)

            else:  # FLIGHT
                land = False
                for k in keys:
                    if k == "w": fvel = FLY_SPEED
                    elif k == "s": fvel = -FLY_SPEED
                    elif k == "a": yawrate = FLY_YAW
                    elif k == "d": yawrate = -FLY_YAW
                    elif k == "UP": vvel = FLY_CLIMB
                    elif k == "DOWN": vvel = -FLY_CLIMB
                    elif k == "LEFT": svel = FLY_STRAFE
                    elif k == "RIGHT": svel = -FLY_STRAFE
                    elif k == " ": fvel = svel = yawrate = vvel = 0.0
                    elif k == "e": land = True
                    elif k == "q": land = True; stop["q"] = True
                if land:
                    _land(out, tgt, ground_z, stop)
                    mode = "GROUND"
                    lin = ang = 0.0
                    continue
                # integrate the kinematic target
                x, y, z, yaw = tgt
                yaw += yawrate * tick
                x += (fvel * math.cos(yaw) - svel * math.sin(yaw)) * tick
                y += (fvel * math.sin(yaw) + svel * math.cos(yaw)) * tick
                z = max(ground_z, z + vvel * tick)
                tgt[:] = [x, y, z, yaw]
                out.set_pose(x, y, z, yaw)
                out.rotors(ROTOR_HOVER)

            now = time.monotonic()
            if now - last_status > 0.25:
                if mode == "GROUND":
                    s = f"[GROUND] drive lin={lin:+.1f} ang={ang:+.1f}   (E=take off)"
                else:
                    s = (f"[FLIGHT] alt={tgt[2]-ground_z:+.1f}m  fwd={fvel:+.1f} "
                         f"strafe={svel:+.1f} yaw={yawrate:+.1f} climb={vvel:+.1f}  (E=land)")
                sys.stdout.write("\r\x1b[K" + s); sys.stdout.flush()
                last_status = now

            time.sleep(tick)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        out.drive(0.0, 0.0); out.rotors(0.0)
        print("\nStopped.")


def _takeoff(out, tgt, ground_z, stop):
    """Spin rotors up and rise to hover altitude."""
    x, y, _, yaw = tgt
    t0 = time.monotonic()
    while not stop["q"]:
        f = (time.monotonic() - t0) / 1.8
        if f >= 1.0:
            break
        z = ground_z + TAKEOFF_RISE * f
        out.set_pose(x, y, z, yaw)
        out.rotors(ROTOR_HOVER * min(1.0, f * 1.3))
        time.sleep(1.0 / RATE)
    tgt[2] = ground_z + TAKEOFF_RISE


def _land(out, tgt, ground_z, stop):
    """Descend to the ground, then settle so it doesn't bounce/tip."""
    x, y, z0, yaw = tgt
    t0 = time.monotonic()
    dur = max(2.0, (z0 - ground_z) / 1.2)
    while not stop["q"]:
        f = (time.monotonic() - t0) / dur
        if f >= 1.0:
            break
        out.set_pose(x, y, z0 + (ground_z - z0) * f, yaw)
        out.rotors(ROTOR_HOVER * (1.0 - 0.6 * f))
        time.sleep(1.0 / RATE)
    # settle: pin level on the ground while rotors stop, bleeding off velocity
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.2:
        out.set_pose(x, y, ground_z, yaw)
        out.rotors(ROTOR_HOVER * 0.3 * max(0.0, 1 - (time.monotonic() - t0) / 1.2))
        time.sleep(1.0 / RATE)
    out.set_pose(x, y, ground_z, yaw)
    out.rotors(0.0)
    tgt[2] = ground_z


if __name__ == "__main__":
    main()
