#!/usr/bin/env python3
"""
Keyboard control with REAL physics flight for the mars_drone (standalone world).

Unlike manual_control.py (which teleports the drone with set_pose), this spins
the 4 rotors with genuine thrust and runs a stabilising PID controller that
reads Gazebo's GROUND-TRUTH pose (so no PX4, no EKF). The drone really flies:
it has momentum, it collides with terrain/walls, it must be balanced.

    gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf   # terminal 1
    python3 Tools/simulation/gz/fly_physics.py                 # terminal 2

Controls
  GROUND:  W/S drive   A/D turn   SPACE stop   E take off   Q quit
  FLIGHT (velocity targets — opposite key cancels, so it returns to hover):
           W/S  faster/slower forward (− = backward)
           ←/→  strafe left/right
           A/D  yaw left/right
           U/L  altitude up/down
           SPACE  zero all velocities → hover in place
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
    from gz.msgs10.pose_v_pb2 import Pose_V
except Exception as e:
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    sys.exit(1)

# ── topics ────────────────────────────────────────────────────────────────────
DRONE_NAME = "mars_drone"
POSE_TOPIC = "/world/mars/pose/info"
CMDVEL     = "/mars_drone/cmd_vel"
MOTORS     = "/mars_drone/command/motor_speed"

# ── airframe / physics constants ─────────────────────────────────────────────
MASS      = 5.2          # kg (base 4.0 + 4 rotors 0.1 + 4 wheels 0.2)
GRAV      = 3.71         # Mars m/s²
KF        = 8.54858e-6   # motor thrust constant: thrust = KF * ω²
W_MAX     = 1000.0       # max rotor rad/s
F_MAX     = KF * W_MAX * W_MAX            # max thrust per motor (N)
HOVER_T   = MASS * GRAV                   # total thrust to hover (N)

# ── controller gains (per-motor thrust deltas, Newtons) ──────────────────────
KP_Z, KD_Z       = 11.0, 9.0      # altitude  (N per m, N per m/s)
KP_ATT, KD_ATT   = 26.0, 9.0      # roll/pitch (N per rad, N per rad/s)
KP_YAW           = 3.0            # yaw rate  (N per rad/s)
D_MAX            = 4.0            # clamp per-motor attitude delta (N)
DYAW_MAX         = 2.0

# ── mixer signs (derived from the geometry; flip ±1 if it still misbehaves) ──
# Roll uses the ±Y rotors (torque ∝ +y·f); pitch uses the ±X rotors (torque ∝
# −x·f) → pitch sign is OPPOSITE roll. Yaw must be −1 so yaw-rate feedback DAMPS
# the spin instead of amplifying it (that was the "it spun" symptom).
ROLL_SIGN  = +1
PITCH_SIGN = -1
YAW_SIGN   = -1

# ── manual setpoints (VELOCITY model: keys nudge a target, opposite cancels) ──
VEL_STEP   = 1.0         # m/s added to target velocity per W/S (and ←/→) press
MAX_VEL    = 4.0         # m/s cap on target horizontal velocity
YAW_STEP   = 0.4         # rad/s added per A/D press
MAX_YAW    = 1.6         # rad/s cap
ALT_STEP   = 0.5         # m added to target altitude per U/L press
KV_TILT    = 0.13        # rad of tilt commanded per (m/s) of velocity error
MAX_TILT   = 0.25        # rad cap on commanded tilt
TAKEOFF_RISE = 3.0       # m
DRIVE_SPEED, DRIVE_TURN = 0.9, 0.9
CTRL_HZ    = 100.0

# ── ground-truth state (from gz) ─────────────────────────────────────────────
_lock = threading.Lock()
_state = {"x": 0.0, "y": 0.0, "z": 3.6, "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "t": 0.0}
_have = [False]


def _on_pose(raw, _info):
    msg = Pose_V(); msg.ParseFromString(raw)
    for p in msg.pose:
        if p.name == DRONE_NAME:
            q = p.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with _lock:
                _state.update(x=p.position.x, y=p.position.y, z=p.position.z,
                              roll=roll, pitch=pitch, yaw=yaw, t=time.monotonic())
                _have[0] = True
            return


# ── keyboard ──────────────────────────────────────────────────────────────────
def read_keys():
    keys = []
    while select.select([sys.stdin], [], [], 0)[0]:
        c = sys.stdin.read(1)
        if c == "\x1b":
            if select.select([sys.stdin], [], [], 0.05)[0]:
                pre = sys.stdin.read(1)
                if pre in ("[", "O") and select.select([sys.stdin], [], [], 0.05)[0]:
                    code = sys.stdin.read(1)
                    a = {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(code)
                    if a:
                        keys.append(a)
        else:
            keys.append(c.lower())
    return keys


class Out:
    def __init__(self, node):
        self.cmd = node.advertise(CMDVEL, Twist)
        self.mot = node.advertise(MOTORS, Actuators)

    def drive(self, v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(w); self.cmd.publish(m)

    def motors(self, f0, f1, f2, f3):
        def w(f):  # thrust (N) → rad/s
            return math.sqrt(max(0.0, min(F_MAX, f)) / KF)
        m = Actuators(); m.velocity[:] = [w(f0), w(f1), w(f2), w(f3)]; self.mot.publish(m)


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def main():
    node = gz_transport.Node()
    node.subscribe_raw(POSE_TOPIC, _on_pose, Pose_V.DESCRIPTOR.full_name,
                       gz_transport.SubscribeOptions())
    out = Out(node)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    stop = {"q": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(q=True))

    mode = "GROUND"
    lin = ang = 0.0
    tv_fwd = tv_strafe = yawrate_sp = 0.0     # flight target velocities
    pitch_sp = roll_sp = 0.0                  # derived each tick from velocity error
    alt_sp = 3.6
    ground_z = 3.6
    flying = False

    # derivative state
    prev = {"x": 0.0, "y": 0.0, "z": 3.6, "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "t": time.monotonic()}
    vx = vy = vz = rrate = prate = yrate = 0.0
    dt = 1.0 / CTRL_HZ
    last_status = 0.0

    print(__doc__)
    print("Ready (GROUND). Waiting for pose…")
    while not _have[0] and not stop["q"]:
        time.sleep(0.05)

    try:
        tty.setraw(fd)
        while not stop["q"]:
            keys = read_keys()
            with _lock:
                st = dict(_state)

            # finite-difference rates (ground truth is clean; light smoothing)
            ddt = max(1e-3, st["t"] - prev["t"])
            if st["t"] != prev["t"]:
                a = 0.5
                vx   = (1 - a) * vx   + a * (st["x"] - prev["x"]) / ddt
                vy   = (1 - a) * vy   + a * (st["y"] - prev["y"]) / ddt
                vz   = (1 - a) * vz   + a * (st["z"] - prev["z"]) / ddt
                rrate = (1 - a) * rrate + a * _wrap(st["roll"] - prev["roll"]) / ddt
                prate = (1 - a) * prate + a * _wrap(st["pitch"] - prev["pitch"]) / ddt
                yrate = (1 - a) * yrate + a * _wrap(st["yaw"] - prev["yaw"]) / ddt
                prev.update(x=st["x"], y=st["y"], z=st["z"], roll=st["roll"],
                            pitch=st["pitch"], yaw=st["yaw"], t=st["t"])

            if mode == "GROUND":
                for k in keys:
                    if k == "w": lin = DRIVE_SPEED
                    elif k == "s": lin = -DRIVE_SPEED
                    elif k == "a": ang = DRIVE_TURN
                    elif k == "d": ang = -DRIVE_TURN
                    elif k == " ": lin = ang = 0.0
                    elif k == "q": stop["q"] = True
                    elif k == "e":
                        out.drive(0.0, 0.0)
                        ground_z = st["z"]; alt_sp = st["z"] + TAKEOFF_RISE
                        pitch_sp = roll_sp = yawrate_sp = 0.0
                        flying = True; mode = "FLIGHT"
                out.drive(lin, ang)
                if not flying:
                    out.motors(0, 0, 0, 0)

            else:  # FLIGHT — real-thrust stabilised control, velocity targets
                landing = False
                for k in keys:
                    if k == "w": tv_fwd = _clamp(tv_fwd + VEL_STEP, -MAX_VEL, MAX_VEL)
                    elif k == "s": tv_fwd = _clamp(tv_fwd - VEL_STEP, -MAX_VEL, MAX_VEL)
                    elif k == "right": tv_strafe = _clamp(tv_strafe + VEL_STEP, -MAX_VEL, MAX_VEL)
                    elif k == "left":  tv_strafe = _clamp(tv_strafe - VEL_STEP, -MAX_VEL, MAX_VEL)
                    elif k == "a": yawrate_sp = _clamp(yawrate_sp + YAW_STEP, -MAX_YAW, MAX_YAW)
                    elif k == "d": yawrate_sp = _clamp(yawrate_sp - YAW_STEP, -MAX_YAW, MAX_YAW)
                    elif k == "u": alt_sp += ALT_STEP
                    elif k == "l": alt_sp -= ALT_STEP
                    elif k == " ": tv_fwd = tv_strafe = yawrate_sp = 0.0   # full hover
                    elif k == "e": landing = True
                    elif k == "q": landing = True; stop["q"] = True

                if landing:
                    alt_sp = ground_z
                    tv_fwd = tv_strafe = yawrate_sp = 0.0

                # touchdown detection during landing
                if alt_sp <= ground_z + 0.05 and st["z"] <= ground_z + 0.25 and abs(vz) < 0.4:
                    out.motors(0, 0, 0, 0)
                    flying = False; mode = "GROUND"; lin = ang = 0.0
                else:
                    # ── OUTER LOOP: velocity error → desired tilt ──
                    yaw = st["yaw"]
                    body_fwd = vx * math.cos(yaw) + vy * math.sin(yaw)
                    body_left = -vx * math.sin(yaw) + vy * math.cos(yaw)
                    pitch_sp = _clamp(KV_TILT * (tv_fwd - body_fwd), -MAX_TILT, MAX_TILT)
                    # +roll accelerates right, so strafe-right target uses -body_left
                    roll_sp = _clamp(KV_TILT * (tv_strafe + body_left), -MAX_TILT, MAX_TILT)

                    # ── INNER LOOP: attitude/altitude PID ──
                    T = HOVER_T + KP_Z * (alt_sp - st["z"]) - KD_Z * vz
                    T = _clamp(T, 0.0, 4 * F_MAX)
                    base = T / 4.0
                    Mp = _clamp(KP_ATT * (pitch_sp - st["pitch"]) - KD_ATT * prate, -D_MAX, D_MAX)
                    Mr = _clamp(KP_ATT * (roll_sp - st["roll"]) - KD_ATT * rrate, -D_MAX, D_MAX)
                    My = _clamp(KP_YAW * (yawrate_sp - yrate), -DYAW_MAX, DYAW_MAX)
                    # PLUS-quad mix: rotor_0 front(+X)CCW, 1 rear(-X)CCW, 2 right(+Y)CW, 3 left(-Y)CW
                    f0 = base + PITCH_SIGN * Mp + YAW_SIGN * My
                    f1 = base - PITCH_SIGN * Mp + YAW_SIGN * My
                    f2 = base + ROLL_SIGN * Mr - YAW_SIGN * My
                    f3 = base - ROLL_SIGN * Mr - YAW_SIGN * My
                    out.motors(f0, f1, f2, f3)

            now = time.monotonic()
            if now - last_status > 0.25:
                if mode == "GROUND":
                    s = f"[GROUND] lin={lin:+.1f} ang={ang:+.1f}   (E=take off)"
                else:
                    s = (f"[FLIGHT] alt={st['z']-ground_z:+.1f}m (sp {alt_sp-ground_z:+.1f})  "
                         f"tgt v: fwd={tv_fwd:+.1f} strafe={tv_strafe:+.1f} yaw={yawrate_sp:+.1f}"
                         f"   (SPACE=hover  E=land)")
                sys.stdout.write("\r\x1b[K" + s); sys.stdout.flush()
                last_status = now

            time.sleep(dt)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        out.drive(0.0, 0.0); out.motors(0, 0, 0, 0)
        print("\nStopped.")


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


if __name__ == "__main__":
    main()
