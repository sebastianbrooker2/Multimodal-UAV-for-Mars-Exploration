#!/usr/bin/env python3
"""
Directly spin the mars_drone's 4 rotors in Gazebo — no PX4, no EKF, no arming.

This bypasses the flight stack entirely: it publishes motor velocities straight
to the multicopter motor plugins, so the rotors spin and the drone physically
lifts off. It is NOT attitude-stabilised — it'll climb and may slowly drift or
tip after a few seconds. Good for a "watch it fly" demo shot.

Use with the STANDALONE world (PX4 must NOT be running, or it will fight us for
the motor topic):

    # terminal 1 — launch Gazebo with the drone (this script prints the exact
    # GZ_SIM_RESOURCE_PATH export to use):
    gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf

    # terminal 2:
    python3 Tools/simulation/gz/spin_rotors.py
    python3 Tools/simulation/gz/spin_rotors.py --climb 950 --hover 760 --hold 8

Ctrl-C stops the rotors (sets them to 0) and exits.
"""

import argparse
import os
import signal
import sys
import time

# gz Python bindings are a CPython 3.10 C-extension; re-exec under the system
# interpreter if we're somewhere they can't load (e.g. conda).
_GZ_SITE = "/usr/lib/python3/dist-packages"
_SYS_PY = "/usr/bin/python3"
if _GZ_SITE not in sys.path:
    sys.path.insert(0, _GZ_SITE)
try:
    import gz.transport13 as gz_transport
    from gz.msgs10.actuators_pb2 import Actuators
except Exception as e:
    if os.environ.get("GZ_REEXEC") != "1" and os.path.realpath(sys.executable) != _SYS_PY \
            and os.path.exists(_SYS_PY):
        os.environ["GZ_REEXEC"] = "1"
        os.execv(_SYS_PY, [_SYS_PY] + sys.argv)
    print(f"ERROR: gz Python bindings not found — {e}")
    sys.exit(1)

DEFAULT_TOPIC = "/mars_drone/command/motor_speed"
N_MOTORS = 4


def find_topic(node) -> str:
    """Prefer the default topic; otherwise pick any *command/motor_speed* topic."""
    topics = node.topic_list()
    if DEFAULT_TOPIC in topics:
        return DEFAULT_TOPIC
    for t in topics:
        if t.endswith("command/motor_speed"):
            print(f"Note: using discovered topic {t}")
            return t
    print(f"Note: motor topic not advertised yet; publishing to {DEFAULT_TOPIC} anyway.")
    return DEFAULT_TOPIC


def main() -> None:
    ap = argparse.ArgumentParser(description="Directly spin mars_drone rotors in Gazebo.")
    ap.add_argument("--climb",   type=float, default=920.0, help="rotor vel while climbing (rad/s, max ~1000)")
    ap.add_argument("--hover",   type=float, default=752.0, help="rotor vel to roughly hover")
    ap.add_argument("--descend", type=float, default=680.0, help="rotor vel while descending (near hover = gentle)")
    ap.add_argument("--ramp",    type=float, default=3.0,   help="climb duration (s)")
    ap.add_argument("--hold",    type=float, default=6.0,   help="hover duration (s)")
    ap.add_argument("--descend-time", type=float, default=8.0, help="descend duration (s) — long enough to reach the ground")
    ap.add_argument("--rate",    type=float, default=100.0, help="publish rate (Hz)")
    args = ap.parse_args()

    node = gz_transport.Node()
    topic = find_topic(node)
    pub = node.advertise(topic, Actuators)
    print(f"Publishing motor commands → {topic}")

    msg = Actuators()
    msg.velocity[:] = [0.0] * N_MOTORS

    stop = {"flag": False}

    def shutdown(sig, frame):
        stop["flag"] = True
    signal.signal(signal.SIGINT, shutdown)

    def hold_velocity(vel: float, duration: float, label: str):
        print(f"  {label:9s} vel={vel:.0f} rad/s  {duration:.1f}s")
        n = max(1, int(duration * args.rate))
        msg.velocity[:] = [vel] * N_MOTORS
        for _ in range(n):
            if stop["flag"]:
                return
            pub.publish(msg)
            time.sleep(1.0 / args.rate)

    # Give the publisher a moment to connect to the subscriber.
    time.sleep(0.5)

    print("Spinning up. Ctrl-C to stop.\n")
    hold_velocity(args.climb,   args.ramp,         "CLIMB")
    hold_velocity(args.hover,   args.hold,         "HOVER")
    hold_velocity(args.descend, args.descend_time, "DESCEND")

    # Always stop the rotors cleanly.
    print("\nStopping rotors.")
    msg.velocity[:] = [0.0] * N_MOTORS
    for _ in range(10):
        pub.publish(msg)
        time.sleep(0.02)


if __name__ == "__main__":
    main()
