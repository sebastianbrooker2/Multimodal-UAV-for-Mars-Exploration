#!/usr/bin/env python3
"""
Keyboard / random drive controller for the mars_drone's wheels.

Publishes gz.msgs.Twist to the DiffDrive plugin on /mars_drone/cmd_vel.
The drone rolls around on its two drive wheels + casters.

Usage:
    python3 Tools/simulation/gz/drone_drive.py            # WASD keyboard
    python3 Tools/simulation/gz/drone_drive.py --random   # random walk

Keyboard:
    W / S   forward / back
    A / D   turn left / right
    space   stop
    Q       quit (zeros velocity)

Ctrl-C also stops and zeros the velocity.
"""

import argparse
import random
import subprocess
import sys
import termios
import threading
import time
import tty


TOPIC = "/mars_drone/cmd_vel"
SPEED = 1.2     # m/s
TURN  = 1.0     # rad/s


def _pub(linear: float, angular: float) -> None:
    msg = f"linear: {{x: {linear:.3f}}} angular: {{z: {angular:.3f}}}"
    subprocess.run(
        ["gz", "topic", "-t", TOPIC, "-m", "gz.msgs.Twist", "-p", msg],
        capture_output=True,
    )


# ── random walk mode ──────────────────────────────────────────────────────────
STATES = [
    ("cruise",    0.50,  SPEED,  0.00, (4, 8)),
    ("arc_left",  0.20,  SPEED,  TURN, (2, 4)),
    ("arc_right", 0.20,  SPEED, -TURN, (2, 4)),
    ("spin",      0.05,  0.00,   TURN, (1, 3)),
    ("pause",     0.05,  0.00,   0.00, (1, 2)),
]


def random_walk() -> None:
    print(f"mars_drone random drive → {TOPIC}   (Ctrl-C to stop)\n")
    deadline = 0.0
    try:
        while True:
            now = time.monotonic()
            if now >= deadline:
                label, _, lv, av, dur = random.choices(
                    STATES, weights=[s[1] for s in STATES])[0]
                d = random.uniform(*dur)
                deadline = now + d
                _pub(lv, av)
                print(f"  {label:10s} lin={lv:+.2f} ang={av:+.2f}  {d:.1f}s")
            time.sleep(0.1)
    except KeyboardInterrupt:
        _pub(0.0, 0.0)
        print("\nStopped.")


# ── keyboard mode ─────────────────────────────────────────────────────────────
def keyboard() -> None:
    print(f"mars_drone keyboard drive → {TOPIC}")
    print("  W/S forward/back   A/D turn   space stop   Q quit\n")

    lin = ang = 0.0
    _stop = threading.Event()

    def repeater():
        # DiffDrive needs a steady command stream or it times out
        while not _stop.is_set():
            _pub(lin, ang)
            time.sleep(0.1)

    t = threading.Thread(target=repeater, daemon=True)
    t.start()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while True:
            c = sys.stdin.read(1).lower()
            if c == "w":
                lin = SPEED
            elif c == "s":
                lin = -SPEED
            elif c == "a":
                ang = TURN
            elif c == "d":
                ang = -TURN
            elif c == " ":
                lin = ang = 0.0
            elif c == "q":
                break
            # repeater thread reads lin/ang from this scope (free vars)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        _stop.set()
        _pub(0.0, 0.0)
        print("\nStopped.")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--random", action="store_true",
                    help="random walk instead of keyboard control")
    args = ap.parse_args()

    if args.random:
        random_walk()
    else:
        keyboard()


if __name__ == "__main__":
    main()
