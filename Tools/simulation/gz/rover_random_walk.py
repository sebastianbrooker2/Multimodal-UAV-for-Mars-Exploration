#!/usr/bin/env python3
"""
Random walk controller for the Perseverance rover in Gazebo Harmonic.
Publishes Twist commands to the DiffDrive plugin — real wheel torque,
real ground contact.

Topic: /model/perseverance_rover/cmd_vel  (gz.msgs.Twist)

Usage:
    python3 Tools/simulation/gz/rover_random_walk.py

Ctrl+C to stop and zero the velocity.
"""
import random
import subprocess
import threading
import time


TOPIC   = "/model/perseverance_lidar/cmd_vel"
HZ      = 10          # command rate
SPEED   = 0.4         # m/s forward — modest for Mars terrain
TURN    = 0.5         # rad/s turn rate

# State machine: (label, weight, linear_m_s, angular_rad_s, duration_range_s)
# angular=None means pick a random direction each time the state is entered.
STATES = [
    ("cruise",     0.50,  SPEED,  0.00,  (5, 10)),
    ("arc_left",   0.20,  SPEED,  TURN,  (2, 4)),
    ("arc_right",  0.20,  SPEED, -TURN,  (2, 4)),
    ("pause",      0.10,  0.00,   0.00,  (1, 2)),
]


def _pub(linear: float, angular: float) -> None:
    msg = f"linear: {{x: {linear:.3f}}} angular: {{z: {angular:.3f}}}"
    subprocess.run(
        ["gz", "topic", "-t", TOPIC, "-m", "gz.msgs.Twist", "-p", msg],
        capture_output=True,
    )


def main() -> None:
    linear_v  = SPEED
    angular_v = 0.0
    deadline  = time.monotonic() + 3.0

    # Background thread for publishing so timing stays clean
    _lock   = threading.Lock()
    _cmd    = [linear_v, angular_v]
    _stop   = threading.Event()

    def _publisher():
        while not _stop.is_set():
            with _lock:
                l, a = _cmd
            _pub(l, a)
            time.sleep(1.0 / HZ)

    pub_thread = threading.Thread(target=_publisher, daemon=True)
    pub_thread.start()

    print(f"Perseverance rover random walk  →  {TOPIC}")
    print("Waiting 3 s for rover to settle on the ground …\n")
    time.sleep(3.0)
    print("Ctrl+C to stop.\n")

    try:
        while True:
            now = time.monotonic()
            if now >= deadline:
                label, weight, lv, av, dur_range = random.choices(
                    STATES, weights=[s[1] for s in STATES]
                )[0]
                duration = random.uniform(*dur_range)
                deadline = now + duration
                with _lock:
                    _cmd[0] = lv
                    _cmd[1] = av
                print(f"  {label:12s}  lin={lv:+.2f} m/s  ang={av:+.2f} r/s  {duration:.1f}s")
            time.sleep(0.1)

    except KeyboardInterrupt:
        _stop.set()
        _pub(0.0, 0.0)
        print("\nRover stopped.")


if __name__ == "__main__":
    main()
