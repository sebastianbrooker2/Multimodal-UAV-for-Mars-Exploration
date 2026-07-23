#!/usr/bin/env python3
"""
Autonomous takeoff / hover / fly / land for the mars_drone via MAVSDK.

Talks to PX4 SITL over MAVLink (UDP 14540) — no QGroundControl needed.
PX4 runs the flight controller; this script just commands it: arm, take off,
optionally fly a square, then land.

Run with the Python that has mavsdk installed (your conda env):
    python3 Tools/simulation/gz/drone_fly.py              # takeoff, hover 10 s, land
    python3 Tools/simulation/gz/drone_fly.py --square 5   # + fly a 5 m square
    python3 Tools/simulation/gz/drone_fly.py --alt 8      # takeoff to 8 m

Prereqs:
    make px4_sitl gz_mars_drone   (sim running, drone spawned)
    pip install mavsdk
"""

import argparse
import asyncio
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, Attitude


CONNECTION = "udpin://0.0.0.0:14540"   # PX4 SITL offboard port


async def connect() -> System:
    drone = System()
    print(f"Connecting to PX4 on {CONNECTION} …")
    await drone.connect(system_address=CONNECTION)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("  connected.")
            break

    # We force-arm (bypassing PX4's preflight checks), so we don't block on the
    # EKF health flags — those checks are exactly what we're overriding. We only
    # wait briefly for a position estimate to exist so takeoff has a reference,
    # then proceed regardless after a timeout.
    print("Waiting for a position estimate (checks will be force-bypassed) …")
    t0 = time.monotonic()
    TIMEOUT = 20.0
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            print("  position estimate ready.")
            break
        if time.monotonic() - t0 > TIMEOUT:
            print(f"  timed out after {TIMEOUT:.0f}s — proceeding anyway (force-arm).")
            break

    return drone


async def _monitor(drone: System, stop: asyncio.Event) -> None:
    """Background: continuously print armed / flight-mode / in-air / altitude."""
    armed = mode = in_air = None
    rel_alt = 0.0

    async def watch_armed():
        nonlocal armed
        async for v in drone.telemetry.armed():
            if v != armed:
                print(f"    [telem] armed      → {v}")
                armed = v
            if stop.is_set():
                return

    async def watch_mode():
        nonlocal mode
        async for v in drone.telemetry.flight_mode():
            if v != mode:
                print(f"    [telem] flightmode → {v}")
                mode = v
            if stop.is_set():
                return

    async def watch_inair():
        nonlocal in_air
        async for v in drone.telemetry.in_air():
            if v != in_air:
                print(f"    [telem] in_air     → {v}")
                in_air = v
            if stop.is_set():
                return

    async def watch_alt():
        nonlocal rel_alt
        async for p in drone.telemetry.position():
            rel_alt = p.relative_altitude_m
            if stop.is_set():
                return

    # Print altitude on a steady 1 s cadence
    async def ticker():
        while not stop.is_set():
            print(f"    [telem] rel_alt={rel_alt:+.2f} m  armed={armed}  mode={mode}  in_air={in_air}")
            await asyncio.sleep(1.0)

    await asyncio.gather(watch_armed(), watch_mode(), watch_inair(),
                         watch_alt(), ticker())


async def run(args) -> None:
    drone = await connect()

    stop = asyncio.Event()
    mon = asyncio.create_task(_monitor(drone, stop))

    try:
        # 1) Enter OFFBOARD (attitude) *before* arming. If we arm first, PX4
        #    drops into HOLD, which needs the (broken) position estimate and
        #    fail-safe-disarms within ~2s. Attitude offboard needs only the IMU
        #    tilt estimate + an open-loop thrust, so the bad height/velocity
        #    estimate is irrelevant.
        print("Priming offboard attitude setpoints (level, idle thrust) …")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, 0.1))
        await asyncio.sleep(0.5)
        try:
            await drone.offboard.start()
            print("  offboard.start() OK — in OFFBOARD before arming")
        except OffboardError as e:
            print(f"  offboard.start() FAILED: {e._result.result}")
            print("  (PX4 refused Offboard — see pxh> console.)")
            return

        # 2) Now force-arm while already in OFFBOARD.
        print("Force-arming (bypassing all preflight checks) …")
        try:
            await drone.action.arm_force()
            print("  arm_force() returned OK")
        except Exception as e:
            print(f"  arm_force() FAILED: {e!r}")
            return

        # 3) Confirm it stays armed (COM_DISARM_LAND/PRFLT must be 0).
        await asyncio.sleep(2.5)
        is_armed = await _first(drone.telemetry.armed())
        print(f"  armed state after 2.5s: {is_armed}")
        if not is_armed:
            print("  -> still being disarmed. Did COM_DISARM_LAND/PRFLT load? "
                  "(clear parameters.bson + restart sim). See pxh> console.")
            return

        print(f"Climbing  {args.climb:.0f}s  (thrust {args.climb_thrust}) …")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, args.climb_thrust))
        await asyncio.sleep(args.climb)

        print(f"Hovering  {args.hover:.0f}s  (thrust {args.hover_thrust}) …")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, args.hover_thrust))
        await asyncio.sleep(args.hover)

        print(f"Descending {args.climb:.0f}s  (thrust {args.descend_thrust}) …")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, args.descend_thrust))
        await asyncio.sleep(args.climb)

        print("Stopping & disarming …")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, 0.0))
        try:
            await drone.offboard.stop()
        except OffboardError as e:
            print(f"  offboard.stop() failed: {e._result.result}")
        await drone.action.disarm()
        print("Done.")
    finally:
        stop.set()
        mon.cancel()


async def _first(stream):
    """Return the first value from an async telemetry stream."""
    async for v in stream:
        return v


def main() -> None:
    ap = argparse.ArgumentParser(description="Fly the mars_drone via MAVSDK (offboard attitude).")
    ap.add_argument("--climb",          type=float, default=4.0,  help="climb/descend time (s)")
    ap.add_argument("--hover",          type=float, default=8.0,  help="hover time (s)")
    ap.add_argument("--climb-thrust",   type=float, default=0.85, help="thrust while climbing (0..1)")
    ap.add_argument("--hover-thrust",   type=float, default=0.65, help="thrust while hovering (0..1)")
    ap.add_argument("--descend-thrust", type=float, default=0.45, help="thrust while descending (0..1)")
    args = ap.parse_args()

    asyncio.run(run(args))


if __name__ == "__main__":
    main()
