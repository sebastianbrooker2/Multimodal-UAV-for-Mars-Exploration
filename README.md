# Multimodal UAV for Mars Exploration

A Gazebo Harmonic simulation of a custom quadcopter drone and a Perseverance-class rover exploring a Mars environment. The drone can fly autonomously or drive on its wheels; the rover explores terrain and builds a live lidar map. Both are controlled directly through Gazebo — no ROS middleware required.

Built on top of the [Space ROS Gazebo Demos](https://github.com/space-ros/demos) Mars world and NASA Perseverance model assets.

---


Please excuse the compression

https://github.com/user-attachments/assets/0471a489-eb22-4759-9e27-9c7af2f1509c



## Demo

**Scout mission:** the drone surveys terrain from the air, identifies the flattest safe route, then guides the rover along it. The rover builds a live 2D lidar map as it drives.

> `scout_mission.py` — full autonomous scout + guide sequence  
> `rover_map.py` — standalone live lidar map window  
> `fly_physics.py` — manual keyboard flight controller (real physics, no EKF)

---

## Stack

| Layer | Tool |
|---|---|
| Simulation | Gazebo Harmonic (gz-sim 8) |
| Physics | ODE, Mars gravity (3.71 m/s²) |
| Drone model | Custom STL quadcopter (plus layout, 4-wheel skid steer) |
| Rover model | NASA Perseverance (Space ROS assets) + 2D lidar |
| Control | Direct `gz.transport` Python bindings — no ROS, no PX4 EKF |
| Mapping | Live matplotlib top-down lidar map |

---

## Custom Drone — `mars_drone`

A plus-layout quadcopter built from custom OnShape STL geometry:

- **Frame:** navy blue carbon-look, 0.875 m arm length
- **Rotors:** 4 rotors (2 CCW, 2 CW), black glossy finish, `MulticopterMotorModel` plugin
- **Wheels:** 4-wheel skid steer (Wheel.stl ×4), `DiffDrive` plugin — drive on the ground *or* fly
- **Sensors:** downward-pointing 16-beam lidar (360° horizontal, 100 m range), IMU, barometer, magnetometer, GPS

The drone's flight controller (`fly_physics.py`) reads Gazebo ground-truth pose and runs a PD attitude + altitude cascade controller — bypassing EKF entirely for stable Mars flight.

---

## Rover — `perseverance_lidar`

NASA Perseverance rover model from the Space ROS Sim Sprint, extended with:

- 16-beam 2D lidar (360° scan, 30 m range, topic `/rover/lidar`)
- Random-walk autonomous drive via `rover_random_walk.py`
- Live top-down terrain map from `rover_map.py`

---

## World — `mars_freeflight.sdf`

Mars environment combining:

- Space ROS `martian_surface` GLB terrain (visual)
- Invisible flat collision plane at Z = 3.3 m (reliable physics ground contact)
- Mars atmosphere colours, directional sun, gravity 3.71 m/s²
- Both `mars_drone` and `perseverance_lidar` spawned by Gazebo directly

---

## Launch

### Requirements

- Gazebo Harmonic (`gz-sim8`)
- Python 3.10 system install (`/usr/bin/python3`) with `gz.transport13` and `gz.msgs10`
- `numpy`, `matplotlib` (both Python 3.10 and conda 3.13)
- Space ROS model assets at `~/spaceros_gz_demos/spaceros_gz_demos/models/`

### Start the simulation

```bash
export GZ_SIM_RESOURCE_PATH=$HOME/PX4-Autopilot/Tools/simulation/gz/models:$HOME/.gz/models:$HOME/spaceros_gz_demos/spaceros_gz_demos/models

gz sim -r Tools/simulation/gz/worlds/mars_freeflight.sdf
```

### Scripts (run in separate terminals)

```bash
# Full scout mission (drone surveys + rover follows route)
python3 Tools/simulation/gz/scout_mission.py

# Rover random walk + live lidar map
python3 Tools/simulation/gz/rover_random_walk.py &
/usr/bin/python3 Tools/simulation/gz/rover_map.py

# Manual keyboard flight (real physics, no EKF)
/usr/bin/python3 Tools/simulation/gz/fly_physics.py

# Manual drone wheel drive (WASD or --random)
/usr/bin/python3 Tools/simulation/gz/drone_drive.py
```

---

## Controls — `fly_physics.py`

| Key | Action |
|---|---|
| `E` | Toggle GROUND ↔ FLIGHT mode |
| `W` / `S` | Forward / backward velocity |
| `A` / `D` | Yaw left / right |
| `←` / `→` | Strafe left / right |
| `U` / `L` | Climb / descend |
| `SPACE` | Zero all velocity (hover in place) |
| `WASD` (ground) | Drive wheels |

---

## Scout Mission Phases

1. **Exploring** — drone drives to vantage points, flies up for aerial lidar scans of terrain below
2. **Planning** — picks flattest safe route for rover using per-cell lidar height variance; spawns sphere waypoint markers in Gazebo
3. **Guiding** — rover drives the planned route; drone idles (solar recharge)

Battery model: solar trickle (+0.55%/s) minus per-mode cost (flying −0.80%/s, driving −0.40%/s, idle −0.05%/s).

---

## File Structure

```
Tools/simulation/gz/
├── worlds/
│   ├── mars_freeflight.sdf     # Main simulation world
│   └── mars.sdf                # PX4 SITL variant
├── models/
│   ├── mars_drone/             # Custom quadcopter SDF + STL meshes
│   └── perseverance_lidar/     # Rover model with lidar added
├── scout_mission.py            # Full autonomous scout + guide demo
├── fly_physics.py              # Keyboard flight controller (real physics)
├── rover_map.py                # Live 2D lidar map (gz bindings, Python 3.10)
├── rover_random_walk.py        # Rover autonomous random walk
├── drone_drive.py              # Manual drone wheel drive
└── spin_rotors.py              # Direct rotor spin test
```

---

## Credits

- Mars terrain and Perseverance rover assets: [Space ROS Gazebo Demos](https://github.com/space-ros/demos) by David Dorf and Katie Hughes (NASA Space ROS Sim Summer Sprint Challenge)
- PX4-Autopilot base (EKF2 Mars gravity patch, airframe config): [PX4/PX4-Autopilot](https://github.com/PX4/PX4-Autopilot)
