# KUKA KR 90 R2700 pro + KP2-HV500 Welding Simulation

ROS 2 Jazzy + PyKDL kinematic simulation of a 6R KUKA **KR 90 R2700 pro** manipulator paired with a 2R KUKA **KP2-HV500** workpiece positioner following a rest-to-rest trapezoidal zigzag welding trajectory.

## Repository Structure

```
.
├── docs/                  # Datasheets, CAD archives, and assignment spec
├── kr_ws/
│   └── src/
│       └── kr90_welding/  # ROS 2 package (URDF/Xacro, STL meshes, KDL & controllers)
└── results/               # Generated comparison plots
```

Inside `kr_ws/src/kr90_welding/`:
- `urdf/` - Xacro models for the KR 90 (with 0.25 m welding torch), KP2-HV500, and combined workcell ($T_{at}$ and $T_{t2,de}$)
- `meshes/` - Per-link `.stl` meshes extracted from KUKA STEP files
- `kr90_welding/kinematics.py` - URDF-to-PyKDL chain parser, FK, Jacobian, and IK
- `kr90_welding/trajectory.py` - Analytical trapezoidal zigzag trajectory generator
- `kr90_welding/controllers.py` - Kinematic controllers (a) and (b) and closed-loop simulation helper
- `kr90_welding/sim_node.py` - Live ROS 2 node publishing joint states, paths, and waypoint markers
- `kr90_welding/tune_and_compare.py` - Gain sweep script and plot generator
- `launch/` - `display.launch.py` (manual joint sliders) and `sim.launch.py` (closed-loop sim)

## Prerequisites

- Ubuntu 24.04 with **ROS 2 Jazzy**
- Required ROS 2 packages:
  ```bash
  sudo apt install \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rviz2 \
    ros-jazzy-urdfdom-py \
    ros-jazzy-python-orocos-kdl-vendor \
    python3-numpy \
    python3-matplotlib
  ```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd kr_ws
colcon build --packages-select kr90_welding --symlink-install
source install/setup.bash
```

## Running the Simulation

Always source ROS 2 and the workspace overlay in each terminal:

```bash
source /opt/ros/jazzy/setup.bash
source kr_ws/install/setup.bash
```

### 1. Live Closed-Loop Simulation in RViz

The robot starts at Waypoint 1 and waits `start_delay` seconds (default `15.0 s`) so RViz has time to load all meshes before executing the `23.8 s` zigzag trajectory.

- **Controller (b)** - Feedforward + Proportional, $u = J(\theta)^\dagger [\dot{x}_d + K(x_d - x)]$:
  ```bash
  ros2 launch kr90_welding sim.launch.py controller:=b K:=80.0 start_delay:=15.0
  ```
- **Controller (a)** - Proportional only, $u = J(\theta)^\dagger K(x_d - x)$:
  ```bash
  ros2 launch kr90_welding sim.launch.py controller:=a K:=80.0 start_delay:=15.0
  ```

Available launch arguments:
| Argument | Default | Description |
| :--- | :---: | :--- |
| `controller` | `b` | Control law (`a` or `b`) |
| `K` | `80.0` | Scalar feedback gain (1/s) |
| `start_delay` | `15.0` | Hold time at Waypoint 1 before starting (s) |
| `dt` | `0.01` | Control loop timestep (s) |
| `use_rviz` | `true` | Launch RViz2 (`false` for headless runs) |

### 2. Inspect the Workcell Manually (Joint Sliders)

```bash
ros2 launch kr90_welding display.launch.py
```

### 3. Gain Sweep & Comparison Plots

From the repository root (saves PNGs into `./results`):

```bash
ros2 run kr90_welding tune_and_compare
```

Optional flags: `--out-dir results --dt 0.01 --k-tuned 80.0 --k-ref 10.0`.

## Tuned Controller Results (`dt = 0.01 s`, `K = 80.0`)

Both controllers run without velocity saturation (`sat()`) and without numerical differentiation (`d/dt`), staying well within the $|u_i| \le 0.1\text{ rad/s}$ specification:

| Controller | Gain $K$ | $\max \|u_i\|$ (rad/s) | $\max \|e_p\|$ (mm) | RMS $\|e_p\|$ (mm) |
| :--- | :---: | :---: | :---: | :---: |
| (a) Proportional | 80.0 | 0.02325 | 0.2500 | 0.2345 |
| (b) Feedforward + Proportional | 80.0 | 0.02383 | 0.0063 | 0.0024 |
