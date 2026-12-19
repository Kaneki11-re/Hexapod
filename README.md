# hex2 — ROS 2 Hexapod

**An 18-DOF six-legged walking robot: CAD-accurate digital twin, analytical inverse kinematics, tripod gait, and LiDAR SLAM on ROS 2 Jazzy + Gazebo Sim.**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue) ![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420) ![License](https://img.shields.io/badge/License-Apache--2.0-green)

<p align="center">
  <img src="docs/images/hex_isometric.png" alt="Hexapod robot" width="70%">
</ág>

## Contents

1. [Requirements](#1-requirements)
2. [About](#2-about)
3. [Development progress](#3-development-progress)
4. [Technical Details](#4-pipelines-and-the-science-behind-them)
5. [Author](#5-author)

---

# 1. Requirements

## 1.1 Software

| Requirement | Version |
|---|---|
| OS | Ubuntu 24.04 (native or WSL2) |
| ROS 2 | Jazzy Jalisco |
| Simulator | Gazebo Sim (Harmonic) via `ros_gz` |
| Build tool | `colcon`, `rosdep` |
| Python | 3.12 (system, ships with Ubuntu 24.04) |

## 1.2 ROS 2 packages

```
xacro                      robot_state_publisher      joint_state_publisher_gui
rviz2                      ros_gz_sim                 ros_gz_bridge
gz_ros2_control            ros2_control               ros2_controllers
robot_localization         slam_toolbox               twist_mux
```

`rosdep` installs all of them from the package manifests (see below).

## 1.3 Hardware

- Simulation only: any x86-64 machine with a GPU capable of running Gazebo (the simulated LiDAR is a `gpu_lidar`). 8 GB RAM recommended.
- Physical robot (planned, not yet implemented): 18 hobby servos (MG996R class), a microcontroller or SBC, and an RPLIDAR A1M8.

## 1.4 Build

```bash
mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone https://github.com/Kaneki11-re/Hexapod.git .
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep '^hex_'
```

Expected output: `hex_description hex_gait hex_gazebo hex_ik hex_msgs hex_slam hex_teleop`.

## 1.5 Run

| Goal | Command | Notes |
|---|---|---|
| View the model | `ros2 launch hex_description display.launch.py` | RViz + joint sliders, no simulator |
| Simulate | `ros2 launch hex_gazebo gazebo.launch.py` | Start this first for everything below |
| SLAM | `ros2 launch hex_slam slam.launch.py rviz:=true` | Needs Gazebo running |
| Walk | `ros2 launch hex_teleop locomotion.launch.py` | Needs Gazebo running |
| Keyboard | `ros2 run hex_teleop keyboard_teleop.py --ros-args -p cmd_vel_topic:=/cmd_vel_teleop -p use_sim_time:=true` | Own terminal (needs stdin). Keys: `W/S` `A/D` `Q/E` `X` |

All locomotion launch files accept `use_sim_time:=false` for standalone testing without Gazebo.

**Sanity checks**

```bash
ros2 control list_controllers
ros2 topic hz /joint_states /imu /scan /odom
ros2 run tf2_tools view_frames
ros2 param list /twist_mux        # confirms the mux loaded its config
ros2 topic echo /cmd_vel          # while the keyboard node is running
```

---

# 2. About the project

## 2.1 What it is

hex2 is a software stack for a hexapod built from real CAD (Fusion 360) geometry. The same model drives RViz, Gazebo and, eventually, the physical robot. It spans the full chain from kinematics to autonomy: robot description, simulation, joint control, inverse kinematics, gait generation, teleoperation, state estimation and SLAM.

## 2.2 Photos and videos

| CAD render | Gazebo simulation |
|---|---|
| ![CAD isometric view](docs/image/hex_isometric.png) | ![Gazebo simulation](docs/image/hex_gazebo.png) |

| RViz + TF + LiDAR + SLAM | SLAM map |
|---|---|
| ![RViz view](docs/image/hex_rviz.png) | ![SLAM map](docs/map/slam_map.png) |

**Videos**

▶️ [Stand-up in Gazebo](docs/videos/hex_gzsim.mp4)

> To get an inline player on the README page, open the README editor on GitHub, drag `hex_gzsim.mp4` into it, and paste the generated `https://github.com/user-attachments/...` link on its own line. GitHub does not play `<video>` tags that point to repo files.

## 2.3 Technical specification

| Item | Value |
|---|---|
| Degrees of freedom | 18 (6 legs × 3 joints) |
| Leg topology | coxa (yaw, Z) → femur (pitch, Y) → tibia (pitch, Y) |
| Hip layout | hexagonal, ≈60° spacing, hips ≈0.10–0.12 m from the body centre |
| Joint names | `leg{1..6}_{coxa,femur,tibia}_joint` |
| Joint limits | coxa ±55° (±0.96 rad) · femur −90° … +10° · tibia −90° … +153.8° |
| Actuator model | effort 1.08 N·m, speed 4.36 rad/s, damping 0.05, friction 0.02 (MG996R class) |
| Mass | ≈2.30 kg (body 0.279 kg; per leg 0.337 kg incl. servos) |
| Link lengths (leg plane) | femur segment l₂ = 86.5 mm · tibia segment to foot-sphere centre l₃ ≈ 152 mm |
| Stand pose | coxa 0.145 · femur −1.0 · tibia −0.881 rad; body height 65.1 mm |
| Foot model | sphere, radius 10 mm, centred at the CAD tip |
| Sensors (sim) | IMU 200 Hz · 2D LiDAR 360 samples, 0.15–12 m, 5.5 Hz (RPLIDAR A1M8 spec) · odometry 50 Hz |
| Frame convention | +X forward, +Y left, +Z up, SI units |

## 2.4 Repository layout

```
src/
├── hex_description/   URDF/Xacro, CAD meshes, rest_pose.yaml, stand_height.py
├── hex_gazebo/        world, gz_ros2_control, controllers, sensors, bridge
├── hex_slam/          EKF + slam_toolbox
├── hex_msgs/          FootTarget(s), JointCommand(s)
├── hex_ik/            analytical IK/FK + JointCommands→trajectory bridge
├── hex_gait/          cmd_vel → foot targets (tripod)
└── hex_teleop/        keyboard teleop + twist_mux config
```

**Design rules**
- **Single source of geometry:** every CAD-derived number lives in `mechanical_params.xacro` with provenance notes; Gazebo reuses the same model.
- **Layered isolation:** locomotion packages depend on the description, simulation and SLAM packages but never modify them.
- **Flag, don't hide:** approximations are marked `TODO`, not silently accepted.

---

# 3. Development progress

## 3.1 Roadmap

| Phase | Scope | Status |
|---|---|---|
| 1 | Robot description: CAD meshes, xacro model, stand pose, RViz | ✅ Done |
| 2 | Simulation: Gazebo Sim, `ros2_control`, IMU, LiDAR, odometry, ROS–GZ bridge | ✅ Done |
| 3 | Localisation and mapping: EKF, `slam_toolbox` | ✅ Done |
| 4 | Locomotion software: messages, IK/FK, tripod gait, teleop, `twist_mux` | ✅ Implemented |
| 5 | Integration: `hex_bringup`, unit tests, CI | ⬜ Planned |
| 6 | Gait extensions: wave / ripple / tetrapod, tilt compensation, leg odometry | ⬜ Planned |
| 7 | Autonomy: Nav2 on top of `twist_mux` (`/cmd_vel_nav` is already reserved) | ⬜ Planned |
| 8 | Hardware: `ros2_control` hardware interface, servo calibration, real robot | ⬜ Planned |

## 3.2 Checklist

```
[✓] Robot description (18-joint model, meshes, stand pose)
[✓] RViz visualisation
[✓] Gazebo simulation + gz_ros2_control
[✓] Simulated IMU, LiDAR, odometry
[✓] EKF (robot_localization) + SLAM (slam_toolbox)
[✓] hex_msgs
[✓] Analytical IK / FK (hex_ik)
[✓] Tripod gait generator (hex_gait)
[✓] Keyboard teleop + twist_mux

[ ] hex_bringup        [ ] Unit tests / CI     [ ] Nav2
[ ] Other gaits        [ ] Tilt compensation   [ ] Leg odometry
[ ] MoveIt 2           [ ] Real hardware interface
```

## 3.3 Offline validation of the kinematics and gait code

The pure-Python modules (`hex_ik/leg_geometry.py`, `hex_gait/gait_core.py`) were exercised without ROS:

| Test | Result |
|---|---|
| Random joint angles inside limits → FK → IK, 3000 samples | 3000 / 3000 solved |
| FK at the stand pose vs. the nominal foot positions in `gait_params.yaml` | 0.0 mm error on all 6 legs |
| IK on the nominal foot positions | recovers (0.145, −1.0, −0.881) exactly |
| Full tripod cycle (forward, back, strafe, rotate, diagonal + rotate), 240 ticks × 6 legs each | 0 IK failures |
| Peak joint speed during gait | ≈1.1 rad/s (limit 4.36 rad/s) |

End-to-end walking in Gazebo and SLAM quality are verified by running the system (Section 1.5), not by these offline tests.

## 3.4 Known limitations

- `/odom` is Gazebo ground truth and has no counterpart on hardware.
- Link inertias are bounding-box approximations; masses are estimates (pending Fusion 360 mass-property exports). Coxa/femur mesh-origin coincidence is assumed, not verified.
- LiDAR and IMU mount poses are placeholders.
- Foot-tip offset and nominal foot positions are copied into YAML files (`ik_params.yaml`, `gait_params.yaml`) and must be re-derived if `mechanical_params.xacro` or `rest_pose.yaml` change.
- The gait stream goes through `JointTrajectoryController` with a 0.1 s point time; a direct position controller would give crisper tracking.
- No automated tests or CI yet.

---

# 4. Technical Pipeline and Systems

## 4.1 System pipeline

```mermaid
flowchart LR
  K[keyboard_teleop] -->|/cmd_vel_teleop| M[twist_mux]
  N[Nav2 - planned] -->|/cmd_vel_nav| M
  E[e-stop - planned] -->|/cmd_vel_emergency| M
  M -->|/cmd_vel| G[hex_gait_node<br/>50 Hz]
  G -->|FootTargets| I[hex_ik_node]
  I -->|JointCommands| B[joint_commands_to_trajectory]
  B -->|JointTrajectory| C[hex_trajectory_controller<br/>ros2_control 100 Hz]
  C --> S[Gazebo Sim<br/>physics 1 kHz]
  S -->|/imu /scan /odom /joint_states| X[EKF + slam_toolbox]
  X -->|odom→base_footprint, map→odom| T[TF tree]
```

**Rates**

| Component | Rate |
|---|---|
| Physics step | 1 ms (1 kHz) |
| `ros2_control` update | 100 Hz |
| Gait generator | 50 Hz |
| IMU | 200 Hz |
| Odometry / EKF | 50 Hz |
| LiDAR | 5.5 Hz |

**TF tree**

```
map → odom → base_footprint → base_link → { leg{1..6}_coxa → femur → tibia, imu_link, lidar_link }
```
`base_footprint` is the ground-projection frame; `base_link` sits `stand_height` = 65.1 mm above it at the stand pose. The EKF is the only publisher of `odom → base_footprint`; `slam_toolbox` publishes `map → odom`.

## 4.2 Leg kinematics (`hex_ik`)

Each leg is a 3-DOF serial chain. Let the hip be at **h** with static mount yaw ψ, and joint angles θ₁ (coxa, about Z), θ₂ (femur, about Y), θ₃ (tibia, about Y).

**Forward kinematics** (exact, used as the ground truth):

$$
\mathbf{p}_{foot} = \mathbf{h} + R_z(\psi+\theta_1)\,\mathbf{j}_2 + R_z(\psi+\theta_1)R_y(\theta_2)\,\mathbf{j}_3 + R_z(\psi+\theta_1)R_y(\theta_2)R_z(\pi)R_y(\theta_3)\,\mathbf{f}
$$

with **j₂**, **j₃** the joint offsets from the URDF and **f** the foot-sphere centre in the tibia frame. The static π yaw at the tibia joint comes from the CAD and flips the tibia's Y axis.

**Inverse kinematics** (closed form, per leg). Let **d** = target − **h**, r = √(dₓ² + d_y²), δ = atan2(d_y, dₓ), and s the net lateral offset of the leg plane (from j₂ᵧ, j₃ᵧ and the flipped foot Y offset, ≈2.7 mm):

1. **Coxa:** θ₁ = δ − arcsin(s / r) − ψ, normalised to (−π, π]. The second branch (θ₁ + π) reaches the same point with the leg pointing "through" the hip.
2. **Planar two-link problem:** ρ = √(r² − s²) − a, ζ = d_z − c (a, c are the femur-pivot radial/vertical offsets). With l₂ = 86.5 mm and l₃ ≈ 152 mm, the law of cosines gives the elbow angle e:

$$
\cos e = \frac{\rho^2 + \zeta^2 - l_2^2 - l_3^2}{2\,l_2\,l_3}, \qquad e = \pm\arccos(\cos e)
$$

3. **Femur and tibia:** θ₂ = −[atan2(ζ, ρ) − atan2(l₃ sin e, l₂ + l₃ cos e)], θ₃ = e − β₃, where β₃ ≈ −72° is the fixed angular offset between the femur's and tibia's zero directions (from the foot offset and the π flip).
4. **Selection and verification:** up to 4 candidates (2 coxa × 2 elbow branches) are generated. The first one that satisfies all joint limits **and** round-trips through exact FK within 0.1 mm is returned. If none qualifies, the leg is skipped for that tick (the last command stays live) so no NaN or out-of-limit command is ever published.

The node parses leg geometry and limits from the live `robot_description` topic and refuses to start if the axes are not the assumed Z / Y / Y layout, so a CAD change fails loudly instead of producing wrong angles.

## 4.3 Gait generation (`hex_gait`)

**Tripod gait.** Legs {1, 3, 5} and {2, 4, 6} alternate (phase offsets 0 and 0.5). With a cycle period T and stance fraction (duty factor) β, in each cycle a leg spends βT planted and (1 − β)T swinging; at any time three legs support the body, which keeps the centre of mass inside the support triangle (statically stable).

**Foot velocity from a body twist.** For body velocity (vₓ, v_y) and yaw rate ω, a foot at nominal position (nₓ, n_y) must move at

$$
v_x^{leg} = v_x - \omega\, n_y, \qquad v_y^{leg} = v_y + \omega\, n_x
$$

(ω × r), so one `/cmd_vel` produces translation, strafing and turning with the same machinery.

**Trajectory.** The stride is S = v^{leg} · T · β, clamped to `step_length`.
- **Stance** (phase s ∈ [0,1)): the foot is planted and sweeps from +S/2 to −S/2 relative to the body.
- **Swing:** the foot returns from −S/2 to +S/2 while lifting with a half-sine envelope, Δz = h·sin(πs), `step_height` h.

**Behaviour states:** `STAND` (command inside the dead-band → nominal pose), `STOP` (command stream stale > 0.5 s → hold last pose), `TRIPOD` (walking). The gait clock is free-running and never reset, so re-entering walking at near-zero stride does not cause a foot jump.

With the default parameters (T = 1.2 s, β = 0.5, step_length = 20 mm) the stride clamp limits ground speed to about step_length / (T·β) ≈ 3.3 cm/s, regardless of the commanded velocity. Increase `step_length` or decrease `period_sec` to walk faster.

## 4.4 Joint control (`ros2_control`)

`gz_ros2_control` exposes the 18 joints as position command interfaces and position/velocity/effort state interfaces. `hex_trajectory_controller` (JointTrajectoryController, partial-joint goals allowed) is spawned by default; `hex_position_controller` (ForwardCommandController) is defined for direct commands but must **not** be active together with it (they claim the same interfaces).

`joint_commands_to_trajectory` publishes a single-point trajectory per tick with a zero header stamp ("start now"), which deliberately decouples motion from any wall-time / sim-time mismatch between nodes.

## 4.5 State estimation and SLAM (`hex_slam`)

- **EKF (`robot_localization`, 2D mode, 50 Hz):** fuses the odometry pose (x, y, yaw) and velocity (vₓ, v_y, ω) with IMU yaw and yaw rate, and publishes `odom → base_footprint`.
- **SLAM (`slam_toolbox`, online asynchronous):** graph-based pose-graph SLAM. Incoming LiDAR scans are matched against the local map (correlation search ±0.5 m); poses and constraints form a graph optimised with the Ceres solver, and loop closures within 3 m correct accumulated drift. It outputs `/map` (5 cm resolution) and `map → odom`.

## 4.6 Engineering complexities

| Challenge | Why it is hard | How it is handled |
|---|---|---|
| Offset (non-spherical) wrist and hip geometry | Hip-to-femur and femur-to-tibia offsets and the π tibia flip break textbook 3-link IK | Geometry parsed from the URDF; constants derived at runtime; every solution verified with exact FK |
| Multiple IK solutions | Up to 4 branches; only one is valid within limits | Ordered branch search with limit check and FK round-trip |
| Tight joint ranges | Femur spans only −90°…+10°; many "reasonable" foot targets are unreachable | Conservative step height/length defaults; unreachable legs are skipped, never clamped silently |
| Gait phase coordination | Six legs must stay phase-locked while velocity changes | One free-running clock and a phase-offset table; adding a gait means adding a table row |
| Single source of truth | CAD numbers appear in URDF, Gazebo, IK and gait | Centralised in `mechanical_params.xacro`; remaining YAML copies are documented and flagged |
| Clock domains | Mixed wall/sim clocks can silently queue trajectories in the future | `use_sim_time` forwarded to every node; zero trajectory stamps |
| TF ownership | Two nodes publishing the same edge makes TF flicker | EKF is the sole `odom → base_footprint` source; the odometry plugin publishes no TF |
| Legged odometry | No wheel encoders; real hardware has no ground truth | Sim uses ground truth; leg odometry / LiDAR odometry planned |
| Body motion vs. planar LiDAR | Roll/pitch while walking corrupts a 2D scan | Planned: gravity-aligned scan frame from IMU roll/pitch |
| Actuator limits | Static estimate: with 3 feet on the ground each carries ≈7.5 N; with a 0.11–0.12 m femur lever arm that is ≈0.83–0.90 N·m, close to the 1.08 N·m servo limit | Tune the stance on hardware; keep a torque margin |
| Sim-to-real gap | Bounding-box inertias, placeholder sensor mounts, ideal sensors | Marked `TODO`; replace with CAD mass properties and measured mounts |

---

# 5. Author

**VASU SIDDHU**

Licensed under the **Apache License 2.0**; see [`LICENSE`](LICENSE).

If you use or build on this work, a ⭐ and a mention are appreciated.