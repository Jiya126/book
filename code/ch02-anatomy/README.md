# Chapter 2 — Anatomy of a Robot: worked reference BOM

An **optional worked reference** for the Chapter 2 hands-on project, which asks you to
produce and defend a bill of materials (BOM) for the book's simulated differential-drive
robot. There is no code here: the deliverable of that project is a justified
specification, and this document is one defensible answer to compare yours against.

The robot lives in simulation, so this BOM is *notional* — it specifies the machine as
if it were physical, because that is what forces the system-level trade-off reasoning
the chapter develops. The same component list determines which sensors and actuators are
modelled in the Gazebo description built in Chapter 6 (`../ch06-sim-robot/`).

## Reference specification

| Subsystem | Component (class, not a product) | Role | Key spec that matters | Why it is here |
| --- | --- | --- | --- | --- |
| Chassis | Rigid differential-drive base | Mounts everything; sets footprint | Wheel separation ~0.30–0.35 m | Fixes the kinematics used by odometry and control |
| Drive | 2 × geared DC motors with quadrature encoders | Propulsion + wheel odometry | ~100–300 RPM at the wheel; encoder ≥ 300 CPR | Encoders give the odometry fused in Chapter 9 |
| Support | 1 × passive caster | Third contact point for balance | Low-friction swivel | Keeps the base statically stable without a third driven wheel |
| Motor driver | Dual H-bridge with current sensing | Converts commands to motor power | Continuous current ≥ stall-safe margin | Sits between `cmd_vel` control and the motors |
| Inertial | 6-axis IMU (accel + gyro) | Short-term motion, heading rate | Gyro bias stability; ≥ 100 Hz | Complements slip-prone odometry in sensor fusion (Chapter 9) |
| Range | 2D LiDAR | Obstacle detection, SLAM, localization | Range ≥ 6 m; ≥ 5 Hz; 360° preferred | Drives mapping (Chapter 10) and Nav2 costmaps (Chapter 11) |
| Vision | RGB or RGB-D camera | Semantic perception | ≥ 30 FPS; known intrinsics | Feeds classical CV (Chapter 7) and detection (Chapter 8) |
| Compute | Single-board computer (multi-core, with GPU/NPU if available) | Runs ROS 2, perception, planning | RAM ≥ 4–8 GB | Hosts the full stack; GPU helps the learned models of Part VI |
| Real-time | Microcontroller | Motor loop, safety cutoff | Deterministic timing | Keeps the low-level control loop off the non-real-time OS |
| Power | Battery + regulated rails | Energy for all subsystems | Capacity for target runtime; separate motor/logic rails | Isolates noisy motor current from logic and sensors |

## Justification highlights

- **Sensing pairs by design.** The IMU and wheel encoders are individually insufficient
  — encoders drift under wheel slip, the IMU drifts through integration — so they are
  fused (Chapter 9). The LiDAR then bounds long-term drift by matching against a map
  (Chapter 10).
- **Actuation trade-off.** Gearing trades top speed for torque and odometry resolution;
  the chosen ratio favours controllable low-speed motion and clean encoder counts over
  raw speed, which suits indoor navigation.
- **Compute sizing.** Classical navigation runs comfortably on a CPU; the object
  detector (Chapter 8) and the learned controllers (Part VI) are what motivate a
  GPU/NPU, so the compute choice is driven by the *think* stage, not the base.
- **Power isolation.** Separating motor and logic power rails prevents motor current
  transients from corrupting sensor readings — a classic, hard-to-debug failure.

Treat this as a baseline, not the answer: a defensible BOM that justifies different
choices (for example, a depth camera instead of a 2D LiDAR) can be just as correct.
